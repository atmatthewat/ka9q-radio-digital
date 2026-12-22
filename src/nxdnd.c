// NXDN decoder daemon for ka9q-radio
// Reads complex baseband (I/Q) RTP streams from radiod, runs one NXDN receiver per SSRC (4800 or 9600
// bps) and logs what it decodes, one timestamped line per event, on standard output.
// Follows trunked (Type-C) calls: on a grant it asks radiod for the traffic channel, and it sends the
// clear voice it decodes as RTP audio streams
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <math.h>
#include <unistd.h>
#include <string.h>
#include <strings.h>
#include <locale.h>
#include <signal.h>
#include <getopt.h>
#include <sysexits.h>
#include <sys/socket.h>

#include "misc.h"
#include "multicast.h"
#include "rtp.h"
#include "status.h"
#include "radio.h"
#include "timing.h"
#include "config.h"
#include "defaults.h"
#include "chanctl.h"
#include "chanfile.h"
#include "iqinput.h"
#include "version.h"
#include "p25audio.h"
#include "nxdnaudio.h"
#include "nxdnframe.h"
#include "nxdnmsg.h"
#include "nxdnrx.h"
#include "nxdntrunk.h"

// Theory of operation
//
// Input. One input thread (main(), iq_input_loop()) reads every input group and hands each channel's
// samples, in order and with the time of the signal, to a decode thread of the channel's own
// (iqinput.c; decode_task()). That thread alone runs the channel's receiver (nxdnrx.c) and owns its
// struct decoder, so the receiver's callbacks keep state without locking.
//
// Rate. NXDN is sent at 4800 or 9600 bps, and which one a channel is received at follows from its
// sample rate: the receiver takes four samples a symbol, so 9,600 Hz is 4800 bps and 19,200 Hz is
// 9600 bps. Any other sample rate is said once and not decoded.
//
// Sites. Every channel belongs to a site: one call tracker (nxdntrunk.c) and what is followed from it.
// Which one is looked at on every block (find_home()): the site that asked radiod for the channel; else
// the site of the sites file (-f) that lists its frequency; else a site of the channel's own. A site of
// its own serves a conventional channel, and equally a control channel nobody configured: one on which
// a control channel message (CAC) decodes follows its grants from then on. That is enough for a system
// that names its channels by frequency (DFA), or by a number with a rule; a system whose channel
// numbers mean nothing by themselves needs the sites file to say what they are. Sites are never freed
// before exit, so a decode thread keeps a pointer to one without counting references.
//
// Whose frames. Every channel of a site sends the site's radio access number (RAN) in each frame but
// for a lone FACCH1's. Once the tracker knows it (from SITE_INFO, or configured), a frame with another
// RAN is dropped, and so are those after it with no readable one, until the site's own is seen again:
// that keeps a distant site on the same frequency, and a stray false decode, out of the calls.
//
// The lock. A site's tracker is not thread safe, and every channel of the site calls into it, so all of
// it is under the site's lock, as is the bookkeeping of calls and channels, which the tracker's events
// drive (trunk_event(), called from inside it). Requests and refreshes go to radiod under it too: each
// is one datagram. What must not be done holding it waits in the thread's work list for site_unlock():
// log lines (the log may block), and whatever needs a look at the other sites. Lock order: Sites_mutex,
// then a site's lock, then Ctl_mutex; more than one site's lock at a time only with Sites_mutex held.
//
// Following. The tracker says which calls are wanted (-g, -x, -m, encrypted or not). A grant for one
// makes want_channel() ask radiod for its frequency, in the form of the I/Q channels it already sends
// but with the sample rate and filter of the call's own rate; the I/Q arrives like any other channel's
// and its thread finds its site by the entry made for it (struct vchan) before the request went out. A
// radiod that can't cover the frequency refuses it, and the next is tried, so a site may span front
// ends. The request carries a Lifetime and is kept alive (hang_tick()), so a channel nxdnd no longer
// wants goes away by itself if a release is lost. No grant says whether a call is encrypted, so every
// wanted call is followed until its own VCALL says it is; then the call is let go. A channel is not
// released when its call ends but kept for the hang time (-H), its receiver still locked, so that the
// next call there loses nothing at its start.
//
// Two sites, one frequency. radiod's SSRC is per frequency, so two sites that use one frequency use one
// channel. It is the site's that asked last: another site that only keeps it forgets it (take_over()).
// One in the middle of a call there keeps it, and whichever is done with it first leaves it to the
// other (release_channel()).
//
// Channels radiod carries already. A traffic channel configured in radiod needs no request, and
// chanctl.c neither changes nor releases one, nor any other channel nxdnd did not ask for, whatever group
// it is on. Nothing is asked of a radiod until chanctl knows all its channels, under a second
// after its first status; a grant before that is acted on when it is repeated.
//
// Voice. The tracker labels each frame's voice, by the rule of p25d and dmrd: a transmission starts
// clear, the last word (a VCALL's cipher type) wins, nothing is held back. Voice labelled clear, of a
// call that is followed, is decoded and sent; nothing else is. A group call's stream has the talkgroup
// as its SSRC, whichever channel carries it, so a listener sees one stream per talkgroup; any other's
// has the channel's.

#define MAX_TALKGROUPS 4096 // In the allow and deny lists together
#define MAX_RADIOS 8        // radiod instances channels may be asked of
#define MAX_WORK 128        // Log lines and the like waiting for a site's lock to be let go
#define MAX_REFUSED 64      // Frequencies radiod refused, per site, remembered so each is logged once
#define MAX_VCHANS (2 * NXDN_TRUNK_MAX_CALLS) // Traffic channels a site has in radiod, in use or kept
#define MAX_ASKED 256       // Channels ever asked for
#define MAX_RECENT 32       // Messages logged lately, per channel
#define NAME_MAX_LEN 64

// Tuning constants
static double const Lifetime = 10;    // Seconds a channel lives after the last request or refresh (see p25d.c)
static int64_t const Refresh = BILLION / 2;   // How often one is asked for again (chanctl sends only when due)
static int64_t const Tick = BILLION / 5;      // and a site's timeouts looked at
static int64_t const Repeat = 60 * BILLION;   // A message logged is not logged again for this long
static int const Ctl_ttl = 1;         // Commands to radiod, as tune and control send them
// The channel filter to ask for. 9600 bps: the whole 12.5 kHz channel; 4800 bps: +/-4.5 kHz, which its
// 9,600 Hz sample rate leaves room for. The receiver's own filter does the rest
static inline float filter_edge(int rate){ return rate == 4800 ? 4500 : 6250; }

struct site;

// What a thread does once it has let go of a site's lock
enum work_kind { WORK_LOG, WORK_TAKE_OVER, WORK_RELEASE };
struct work {
  enum work_kind kind;
  int64_t when;              // WORK_LOG: time of the event
  int radio;                 // the others: the channel
  uint32_t ssrc;
  char text[320];
};

// Decode thread view of a channel
struct decoder {
  struct session *sp;
  struct nxdn_rx *rx;
  struct nxdn_audio *audio;  // NULL without --pcm-out or a vocoder
  int rate;                  // bps
  double samprate;
  double frequency;          // of the block being decoded
  int64_t block_time;        // sender's time of the block's first sample, 0 if unknown
  int64_t frame_time;        // and of the frame being taken in, 0 outside one
  uint64_t block_start;      // sample count at the start of the block being decoded
  uint64_t samples;          // samples fed to the receiver since it was created
  uint64_t next_report;      // sample count for the next -v status line
  bool have_timestamp;
  uint32_t next_timestamp;   // RTP timestamp the next block should have
  int radio;                 // index in Radios[], -1 while not known

  struct site *site;
  uint64_t trunk_freq;       // the frequency the site's tracker knows the channel by
  bool control;              // a control channel message has decoded here
  bool traffic;              // the last frame was a traffic channel's
  bool foreign;              // the last frame with a RAN had another than the site's
  int ran;                   // the RAN last heard, -1 none
  int ran_said;              // the other RAN last logged, -1 none
  struct nxdn_sacch_assembler sacch;

  uint32_t stream_call;      // what the audio stream's description was made from
  uint16_t stream_source;
  uint16_t stream_destination;
  char stream_alias[NXDN_ALIAS_TEXT];

  struct {
    uint32_t hash;
    int64_t when;
  } recent[MAX_RECENT];

  uint64_t frames,bad,other_ran,messages; // for the status line
  struct work *work;
  int nwork;
};

// A call the tracker reported, as nxdnd acts on it
struct fcall {
  bool used;
  uint32_t id;               // the tracker's call_id
  bool follow;               // wanted: its voice may be heard
  uint32_t signature;        // of the last event, but for a grant that changed nothing
  int64_t clear_ms;          // voice received
  int64_t encrypted_ms;
  char alias[NXDN_ALIAS_TEXT];
};

// A traffic channel the site has asked for, one per frequency: while a followed call is on it, then for
// the hang time after that call
struct vchan {
  bool used;
  int radio;
  uint32_t ssrc;
  uint64_t freq_hz;
  int rate;
  uint32_t call_id;          // the call on it, 0 none
  bool seed;                 // the control channel's carrier offset, for its receiver
  float seed_hz;
  int64_t kept;              // site time its last call ended; 0 while a call is on it
  int64_t refreshed;         // site time it was last kept alive
};

// One call tracker, and what is followed from it
struct site {
  struct site *next;         // in Sites (Sites_mutex)
  char name[NAME_MAX_LEN];   // "system/site"; empty for a channel's own
  bool configured;           // from the sites file
  struct sockaddr_storage sender; // a channel's own: whose
  uint32_t ssrc;
  struct nxdn_trunk_channel *channels; // configured: its frequencies, and channel numbers (0 not known)
  int nchannels;

  pthread_mutex_t lock;      // everything below
  struct nxdn_trunk *trunk;
  int ndecoders;             // channels being decoded for it
  int64_t now;               // last time given to the tracker: it must not go back
  int64_t ticked;
  struct decoder *dp;        // whose thread is in the tracker
  struct fcall calls[NXDN_TRUNK_MAX_CALLS];
  struct vchan vchans[MAX_VCHANS];
  struct {
    uint64_t freq_hz;
    int radio;
  } refused[MAX_REFUSED];
  int nrefused;
  uint64_t unreachable[MAX_REFUSED]; // refused by every radiod, and said so
  int nunreachable;
  uint64_t lost_work;        // work items that found the list full
};

// Command line params
const char *App_path;
int Verbose;
static char const *Locale;
static int Update = 10;               // Seconds of stream between -v status lines
static char const *Output;            // Speech output group (--pcm-out), NULL for none
static char const *Name = "nxdnd";    // Service name it is advertised under
static int Mcast_ttl = DEFAULT_TTL;   // of the voice output
static int IP_tos = DEFAULT_IP_TOS;
static char const *Sites_file;        // -f
static struct chanfile *Channels;     // those the file asks radiod for; NULL: none
// The forms for 9600 and 4800 bps: filter_edge()'s
static struct chanfile_form const Forms[] = { { 19200, 6250 }, { 9600, 4500 }, { 0, 0 } };
static int Ran = -1;                  // -a: RAN of channels no site lists, -1 any (or the site's, once heard)
static bool Follow = true;            // Ask radiod for the traffic channels of granted calls
static bool Follow_encrypted;         // Including encrypted calls (logged, never heard)
static int Max_calls;                 // Most calls followed at once, 0 = no limit
static double Hangtime = 30;          // Seconds a traffic channel is kept after its last call, 0 = none, INFINITY = for good
static uint16_t Allow[MAX_TALKGROUPS],Deny[MAX_TALKGROUPS]; // Talkgroups to follow (none: all) and not to follow
static int Nallow,Ndeny;

// Global variables
static struct p25_audio_group *Audio_group;
static pthread_mutex_t Sites_mutex = PTHREAD_MUTEX_INITIALIZER; // the Sites list
static struct site *Sites;
static pthread_mutex_t Ctl_mutex = PTHREAD_MUTEX_INITIALIZER;   // Radios[], Asked[], every chanctl call, session.radio
static struct radio {
  struct sockaddr_storage control;    // its command group
  struct chanctl *ctl;
  struct chanctl_format format;       // of an I/Q channel it sends, not one nxdnd asked for
  bool have_format;
} Radios[MAX_RADIOS];
static int Nradios;
static struct {
  int radio;
  uint32_t ssrc;
} Asked[MAX_ASKED];                   // channels nxdnd has had radiod make
static int Nasked;

static void observe_radio(struct session *sp);
static char const *followed_gone(struct session const *sp,int64_t now);
static void *decode_task(void *arg);
static void start_receiver(struct decoder *dp,double samprate);
static void on_frame(void *arg,struct nxdn_received const *r);
static void on_lock(void *arg,bool locked);
static void control_frame(struct decoder *dp,struct nxdn_received const *r,int64_t now);
static void traffic_frame(struct decoder *dp,struct nxdn_received const *r,int64_t when);
static void status_line(struct decoder const *dp);
static int64_t signal_time(struct decoder const *dp,double seconds);
static void log_message(struct decoder *dp,char const *where,struct nxdn_msg const *m,int64_t when);
static void decoder_event(struct decoder const *dp,int64_t when,char const *fmt,...) __attribute__((format(printf,3,4)));

static void load_sites(char const *file,dictionary const *table);
static struct site *new_site(struct nxdn_trunk_config const *config);
static struct site *own_site(struct decoder *dp);
static void find_home(struct decoder *dp);
static void leave_site(struct decoder *dp);
static int64_t site_lock(struct site *site,struct decoder *dp,int64_t when);
static void site_unlock(struct site *site,struct decoder *dp);
static void trunk_event(void *arg,struct nxdn_trunk_event const *e);
static struct fcall *find_call(struct site *site,uint32_t id);
static struct vchan *vchan_ssrc(struct site *site,int radio,uint32_t ssrc);
static void want_channel(struct site *site,struct decoder *dp,struct nxdn_trunk_event const *e);
static void let_go(struct site *site,struct decoder *dp,uint32_t call_id);
static void drop_vchan(struct decoder *dp,struct vchan *vc);
static void hang_tick(struct site *site,struct decoder *dp);
static void take_over(struct site *site,int radio,uint32_t ssrc);
static void release_channel(int radio,uint32_t ssrc);
static struct work *add_work(struct decoder *dp,enum work_kind kind);
static void add_log(struct decoder *dp,int64_t when,char const *fmt,...) __attribute__((format(printf,3,4)));
static int parse_talkgroups(uint16_t *list,int n,char const *arg);

static struct option Options[] = {
  {"iface", required_argument, NULL, 'A'},
  {"ran", required_argument, NULL, 'a'},
  {"encrypted", no_argument, NULL, 'e'},
  {"sites", required_argument, NULL, 'f'},
  {"config", required_argument, NULL, 'f'},
  {"talkgroups", required_argument, NULL, 'g'},
  {"hangtime", required_argument, NULL, 'H'},
  {"input", required_argument, NULL, 'I'},
  {"locale", required_argument, NULL, 'l'},
  {"max-calls", required_argument, NULL, 'm'},
  {"no-follow", no_argument, NULL, 'n'},
  {"name", required_argument, NULL, 'N'},
  {"source", required_argument, NULL, 'o'},
  {"tos", required_argument, NULL, 'p'},
  {"pcm-out", required_argument, NULL, 'R'},
  {"ssrc", required_argument, NULL, 'S'},
  {"timeout", required_argument, NULL, 't'},
  {"ttl", required_argument, NULL, 'T'},
  {"update", required_argument, NULL, 'u'},
  {"verbose", no_argument, NULL, 'v'},
  {"version", no_argument, NULL, 'V'},
  {"exclude", required_argument, NULL, 'x'},
  {NULL, 0, NULL, 0},
};
static char const Optstring[] = "a:A:ef:g:H:I:l:m:nN:o:p:R:S:t:T:u:vVx:";

static void usage(void){
  fprintf(stderr,"Usage: %s [-v|--verbose] [-V|--version] [-l|--locale locale] [-A|--iface interface] [-o|--source <source-name-or-address>] [-S|--ssrc ssrc] [-t|--timeout seconds] [-u|--update seconds] [-f|--config file] [-a|--ran ran] [-R|--pcm-out audio_mcast_address] [-N|--name service_name] [-T|--ttl ttl] [-p|--tos tos] [-n|--no-follow] [-g|--talkgroups list] [-x|--exclude list] [-m|--max-calls n] [-H|--hangtime seconds] [-e|--encrypted] [-I|--input] iq_mcast_address [iq_mcast_address ...]\n",App_path);
}

int main(int argc,char *argv[]){
  App_path = argv[0];

  // Defaults
  Locale = getenv("LANG");

  int c;
  while((c = getopt_long(argc,argv,Optstring,Options,NULL)) != EOF){
    switch(c){
    case 'a':
      {
	char *ptr = NULL;
	long const x = strtol(optarg,&ptr,0);
	if(ptr == optarg || *ptr != '\0' || x < 0 || x > 63){
	  fprintf(stderr,"Bad RAN \"%s\": 0-63\n",optarg);
	  exit(EX_USAGE);
	}
	Ran = (int)x;
      }
      break;
    case 'A':
      Default_mcast_iface = optarg;
      break;
    case 'e':
      Follow_encrypted = true;
      break;
    case 'f':
      Sites_file = optarg;
      break;
    case 'g':
      Nallow = parse_talkgroups(Allow,Nallow,optarg);
      break;
    case 'H':
      {
	char *ptr = NULL;
	double const x = strtod(optarg,&ptr);
	if(strcasecmp(optarg,"forever") == 0){
	  Hangtime = INFINITY;
	  break;
	}
	if(ptr == optarg || *ptr != '\0' || !isfinite(x) || x < 0 || x > 86400){
	  fprintf(stderr,"Bad hang time \"%s\": seconds, 0 (release at once) to 86400, or forever\n",optarg);
	  exit(EX_USAGE);
	}
	Hangtime = x;
      }
      break;
    case 'I':
      iq_add_input(optarg);
      break;
    case 'l':
      Locale = optarg;
      break;
    case 'm':
      Max_calls = atoi(optarg);
      break;
    case 'n':
      Follow = false;
      break;
    case 'N':
      Name = optarg;
      break;
    case 'o':
      Iq_input.source = optarg;
      break;
    case 'p':
      IP_tos = (int)strtol(optarg,NULL,0);
      break;
    case 'R':
      Output = optarg;
      break;
    case 'S':
      {
	char *ptr = NULL;
	long long const x = strtoll(optarg,&ptr,0);
	if(ptr != optarg)
	  Iq_input.ssrc = (uint32_t)x;
      }
      break;
    case 't':
      {
	char *ptr = NULL;
	long long const x = strtoll(optarg,&ptr,0);
	if(ptr != optarg && x > 0)
	  Iq_input.timeout = x;
      }
      break;
    case 'T':
      Mcast_ttl = (int)strtol(optarg,NULL,0);
      break;
    case 'u':
      Update = atoi(optarg);
      break;
    case 'v':
      Verbose++;
      break;
    case 'V':
      print_version("nxdnd");
      exit(EX_OK);
    case 'x':
      Ndeny = parse_talkgroups(Deny,Ndeny,optarg);
      break;
    default:
      usage();
      exit(EX_USAGE);
    }
  }
  setlocale(LC_ALL,Locale);
  setlinebuf(stdout); // Event log, usually appended to a file
  setlinebuf(stderr);

  // Also accept groups without -I option
  for(int i=optind; i < argc; i++){
    if(iq_add_input(argv[i]) != 0)
      break;
  }
  if(Sites_file != NULL){
    dictionary * const table = iniparser_load(Sites_file);
    if(table == NULL){
      fprintf(stderr,"Can't load sites file %s\n",Sites_file);
      exit(EX_NOINPUT);
    }
    load_sites(Sites_file,table); // exits if there is anything wrong with it
    Channels = chanfile_load(Sites_file,table,Forms); // NULL if it asks for none
    iniparser_freedict(table);
  }
  if(Iq_input.ninputs == 0){
    fprintf(stderr,"Specify at least one I/Q multicast group\n");
    usage();
    exit(EX_USAGE);
  }
  if(Iq_input.ssrc != 0 && Follow){
    // The traffic channels it would ask for would be ignored
    fprintf(stderr,"%s: --ssrc given, not following calls\n",App_path);
    Follow = false;
  }
  if(p25_vocoder_name(P25_CODEC_AMBE2) == NULL)
    fprintf(stderr,"%s: built without a vocoder: no voice output\n",App_path);
  Iq_input.decode = decode_task;
  Iq_input.scan_interval = BILLION / 4; // to see a followed channel go
  Iq_input.status = observe_radio;
  Iq_input.expired = followed_gone;
  iq_open();
  if(Output != NULL && p25_vocoder_name(P25_CODEC_AMBE2) != NULL){
    if((Audio_group = p25_audio_open(Output,Default_mcast_iface,Mcast_ttl,IP_tos,Name)) == NULL)
      exit(EX_TEMPFAIL); // Let systemd restart us
    if(Verbose)
      fprintf(stderr,"%s: voice to %s (%s)\n",App_path,Output,p25_vocoder_name(P25_CODEC_AMBE2));
  }
  iq_catch_signals();
  if(Channels != NULL){
    chanfile_start(Channels,Ctl_ttl);
    while(Nradios < MAX_RADIOS && chanfile_radio(Channels,Nradios,&Radios[Nradios].control,&Radios[Nradios].ctl,&Radios[Nradios].format))
      Radios[Nradios++].have_format = true; // follow in the form of the file's channels
  }
  iq_input_loop(); // Returns on a signal
  iq_close_sessions("shutdown");
  chanfile_stop(Channels);

  // Every decode thread has stopped, and each site let its channels go with the last of its own.
  // chanctl_destroy() releases any that are left
  pthread_mutex_lock(&Ctl_mutex);
  for(int i=0; i < Nradios; i++)
    chanctl_destroy(Radios[i].ctl);
  Nradios = 0;
  pthread_mutex_unlock(&Ctl_mutex);
  while(Sites != NULL){
    struct site *site = Sites;
    Sites = site->next;
    delete_nxdn_trunk(site->trunk);
    pthread_mutex_destroy(&site->lock);
    FREE(site->channels);
    FREE(site);
  }
  p25_audio_close(Audio_group);
  if(Verbose)
    fprintf(stderr,"%s: caught signal %d: %s\n",App_path,(int)Signal,strsignal(Signal));
  exit((Signal == SIGTERM || Signal == SIGINT) ? EX_OK : EX_SOFTWARE);
}

// ---------------- the radiods ----------------

// Index of the radiod with this command address, -1 if it isn't known. Ctl_mutex held
static int find_radio(struct sockaddr_storage const *control){
  for(int i=0; i < Nradios; i++)
    if(same_socket(&Radios[i].control,control))
      return i;
  return -1;
}

// Input thread, for each status packet: the radiod it came from, its command handle, and the format to
// ask for channels in
static void observe_radio(struct session *sp){
  struct sockaddr_storage const *control = &sp->frontend.metadata_dest_socket;
  if(control->ss_family != AF_INET && control->ss_family != AF_INET6)
    return; // radiod's command address isn't known (yet)
  pthread_mutex_lock(&Ctl_mutex);
  sp->radio = *control;
  int r = find_radio(control);
  if(r < 0 && Nradios < MAX_RADIOS){
    struct chanctl * const ctl = chanctl_create(control,Default_mcast_iface,Ctl_ttl);
    if(ctl == NULL)
      fprintf(stderr,"%s: can't open radiod command channel %s: %s\n",App_path,formatsock(control,false),strerror(errno));
    else {
      r = Nradios++;
      memset(&Radios[r],0,sizeof Radios[r]);
      Radios[r].control = *control;
      Radios[r].ctl = ctl;
      if(Verbose)
	fprintf(stderr,"%s: radiod commands to %s\n",App_path,formatsock(control,false));
    }
  }
  if(r >= 0){
    struct radio * const rp = &Radios[r];
    chanctl_observe(rp->ctl,&sp->frontend,&sp->chan);
    if(!rp->have_format && !chanctl_ours(rp->ctl,sp->ssrc) && sp->chan.output.channels == 2
       && iq_sample_size(sp->chan.output.encoding) != 0)
      rp->have_format = chanctl_format(&rp->format,&sp->frontend,&sp->chan) == 0;
  }
  pthread_mutex_unlock(&Ctl_mutex);
}

// radiod sends a channel's I/Q without a break while it exists: one nxdnd asked for whose data has
// stopped is gone, and closing it now means that if it is asked for again, the new channel (its own RTP
// timestamps, under the same SSRC) starts a session of its own, timed by its own status
static char const *followed_gone(struct session const *sp,int64_t now){
  if(!sp->running || now - sp->last_data < BILLION)
    return NULL;
  bool asked = false;
  pthread_mutex_lock(&Ctl_mutex);
  int const r = find_radio(&sp->radio);
  for(int i=0; i < Nasked && !asked; i++)
    asked = Asked[i].radio == r && Asked[i].ssrc == sp->ssrc;
  pthread_mutex_unlock(&Ctl_mutex);
  return asked ? "followed channel released" : NULL;
}

// ---------------- decoding ----------------

// One per channel: take blocks off the queue and run the receiver over them, after finding the site the
// channel now belongs to; its callbacks (on_frame(), on_lock()) do everything else. Then the voice
// output's clock and the site's timeouts
static void *decode_task(void *arg){
  struct session * const sp = (struct session *)arg;
  assert(sp != NULL);
  {
    char name[100];
    snprintf(name,sizeof(name),"nxdn %u",sp->ssrc);
    pthread_setname(name);
  }
  struct decoder dec = {
    .sp = sp,
    .radio = -1,
    .ran = -1,
    .ran_said = -1,
  };
  struct decoder * const dp = &dec;
  if((dp->work = calloc(MAX_WORK,sizeof *dp->work)) == NULL){
    fprintf(stderr,"ssrc %u: out of memory\n",sp->ssrc);
    return NULL;
  }
  nxdn_sacch_reset(&dp->sacch);
  dp->audio = nxdn_audio_create(Audio_group,sp->ssrc);

  struct block *bp;
  while((bp = iq_next_block(sp)) != NULL){ // NULL: told to terminate, and nothing left
    if(dp->site != NULL && dp->frequency != bp->frequency)
      leave_site(dp); // retuned: what it was on is ended, and what it is on now looked up afresh
    dp->frequency = bp->frequency;
    dp->block_time = bp->time;
    dp->block_start = dp->samples;
    find_home(dp);
    if(dp->site == NULL){
      FREE(bp);
      continue; // out of memory
    }
    if(bp->samprate != dp->samprate)
      start_receiver(dp,bp->samprate);
    else if(dp->have_timestamp && bp->timestamp != dp->next_timestamp && dp->rx != NULL)
      nxdn_rx_restart(dp->rx); // samples lost, and too many to fill: on_lock() runs in here if it was locked
    dp->have_timestamp = true;
    dp->next_timestamp = bp->timestamp + bp->count;

    nxdn_audio_set_signal(dp->audio,dp->frequency,bp->bb_power,bp->n0,bp->low,bp->high);
    if(dp->rx != NULL)
      nxdn_rx_samples(dp->rx,bp->samples,bp->count); // on_frame(), on_lock() run in here
    dp->samples += bp->count;
    int64_t const end = bp->time != 0 ? bp->time + llrint(1e9 * bp->count / bp->samprate) : 0;
    nxdn_audio_poll(dp->audio,end);
    FREE(bp);

    struct site * const site = dp->site;
    int64_t const now = site_lock(site,dp,end);
    if(now - site->ticked >= Tick){
      site->ticked = now;
      nxdn_trunk_tick(site->trunk,now);
      hang_tick(site,dp);
    }
    site_unlock(site,dp);

    if(Verbose && Update > 0 && dp->samples >= dp->next_report){
      if(dp->rx != NULL)
	status_line(dp);
      dp->next_report += (uint64_t)(Update * dp->samprate);
    }
  }
  if(dp->site != NULL)
    leave_site(dp);
  nxdn_audio_destroy(dp->audio);
  delete_nxdn_rx(dp->rx);
  FREE(dp->work);
  return NULL;
}

// First block, or the sample rate changed
static void start_receiver(struct decoder *dp,double samprate){
  nxdn_audio_end(dp->audio);
  if(dp->rx != NULL){
    struct site * const site = dp->site;
    int64_t const now = site_lock(site,dp,dp->block_time);
    nxdn_trunk_signal_lost(site->trunk,dp->trunk_freq,now);
    site_unlock(site,dp);
    delete_nxdn_rx(dp->rx);
    dp->rx = NULL;
  }
  nxdn_sacch_reset(&dp->sacch);
  dp->samprate = samprate;
  dp->samples = dp->block_start = 0;
  dp->next_report = (uint64_t)(Update * samprate);
  dp->foreign = dp->traffic = false;
  dp->rate = samprate == nxdn_rx_samprate(9600) ? 9600 : samprate == nxdn_rx_samprate(4800) ? 4800 : 0;
  if(dp->rate == 0){
    decoder_event(dp,dp->block_time,"can't decode at %'.0lf Hz: %'.0lf Hz for NXDN at 9600 bps, %'.0lf Hz at 4800 bps",
		  samprate,nxdn_rx_samprate(9600),nxdn_rx_samprate(4800));
    return;
  }
  struct nxdn_rx_config config;
  nxdn_rx_config_defaults(&config,dp->rate);
  if((dp->rx = create_nxdn_rx(&config)) == NULL){
    fprintf(stderr,"ssrc %u: can't create NXDN receiver\n",dp->sp->ssrc);
    return;
  }
  nxdn_rx_set_frame_handler(dp->rx,on_frame,dp);
  nxdn_rx_set_lock_handler(dp->rx,on_lock,dp);
  // A traffic channel is sent from the site its grant came from, so its carrier is off by about what the
  // control channel's is
  struct site * const site = dp->site;
  pthread_mutex_lock(&site->lock);
  struct vchan const * const vc = vchan_ssrc(site,dp->radio,dp->sp->ssrc);
  bool const seed = vc != NULL && vc->seed;
  float const seed_hz = seed ? vc->seed_hz : 0;
  pthread_mutex_unlock(&site->lock);
  if(seed)
    nxdn_rx_seed_frequency(dp->rx,seed_hz);
}

// Sender's time 'seconds' into the receiver's signal, or 0 (now) if the stream's clock isn't known yet
static int64_t signal_time(struct decoder const *dp,double seconds){
  if(dp->block_time == 0 || dp->samprate <= 0)
    return 0;
  return dp->block_time + llrint(1e9 * (seconds - (double)dp->block_start / dp->samprate));
}

// The receiver's frame lock came or went
static void on_lock(void *arg,bool locked){
  struct decoder * const dp = arg;
  if(Verbose > 1)
    decoder_event(dp,dp->block_time,"frame sync %s",locked ? "acquired" : "lost");
  nxdn_sacch_reset(&dp->sacch);
  dp->foreign = dp->traffic = false;
  if(locked)
    return;
  nxdn_audio_end(dp->audio);
  struct site * const site = dp->site;
  int64_t const now = site_lock(site,dp,dp->block_time);
  nxdn_trunk_signal_lost(site->trunk,dp->trunk_freq,now);
  site_unlock(site,dp);
}

// Each frame, as the receiver reads it
static void on_frame(void *arg,struct nxdn_received const *r){
  struct decoder * const dp = arg;
  struct nxdn_frame const * const f = &r->frame;
  int64_t const when = signal_time(dp,r->time);
  struct site * const site = dp->site;

  dp->frames++;
  if(!nxdn_lich_valid(f->lich)){
    dp->bad++;
    return;
  }
  int64_t const now = site_lock(site,dp,when);
  dp->frame_time = when;
  if(f->has_block && f->block.crc_valid){
    dp->ran = nxdn_sr_of(&f->block).ran;
    int const want = nxdn_trunk_ran(site->trunk);
    dp->foreign = want >= 0 && dp->ran != want;
    if(dp->foreign && dp->ran != dp->ran_said){
      dp->ran_said = dp->ran;
      add_log(dp,when,"RAN %d heard, not %d: ignored",dp->ran,want);
    }
  } else if(f->has_block && !nxdn_lich_idle(f->lich))
    dp->bad++;
  if(dp->foreign){
    dp->other_ran++;
    site_unlock(site,dp);
    nxdn_audio_end(dp->audio);
    return;
  }
  switch(f->kind){
  case NXDN_KIND_CAC:
    control_frame(dp,r,now);
    break;
  case NXDN_KIND_SACCH_SINGLE:
  case NXDN_KIND_SACCH_SUPERFRAME:
  case NXDN_KIND_SACCH_IDLE:
  case NXDN_KIND_UDCH:
  case NXDN_KIND_FACCH2:
    traffic_frame(dp,r,when); // lets go of the lock before the voice output
    return;
  default:
    break; // what radios send to the site's control channel is not for us
  }
  site_unlock(site,dp);
}

// A control channel frame. Under the site's lock
static void control_frame(struct decoder *dp,struct nxdn_received const *r,int64_t now){
  struct site * const site = dp->site;
  if(dp->traffic){
    // It carried a call until now
    dp->traffic = false;
    nxdn_audio_end(dp->audio);
    nxdn_trunk_signal_lost(site->trunk,dp->trunk_freq,now);
  }
  struct nxdn_msg m[2];
  int const n = nxdn_msg_parse_cac(m,&r->frame.block,nxdn_trunk_access(site->trunk));
  if(n == 0)
    return;
  if(!dp->control){
    dp->control = true;
    if(Verbose)
      add_log(dp,now,"is a control channel, RAN %d",dp->ran);
  }
  nxdn_trunk_set_control(site->trunk,dp->trunk_freq,r->carrier);
  for(int i=0; i < n; i++){
    log_message(dp,"CAC",&m[i],now);
    nxdn_trunk_control(site->trunk,&m[i],now);
  }
}

// A traffic or conventional channel frame: its messages and voice to the tracker, and the voice, if it
// may be heard, to the vocoder. Lets go of the site's lock
static void traffic_frame(struct decoder *dp,struct nxdn_received const *r,int64_t when){
  struct nxdn_frame const * const f = &r->frame;
  struct site * const site = dp->site;
  enum nxdn_rf const rf = nxdn_lich_rf(f->lich);
  struct nxdn_access const * const access = nxdn_trunk_access(site->trunk);
  struct nxdn_msg m[NXDN_TRUNK_MAX_FRAME_MSGS];
  struct nxdn_trunk_frame tf = {
    .kind = f->kind,
    .number = r->number,
    .voice = { f->has_voice[0], f->has_voice[1] },
  };
  dp->traffic = true;
  char const *where[NXDN_TRUNK_MAX_FRAME_MSGS] = { NULL };
  if(f->kind == NXDN_KIND_UDCH || f->kind == NXDN_KIND_FACCH2){
    if(f->block.crc_valid){
      nxdn_msg_parse_udch(&m[0],&f->block,f->kind,rf,access);
      where[tf.nmsgs++] = f->kind == NXDN_KIND_UDCH ? "UDCH" : "FACCH2";
    }
  } else {
    uint8_t octets[NXDN_SACCH_MESSAGE_OCTETS];
    if(f->kind != NXDN_KIND_SACCH_SINGLE && nxdn_sacch_add(&dp->sacch,&f->block,r->number,octets)){
      nxdn_msg_parse_sacch(&m[tf.nmsgs],octets,rf,access);
      where[tf.nmsgs++] = "SACCH";
    }
    for(int h=0; h < 2; h++){
      if(f->has_facch1[h] && f->facch1[h].crc_valid){
	nxdn_msg_parse_facch1(&m[tf.nmsgs],&f->facch1[h],rf,access);
	where[tf.nmsgs++] = "FACCH1";
      }
    }
  }
  bool over = false; // the transmission ends with this frame
  for(int i=0; i < tf.nmsgs; i++){
    tf.msgs[i] = &m[i];
    log_message(dp,where[i],&m[i],when);
    if(m[i].type == NXDN_MSG_TX_REL || m[i].type == NXDN_MSG_TX_REL_EX || m[i].type == NXDN_MSG_DISC)
      over = true;
  }
  int const decision = nxdn_trunk_traffic(site->trunk,dp->trunk_freq,&tf,site->now); // trunk_event() runs in here
  struct nxdn_trunk_label const label = *nxdn_trunk_label(site->trunk);
  struct fcall * const fc = find_call(site,label.call_id);
  bool const hear = decision == NXDN_TRUNK_VOICE_CLEAR && fc != NULL && fc->follow;
  char alias[NXDN_ALIAS_TEXT] = "";
  if(fc != NULL){
    memcpy(alias,fc->alias,sizeof alias);
    int const ms = (tf.voice[0] + tf.voice[1]) * (label.full_rate ? 20 : 40);
    if(decision == NXDN_TRUNK_VOICE_CLEAR)
      fc->clear_ms += ms;
    else if(decision == NXDN_TRUNK_VOICE_ENCRYPTED)
      fc->encrypted_ms += ms;
  }
  site_unlock(site,dp);

  if((tf.voice[0] || tf.voice[1]) && !hear)
    nxdn_audio_end(dp->audio);
  if(!hear || dp->audio == NULL)
    return;
  if(label.call_id != dp->stream_call || label.source != dp->stream_source || strcmp(alias,dp->stream_alias) != 0
     || label.destination != dp->stream_destination){
    dp->stream_call = label.call_id;
    dp->stream_source = label.source;
    dp->stream_destination = label.destination;
    memcpy(dp->stream_alias,alias,sizeof dp->stream_alias);
    char text[128];
    int n = snprintf(text,sizeof text,"NXDN");
    if(label.destination != 0)
      n += snprintf(text + n,sizeof text - n," %s %u",label.call_type == NXDN_TRUNK_GROUP ? "TG" : "unit",label.destination);
    if(label.source != 0)
      n += snprintf(text + n,sizeof text - n," src %u",label.source);
    if(alias[0] != '\0')
      snprintf(text + n,sizeof text - n," %s",alias);
    bool const group = label.call_type == NXDN_TRUNK_GROUP && label.destination != 0;
    nxdn_audio_set_stream(dp->audio,group ? label.destination : 0,text); // 0: the channel's own number
  }
  for(int h=0; h < 2; h++)
    if(tf.voice[h])
      nxdn_audio_half(dp->audio,h,f->voice[h],label.full_rate,when);
  if(over)
    nxdn_audio_end(dp->audio);
}

// Whether these octets were logged on the channel less than Repeat ago; if not, they are now
static bool logged_lately(struct decoder *dp,uint32_t kind,void const *data,size_t length,int64_t when){
  uint8_t const * const octets = data;
  uint32_t hash = 2166136261u ^ kind; // FNV-1a
  for(size_t i=0; i < length; i++)
    hash = (hash ^ octets[i]) * 16777619u;
  int oldest = 0;
  for(int i=0; i < MAX_RECENT; i++){
    if(dp->recent[i].when != 0 && dp->recent[i].hash == hash){
      if(when - dp->recent[i].when < Repeat)
	return true;
      oldest = i;
      break;
    }
    if(dp->recent[i].when < dp->recent[oldest].when)
      oldest = i;
  }
  dp->recent[oldest].hash = hash;
  dp->recent[oldest].when = when;
  return false;
}

// -v: a message, once, then again only when it hasn't been logged for a while; the control channel
// repeats most of its messages all the time. -v -v: every one. Under the site's lock
static void log_message(struct decoder *dp,char const *where,struct nxdn_msg const *m,int64_t when){
  dp->messages++;
  if(Verbose < 1)
    return;
  if(when == 0)
    when = gps_time_ns();
  if(Verbose < 2 && m->type == NXDN_MSG_IDLE)
    return;
  if(Verbose < 2 && logged_lately(dp,(uint32_t)m->rf,m->octets,(size_t)m->length,when))
    return;
  char buf[256];
  nxdn_msg_describe(buf,sizeof buf,m,nxdn_trunk_access(dp->site->trunk));
  add_log(dp,when,"%s %s",where,buf);
}

static void status_line(struct decoder const *dp){
  struct session const * const sp = dp->sp;
  struct nxdn_rx_status st;
  nxdn_rx_get_status(dp->rx,&st);
  char ran[16] = "none";
  if(dp->ran >= 0)
    snprintf(ran,sizeof ran,"%d",dp->ran);
  decoder_event(dp,0,"status: %s, %d bps, RAN %s, offset %+.0f Hz, frames %'llu bad %'llu other RAN %'llu, messages %'llu, packets %'llu drops %'llu dupes %'llu filled %'llu resyncs %'llu overruns %'llu",
		st.frame_locked ? "locked" : "searching",dp->rate,ran,st.afc_offset,
		(unsigned long long)dp->frames,(unsigned long long)dp->bad,(unsigned long long)dp->other_ran,
		(unsigned long long)dp->messages,
		(unsigned long long)atomic_load(&sp->packets),(unsigned long long)atomic_load(&sp->drops),
		(unsigned long long)atomic_load(&sp->dupes),(unsigned long long)atomic_load(&sp->filled),
		(unsigned long long)atomic_load(&sp->resyncs),(unsigned long long)atomic_load(&sp->overruns));
}

// ---------------- sites ----------------

static char const *Site_keys[] = { "system", "site", "freq", "channel", "frequency-base", "frequency-step",
  "dfa-base", "dfa-step", "ran", NULL };

// Make a site, its tracker as 'config' says, and put it in the list. NULL if there is no memory.
// Sites_mutex held, or no thread started yet
static struct site *new_site(struct nxdn_trunk_config const *config){
  struct site *site = calloc(1,sizeof *site);
  if(site == NULL)
    return NULL;
  if((site->trunk = create_nxdn_trunk(config,trunk_event,site)) == NULL){
    FREE(site);
    return NULL;
  }
  pthread_mutex_init(&site->lock,NULL);
  site->next = Sites;
  Sites = site;
  return site;
}

// The command line's part of a tracker's configuration
static struct nxdn_trunk_config trunk_config(void){
  struct nxdn_trunk_config const config = {
    .follow_encrypted = Follow_encrypted,
    .max_calls = Max_calls,
    .allow = Allow,
    .nallow = Nallow,
    .deny = Deny,
    .ndeny = Ndeny,
    .ran = Ran,
  };
  return config;
}

static double site_frequency(char const *file,dictionary const *table,char const *section,char const *key){
  char const * const s = config_getstring(table,section,key,NULL);
  if(s == NULL)
    return 0;
  double const hz = parse_frequency(s,false);
  if(!(hz > 0)){
    fprintf(stderr,"%s [%s]: bad %s %s\n",file,section,key,s);
    exit(EX_USAGE);
  }
  return hz;
}

// The sites file: one section per site, its frequencies and, in the same order, their channel numbers.
// Before any thread is started
static void load_sites(char const *file,dictionary const *table){
  int const nsect = iniparser_getnsec(table);
  for(int sect=0; sect < nsect; sect++){
    char const * const name = iniparser_getsecname(table,sect);
    if(chanfile_global(name))
      continue; // the radiod, and what the channels asked of it have in common: chanfile.c
    config_validate_section(stderr,table,name,Site_keys,Chanfile_keys);
    char const * const freqs = config_getstring(table,name,"freq",NULL);
    if(freqs == NULL){
      fprintf(stderr,"%s [%s]: no freq: skipped\n",file,name);
      continue;
    }
    struct nxdn_trunk_channel *channels = NULL;
    int nchannels = 0;
    char *fbuf = strdup(freqs),*cbuf = strdup(config_getstring(table,name,"channel",""));
    assert(fbuf != NULL && cbuf != NULL);
    char *fsave = NULL,*csave = NULL;
    char const *c = strtok_r(cbuf," \t,\"",&csave);
    for(char const *f = strtok_r(fbuf," \t,\"",&fsave); f != NULL; f = strtok_r(NULL," \t,\"",&fsave)){
      double const hz = parse_frequency(f,false);
      if(!(hz > 0)){
	fprintf(stderr,"%s [%s]: bad frequency %s\n",file,name,f);
	exit(EX_USAGE);
      }
      unsigned long number = 0;
      if(c != NULL){
	char *ptr = NULL;
	number = strtoul(c,&ptr,0);
	if(ptr == c || *ptr != '\0' || number > 1023){
	  fprintf(stderr,"%s [%s]: bad channel %s: 1-1023, or 0 if not known\n",file,name,c);
	  exit(EX_USAGE);
	}
	c = strtok_r(NULL," \t,\"",&csave);
      }
      channels = realloc(channels,(size_t)(nchannels + 1) * sizeof *channels);
      assert(channels != NULL);
      channels[nchannels].freq_hz = (uint64_t)llrint(hz);
      channels[nchannels++].number = (uint16_t)number;
    }
    if(c != NULL){
      fprintf(stderr,"%s [%s]: more channel numbers than frequencies\n",file,name);
      exit(EX_USAGE);
    }
    FREE(fbuf);
    FREE(cbuf);
    struct nxdn_trunk_config config = trunk_config();
    // A frequency whose number isn't given is the site's all the same; number 0 is never granted
    config.channels = channels;
    config.nchannels = nchannels;
    config.base_hz = (uint64_t)llrint(site_frequency(file,table,name,"frequency-base"));
    config.step_hz = (uint64_t)llrint(site_frequency(file,table,name,"frequency-step"));
    config.dfa_base_hz = (uint64_t)llrint(site_frequency(file,table,name,"dfa-base"));
    config.dfa_step_hz = (uint64_t)llrint(site_frequency(file,table,name,"dfa-step"));
    config.ran = config_getint(table,name,"ran",-1);
    if(config.ran < -1 || config.ran > 63){
      fprintf(stderr,"%s [%s]: bad ran %d: 0-63\n",file,name,config.ran);
      exit(EX_USAGE);
    }
    if(nchannels > NXDN_TRUNK_MAX_CHANNELS)
      fprintf(stderr,"%s [%s]: only the first %d channel numbers are used\n",file,name,NXDN_TRUNK_MAX_CHANNELS);
    struct site * const site = new_site(&config);
    if(site == NULL){
      fprintf(stderr,"%s [%s]: can't create the site\n",file,name);
      exit(EX_SOFTWARE);
    }
    site->configured = true;
    snprintf(site->name,sizeof site->name,"%s/%s",config_getstring(table,name,"system",name),config_getstring(table,name,"site",name));
    site->channels = channels;
    site->nchannels = nchannels;
    if(Verbose)
      fprintf(stderr,"site %s: %d channels\n",site->name,site->nchannels);
  }
}

// A site for a channel that belongs to no other: the one it had before, if it has been here. Sites_mutex held
static struct site *own_site(struct decoder *dp){
  struct session const * const sp = dp->sp;
  for(struct site *s = Sites; s != NULL; s = s->next)
    if(!s->configured && s->ssrc == sp->ssrc && same_socket(&s->sender,&sp->sender))
      return s;
  struct nxdn_trunk_config const config = trunk_config();
  struct site * const site = new_site(&config);
  if(site != NULL){
    site->ssrc = sp->ssrc;
    site->sender = sp->sender;
  }
  return site;
}

// Which site the channel belongs to now, for each block. A site that asked for it comes first, the one
// it is with before any other; then the sites file; then one of its own. A channel with none of the first
// stays where it is: one configured in radiod goes on being heard after a site has let it go
static void find_home(struct decoder *dp){
  struct session const * const sp = dp->sp;
  if(dp->radio < 0){
    pthread_mutex_lock(&Ctl_mutex);
    dp->radio = find_radio(&sp->radio);
    pthread_mutex_unlock(&Ctl_mutex);
  }
  uint64_t const frequency = (uint64_t)llrint(dp->frequency);
  struct site *home = NULL;
  uint64_t trunk_freq = frequency;
  pthread_mutex_lock(&Sites_mutex);
  if(dp->radio >= 0 && !dp->control){
    for(struct site *s = Sites; s != NULL; s = s->next){
      pthread_mutex_lock(&s->lock);
      struct vchan const * const vc = vchan_ssrc(s,dp->radio,sp->ssrc);
      if(vc != NULL && (home == NULL || s == dp->site)){
	home = s;
	trunk_freq = vc->freq_hz; // as the grant gives it; radiod's status may report it rounded
      }
      pthread_mutex_unlock(&s->lock);
    }
  }
  if(home == NULL){
    if(dp->site != NULL){
      pthread_mutex_unlock(&Sites_mutex);
      return;
    }
    for(struct site *s = Sites; s != NULL && home == NULL; s = s->next)
      for(int i=0; i < s->nchannels && home == NULL; i++) // fixed since load_sites()
	if(s->channels[i].freq_hz == frequency)
	  home = s;
    if(home == NULL)
      home = own_site(dp);
  }
  pthread_mutex_unlock(&Sites_mutex);
  if(home == NULL || home == dp->site)
    return;
  if(dp->site != NULL)
    leave_site(dp);
  dp->site = home;
  dp->trunk_freq = trunk_freq;
  dp->foreign = dp->traffic = false;
  dp->ran_said = -1;
  nxdn_sacch_reset(&dp->sacch);
  pthread_mutex_lock(&home->lock);
  home->ndecoders++;
  pthread_mutex_unlock(&home->lock);
}

// The channel is the site's no more: it was retuned, closed, or asked for by another site. What was
// heard on it ends, and with the last of a site's channels everything it follows does
static void leave_site(struct decoder *dp){
  struct site * const site = dp->site;
  nxdn_audio_end(dp->audio);
  int64_t now = site_lock(site,dp,dp->block_time);
  nxdn_trunk_signal_lost(site->trunk,dp->trunk_freq,now);
  if(--site->ndecoders == 0){
    // Nothing would time its calls out: do it now, as if the time had passed
    site->now = now += NXDN_TRUNK_CALL_TIMEOUT + 1;
    nxdn_trunk_tick(site->trunk,now);
    for(int i=0; i < MAX_VCHANS; i++)
      if(site->vchans[i].used)
	drop_vchan(dp,&site->vchans[i]);
  }
  site_unlock(site,dp);
  dp->site = NULL;
  dp->control = false;
}

// Take a site's lock, and the time to give its tracker: 'when' (0: our own clock), but never back
static int64_t site_lock(struct site *site,struct decoder *dp,int64_t when){
  if(when == 0)
    when = gps_time_ns();
  pthread_mutex_lock(&site->lock);
  site->dp = dp;
  if(when > site->now)
    site->now = when;
  return site->now;
}

// Let go of the site's lock, then do what was put off until then
static void site_unlock(struct site *site,struct decoder *dp){
  site->dp = NULL;
  dp->frame_time = 0;
  uint64_t const lost = site->lost_work;
  site->lost_work = 0;
  pthread_mutex_unlock(&site->lock);
  for(int i=0; i < dp->nwork; i++){
    struct work const * const w = &dp->work[i];
    switch(w->kind){
    case WORK_LOG:
      if(site->name[0] != '\0')
	decoder_event(dp,w->when,"%s %s",site->name,w->text);
      else
	decoder_event(dp,w->when,"%s",w->text);
      break;
    case WORK_TAKE_OVER:
      take_over(site,w->radio,w->ssrc);
      break;
    case WORK_RELEASE:
      release_channel(w->radio,w->ssrc);
      break;
    }
  }
  dp->nwork = 0;
  if(lost != 0)
    decoder_event(dp,0,"%'llu events lost: too many at once",(unsigned long long)lost);
}

static struct work *add_work(struct decoder *dp,enum work_kind kind){
  if(dp->nwork == MAX_WORK){
    dp->site->lost_work++;
    return NULL;
  }
  struct work * const w = &dp->work[dp->nwork++];
  w->kind = kind;
  return w;
}

static void add_log(struct decoder *dp,int64_t when,char const *fmt,...){
  struct work * const w = add_work(dp,WORK_LOG);
  if(w == NULL)
    return;
  w->when = when;
  va_list ap;
  va_start(ap,fmt);
  vsnprintf(w->text,sizeof w->text,fmt,ap);
  va_end(ap);
}

// ---------------- following ----------------

static struct fcall *find_call(struct site *site,uint32_t id){
  if(id == 0)
    return NULL;
  for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++)
    if(site->calls[i].used && site->calls[i].id == id)
      return &site->calls[i];
  return NULL;
}

static struct vchan *vchan_ssrc(struct site *site,int radio,uint32_t ssrc){
  for(int i=0; i < MAX_VCHANS; i++){
    struct vchan * const vc = &site->vchans[i];
    if(vc->used && vc->ssrc == ssrc && vc->radio == radio)
      return vc;
  }
  return NULL;
}

// The tracker's handler: it runs inside an nxdn_trunk_*() call, under the site's lock, on the thread of
// site->dp. Only the site's bookkeeping, requests to radiod and the work list here
static void trunk_event(void *arg,struct nxdn_trunk_event const *e){
  struct site * const site = arg;
  struct decoder * const dp = site->dp;
  assert(dp != NULL);
  // The tracker's time never goes back, so it runs up to a block ahead of the frame an event is about
  int64_t const when = dp->frame_time != 0 ? dp->frame_time : e->time;
  switch(e->type){
  case NXDN_TRUNK_CALL_START:
  case NXDN_TRUNK_CALL_UPDATE:
  case NXDN_TRUNK_CALL_TALKER:
  case NXDN_TRUNK_CALL_ALIAS:
  case NXDN_TRUNK_CALL_END:
    break;
  case NXDN_TRUNK_OTHER:
    // A grant whose channel can't be read yet, for one, comes twice a second
    if(!logged_lately(dp,~0u,e->text,strlen(e->text),when))
      add_log(dp,when,"%s",e->text);
    return;
  default:
    add_log(dp,when,"%s",e->text);
    return;
  }

  struct fcall *fc = find_call(site,e->call_id);
  bool const first = fc == NULL && e->type != NXDN_TRUNK_CALL_END && e->call_id != 0;
  if(first){
    // As many of them as the tracker has calls, so there is room
    for(int i=0; i < NXDN_TRUNK_MAX_CALLS && fc == NULL; i++)
      if(!site->calls[i].used)
	fc = &site->calls[i];
    if(fc != NULL){
      memset(fc,0,sizeof *fc);
      fc->used = true;
      fc->id = e->call_id;
    }
  }
  if(e->type == NXDN_TRUNK_CALL_END){
    if(fc != NULL){
      add_log(dp,when,"%s after %.1f s of clear voice%s",e->text,fc->clear_ms * 1e-3,
	      fc->encrypted_ms != 0 ? " and some encrypted" : "");
      fc->used = false;
    } else
      add_log(dp,when,"%s",e->text);
    let_go(site,dp,e->call_id);
    return;
  }
  if(fc == NULL){
    add_log(dp,when,"%s",e->text); // not tracked: the table is full
    return;
  }
  fc->follow = (e->flags & NXDN_TRUNK_F_FOLLOW) != 0;
  memcpy(fc->alias,e->alias,sizeof fc->alias);

  // The control channel repeats a call's grant all through the call: a line only when something changed
  uint32_t signature = 2166136261u;
  uint32_t const parts[] = { e->flags & ~(uint32_t)(NXDN_TRUNK_F_GRANT | NXDN_TRUNK_F_SEED | NXDN_TRUNK_F_TRAFFIC), (uint32_t)e->freq_hz, e->destination, e->source,
    e->cipher, e->key_id, (uint32_t)e->why_not };
  for(size_t i=0; i < sizeof parts / sizeof parts[0]; i++)
    signature = (signature ^ parts[i]) * 16777619u;
  if(e->type != NXDN_TRUNK_CALL_UPDATE || signature != fc->signature || Verbose > 1)
    add_log(dp,when,"%s",e->text);
  fc->signature = signature;

  if(!fc->follow || (e->flags & NXDN_TRUNK_F_MOVED))
    let_go(site,dp,e->call_id);
  if(fc->follow)
    want_channel(site,dp,e);
}

// A followed call needs its channel. The site's own for that frequency if it has one, in use or kept;
// else one is asked of each radiod in turn, the grant's own first. Under the site's lock
static void want_channel(struct site *site,struct decoder *dp,struct nxdn_trunk_event const *e){
  if(!Follow || e->freq_hz == 0)
    return;
  int const rate = e->rate == 4800 || e->rate == 9600 ? e->rate : dp->rate; // not said: the control channel's
  struct vchan *vc = NULL;
  for(int i=0; i < MAX_VCHANS && vc == NULL; i++)
    if(site->vchans[i].used && site->vchans[i].freq_hz == e->freq_hz)
      vc = &site->vchans[i];
  if(vc != NULL && vc->call_id == e->call_id && vc->rate == rate)
    return; // hang_tick() keeps it alive
  // Only a grant asks for a channel: the one that starts the call, and again each that repeats it, since
  // the first may have come before radiod could be asked. Anything else is about a channel already here:
  // a call found by its voice, or one whose new talker is clear. One of ours is the call's from now on
  bool const granted = (e->type == NXDN_TRUNK_CALL_START && !(e->flags & NXDN_TRUNK_F_TRAFFIC))
    || (e->flags & (NXDN_TRUNK_F_GRANT | NXDN_TRUNK_F_MOVED)) != 0;
  if(!granted){
    if(vc != NULL){
      vc->call_id = e->call_id;
      vc->kept = 0;
    }
    return;
  }
  for(int i=0; i < site->nunreachable; i++)
    if(site->unreachable[i] == e->freq_hz)
      return;

  bool asked = false,refused = false;
  pthread_mutex_lock(&Ctl_mutex);
  int const from = vc != NULL ? vc->radio : dp->radio >= 0 ? dp->radio : 0;
  int const tries = vc != NULL ? 1 : Nradios;
  for(int k=0; k < tries && !asked; k++){
    int const r = (from + k) % Nradios;
    struct radio * const rp = &Radios[r];
    if(!rp->have_format || !chanctl_ready(rp->ctl)){
      refused = false; // too soon to say
      break;
    }
    bool no = false;
    for(int i=0; i < site->nrefused && !no; i++)
      no = site->refused[i].freq_hz == e->freq_hz && site->refused[i].radio == r;
    if(no){
      refused = true;
      continue;
    }
    struct chanctl_format format = rp->format;
    format.samprate = (int)nxdn_rx_samprate(rate);
    format.high = filter_edge(rate);
    format.low = -format.high;
    int const pt = pt_from_info(format.samprate,format.channels,format.encoding); // as radiod chooses it
    format.pt = pt > 0 ? pt : 0; // 0: unknown, taken from the new channel's status
    uint32_t const ssrc = vc != NULL ? vc->ssrc : chanctl_ssrc(rp->ctl,(double)e->freq_hz,&format);
    if(ssrc == 0)
      break;
    if(vc == NULL){
      // Its entry first, so that the channel's thread finds it. A free one, or the one kept longest
      struct vchan *slot = NULL;
      for(int i=0; i < MAX_VCHANS; i++){
	struct vchan * const v = &site->vchans[i];
	if(!v->used){
	  slot = v;
	  break;
	}
	if(v->kept != 0 && (slot == NULL || v->kept < slot->kept))
	  slot = v;
      }
      if(slot == NULL)
	break; // can't be: there are more than there can be calls
      if(slot->used)
	drop_vchan(dp,slot);
      memset(slot,0,sizeof *slot);
      slot->radio = r;
      slot->ssrc = ssrc;
      slot->freq_hz = e->freq_hz;
      // The offset is the front end's as much as the site's: no use on another
      slot->seed = (e->flags & NXDN_TRUNK_F_SEED) != 0 && r == dp->radio;
      slot->seed_hz = e->seed_offset_hz;
      slot->used = true;
      vc = slot;
    }
    if(chanctl_request(rp->ctl,ssrc,(double)e->freq_hz,&format,Lifetime) < 0){
      int const err = errno;
      vc->used = false;
      vc = NULL;
      if(err == ERANGE){
	refused = true;
	if(site->nrefused < MAX_REFUSED){
	  site->refused[site->nrefused].freq_hz = e->freq_hz;
	  site->refused[site->nrefused++].radio = r;
	}
      } else if(err == EEXIST || err == EAGAIN){
	refused = false; // someone else has that SSRC now, or radiod has restarted: the next grant asks afresh
	break;
      } else
	add_log(dp,e->time,"can't ask radiod for %.6lf MHz: %s",e->freq_hz * 1e-6,strerror(err));
      continue;
    }
    asked = true;
    if(chanctl_ours(rp->ctl,ssrc)){
      bool known = false;
      for(int i=0; i < Nasked && !known; i++)
	known = Asked[i].radio == r && Asked[i].ssrc == ssrc;
      if(!known && Nasked < MAX_ASKED){
	Asked[Nasked].radio = r;
	Asked[Nasked++].ssrc = ssrc;
      }
    }
  }
  pthread_mutex_unlock(&Ctl_mutex);
  if(asked){
    if(Verbose && vc->call_id == 0)
      add_log(dp,e->time,"channel %.6lf MHz ssrc %u %s",vc->freq_hz * 1e-6,vc->ssrc,vc->kept != 0 ? "used again" : "asked for");
    vc->rate = rate;
    vc->call_id = e->call_id;
    vc->kept = 0;
    vc->refreshed = site->now;
    struct work * const w = add_work(dp,WORK_TAKE_OVER);
    if(w != NULL){
      w->radio = vc->radio;
      w->ssrc = vc->ssrc;
    }
  } else if(refused){
    add_log(dp,e->time,"can't follow calls on %.6lf MHz: outside the front end's coverage; not asking again",
	    e->freq_hz * 1e-6);
    if(site->nunreachable < MAX_REFUSED)
      site->unreachable[site->nunreachable++] = e->freq_hz;
  }
}

// The call no longer needs its channel, if it has one: kept for the hang time, or let go now. Under the
// site's lock
static void let_go(struct site *site,struct decoder *dp,uint32_t call_id){
  for(int i=0; i < MAX_VCHANS; i++){
    struct vchan * const vc = &site->vchans[i];
    if(!vc->used || vc->call_id != call_id)
      continue;
    vc->call_id = 0;
    if(Hangtime > 0)
      vc->kept = site->now;
    else
      drop_vchan(dp,vc);
  }
}

static void drop_vchan(struct decoder *dp,struct vchan *vc){
  if(Verbose)
    add_log(dp,dp->site->now,"channel %.6lf MHz ssrc %u let go",vc->freq_hz * 1e-6,vc->ssrc);
  vc->used = false;
  struct work * const w = add_work(dp,WORK_RELEASE);
  if(w != NULL){
    w->radio = vc->radio;
    w->ssrc = vc->ssrc;
  }
}

// A few times a second: every channel in use or kept is kept alive, and one kept long enough let go.
// Under the site's lock
static void hang_tick(struct site *site,struct decoder *dp){
  for(int i=0; i < MAX_VCHANS; i++){
    struct vchan * const vc = &site->vchans[i];
    if(!vc->used)
      continue;
    if(vc->kept != 0 && isfinite(Hangtime) && site->now - vc->kept >= llrint(Hangtime * BILLION)){
      drop_vchan(dp,vc);
      continue;
    }
    if(site->now - vc->refreshed >= Refresh){
      vc->refreshed = site->now;
      pthread_mutex_lock(&Ctl_mutex);
      if(chanctl_refresh(Radios[vc->radio].ctl,vc->ssrc) < 0 && errno == ENOENT)
	vc->used = false; // radiod has let it go: the call's next grant asks for it afresh
      pthread_mutex_unlock(&Ctl_mutex);
    }
  }
}

// This site has asked for the channel: another that only keeps it forgets it, so its thread comes over
// (find_home()). Without any site's lock held
static void take_over(struct site *site,int radio,uint32_t ssrc){
  pthread_mutex_lock(&Sites_mutex);
  for(struct site *s = Sites; s != NULL; s = s->next){
    if(s == site)
      continue;
    pthread_mutex_lock(&s->lock);
    struct vchan * const vc = vchan_ssrc(s,radio,ssrc);
    if(vc != NULL && vc->kept != 0)
      vc->used = false;
    pthread_mutex_unlock(&s->lock);
  }
  pthread_mutex_unlock(&Sites_mutex);
}

// The site's own entry for the channel is gone: release it, unless another site has one, whose it then
// is. Without any site's lock held; every site's is until the release is sent, so another site's
// request either has its entry seen here or comes after the release, and revives the channel. That
// includes this one's own: another of its threads may have asked for the channel again meanwhile
static void release_channel(int radio,uint32_t ssrc){
  bool needed = false;
  pthread_mutex_lock(&Sites_mutex);
  for(struct site *s = Sites; s != NULL; s = s->next){
    pthread_mutex_lock(&s->lock);
    if(vchan_ssrc(s,radio,ssrc) != NULL)
      needed = true;
  }
  if(!needed){
    pthread_mutex_lock(&Ctl_mutex);
    chanctl_release(Radios[radio].ctl,ssrc);
    pthread_mutex_unlock(&Ctl_mutex);
  }
  for(struct site *s = Sites; s != NULL; s = s->next)
    pthread_mutex_unlock(&s->lock);
  pthread_mutex_unlock(&Sites_mutex);
}

// ---------------- helpers ----------------

// Add to a list of talkgroups: numbers and ranges, comma separated. Exits if it can't be read
static int parse_talkgroups(uint16_t *list,int n,char const *arg){
  char const *cp = arg;
  while(*cp != '\0'){
    char *end = NULL;
    long const a = strtol(cp,&end,0);
    long b = a;
    if(end == cp || a < 1 || a > 65535)
      goto bad;
    cp = end;
    if(*cp == '-'){
      b = strtol(cp + 1,&end,0);
      if(end == cp + 1 || b < a || b > 65535)
	goto bad;
      cp = end;
    }
    for(long g = a; g <= b; g++){
      if(n == MAX_TALKGROUPS){
	fprintf(stderr,"Too many talkgroups; max %d\n",MAX_TALKGROUPS);
	exit(EX_USAGE);
      }
      list[n++] = (uint16_t)g;
    }
    if(*cp == ',')
      cp++;
    else if(*cp != '\0')
      goto bad;
  }
  return n;
 bad:
  fprintf(stderr,"Bad talkgroup list \"%s\": numbers 1-65535 or ranges, comma separated\n",arg);
  exit(EX_USAGE);
}

// Event for a channel from its decode thread
static void decoder_event(struct decoder const *dp,int64_t when,char const *fmt,...){
  va_list ap;
  va_start(ap,fmt);
  log_event(dp->sp->ssrc,dp->frequency,when,fmt,ap);
  va_end(ap);
}
