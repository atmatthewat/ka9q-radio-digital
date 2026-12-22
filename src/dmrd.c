// DMR decoder daemon for ka9q-radio
// Reads complex baseband (I/Q) RTP streams from radiod, runs one DMR receiver per SSRC (a repeater
// output, both timeslots), logs each transmission, one timestamped line per event, on standard
// output, and sends the clear voice it decodes as RTP audio streams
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
#include "p25audio.h"
#include "dmr.h"
#include "dmrchan.h"
#include "dmrsite.h"
#include "dmraudio.h"
#include "dmrvote.h"
#include "dmrpacket.h"
#include "chanctl.h"
#include "chanfile.h"
#include "iqinput.h"
#include "version.h"

// Theory of operation
//
// Threads, sessions and the queue are iqinput.c's: one input thread reads every status and data
// packet of every input group, and each channel's samples go, in order and with the time of the
// signal, to the channel's own decode thread (decode_task()). What dmrd does on the input thread
// besides is keep the radiods' command handles (observe_radio()), look for dark sites (hunt()) and
// close a followed channel as soon as radiod has let it go.
//
// One carrier, both slots. Each channel's decode thread runs one struct dmr_chan (dmrchan.c): the
// receiver, the burst sink, the message layer and the call tracker of one carrier. A DMR carrier has
// two timeslots, each with its own transmissions; the tracker labels every voice frame clear,
// encrypted or unconfirmed, and only frames labelled clear are decoded to speech (the hard rule:
// audio of encrypted frames is never put out).
//
// Streams and SSRCs. A group call's speech has the talkgroup as its SSRC, whichever channel carries
// it, as p25d's trunked group calls do, so a listener sees one stream per talkgroup. That matters
// for DMR more than for P25: a wide-area call on a multi-site system (Capacity Plus, IP Site
// Connect) is carried at the same moment by every repeater of the call's sites, and a listener
// monitoring them all would otherwise hear it once per repeater. So every channel's clear frames go
// to one voter (dmrvote.c), which lines the repeaters' copies of the call up and plays each frame
// from the copy received with the fewest errors, falling back to whichever repeater is still
// sending when copies do not line up. A unit-to-unit call, and voice whose destination is not known
// yet, goes out under the channel's SSRC times ten plus the slot (e.g. 4534251); a talkgroup can
// reach such a number only above 1,342,177 (a DMR talkgroup has 24 bits; on a system using larger
// ones two streams could meet: a later change maps them explicitly).
//
// Sites and following. What a site's channels share (its identity, channel map, rest channel, the
// control log) is the site layer's (dmrsite.c), kept apart from the per-channel decoders: a site's
// channels may come from more than one radiod and run on different threads. Each channel of a site
// (from the sites file, -f, or one site per carrier without it) is attached to it, and the site hands
// back the channels its messages announce. Which to ask for is decided here (follow(): -g, -x, -m),
// and which radiod serves a frequency by asking each in turn until one covers it; a channel dmrd asked
// for is kept while it carries a wanted call (keep_followed()). A dark site's other repeaters are
// probed one at a time to find its control or rest channel (hunt()).

// One timeslot's transmission, as the voter knows it
struct slot {
  uint32_t ssrc;           // SSRC of the stream its frames go to, 0 = none yet
};

// Decode thread view of a channel
struct decoder {
  struct session *sp;
  struct dmr_chan *chan;
  double samprate;
  double frequency;        // of the block being decoded
  int64_t block_time;      // sender's time of the block's first sample, 0 if unknown
  uint64_t samples;        // since the decoder was created
  uint64_t next_report;    // sample count for the next -v status line
  float bb_power,n0,low,high;
  struct slot slot[2];
  // The carrier's site and its control log. One each per channel for now: grouping a system's
  // repeaters into sites, and sites into a system, is the site's job once dmrd is told which they are
  struct dmr_site *site;
  struct dmr_control_log *log;
  char channel_id[DMR_CHANNEL_ID_MAX]; // the SSRC, or the configured channel's id
  uint64_t site_clock;     // the site's clock, us, never going back
  struct configured_site *configured; // the site from the sites file the carrier belongs to, else NULL
  struct configured_channel *configured_channel; // its channel there
  char const *system_name; // "DMR", or the configured site's system
  uint64_t refresh_voice[3]; // voice bursts by timeslot (0 not known) when a followed channel was last kept alive
  uint64_t refresh_bursts; // bursts, likewise
  int64_t next_refresh;    // signal time of the next check, ns
};

// A site from the sites file (-f): its repeaters, the site state and control log they share, which
// outlive the channels. Which channel is which is decided by frequency, so nothing here assumes the
// channels come from one radiod
struct configured_channel {
  uint64_t frequency_hz;
  uint16_t lcn;
  char channel_id[DMR_CHANNEL_ID_MAX];
  _Atomic uint32_t ssrc;   // of the session decoding it, 0 for none yet
};
struct configured_site {
  char system_name[DMR_SITE_NAME_MAX];
  char site_name[DMR_SITE_NAME_MAX];
  int color_code;
  bool learn_crc_masks;
  bool compressed_talkgroups;
  bool xpt_addresses;      // type hytera_xpt
  struct dmr_site *site;
  struct dmr_control_log *log;
  _Atomic int64_t latest;  // the latest signal time any of its channels has decoded, ns since the GPS epoch
  _Atomic uint64_t site_clock;
  _Atomic int64_t last_heard;  // when (wall, ns) one of its channels last decoded a burst; 0 not yet
  int64_t hunt_start;          // hunting (the input thread's): when the site was first seen dark
  int probe_next;              // the next channel to probe
  int64_t probe_until;
  int nchannels;
  struct configured_channel *channels;
};

// Command line params
const char *App_path;
int Verbose;
static char const *Locale;
static int Update = 10;
static char const *Output;            // speech output group (--pcm-out), NULL for none
static char const *Name;              // service name the speech is advertised under; NULL: not advertised
static char const *Packet_output;     // packet stream group (--data-out), NULL for none
static int Mcast_ttl = DEFAULT_TTL;
static int IP_tos = DEFAULT_IP_TOS;
static int Color_code = -1;           // -c: pinned 0-15, -1 tracked, -2 any
static bool Mobile;                   // -M: also MS and direct mode syncs (simplex, talkaround)
static bool Stations_bs = true,Stations_ms,Stations_direct,Stations_auto; // -s
static bool Learn_crc_masks;          // -L: accept messages whose CRC fails with a residual seen twice
static enum dmr_system_type System_type = DMR_SYSTEM_CONVENTIONAL; // -y
static char const *Sites_file;        // -f
static struct chanfile *Channels;     // those the file asks radiod for; NULL: none
static struct chanfile_form const Forms[] = { { 19200, 6250 }, { 0, 0 } }; // four samples a symbol, the whole 12.5 kHz channel
static struct configured_site *Sites;
static int Nsites;

// Call following: the radiods channels may be asked of, each by its command group as its channels'
// status names it, with a channel's format to ask in. Which radiod serves a frequency is decided by
// asking each in turn until one covers it (follow()), so a site may span receivers
#define MAX_RADIOS 8
struct radio {
  struct sockaddr_storage control;
  struct chanctl *ctl;
  struct chanctl_format format;  // of an I/Q channel dmrd decodes from it, not one it asked for
  bool have_format;
};
static struct radio Radios[MAX_RADIOS];
static int Nradios;
static pthread_mutex_t Ctl_mutex = PTHREAD_MUTEX_INITIALIZER; // Radios, and every chanctl call
static bool Follow = true;            // -n: don't
static double Hold = 5.0;             // -H: a followed channel is kept this long after the last sign of a call
static bool Hold_forever;             // -H forever: it is kept for as long as dmrd runs (hold_channels())
static double const Held_lifetime = 10; // s, of a channel so kept: what it would outlive dmrd by if that died
static int const Ctl_ttl = 1;         // commands to radiod, as tune and control send them
#define MAX_ASKED 256
// What a channel dmrd asked for is wanted for now, by timeslot: what the latest announcement of each of
// its timeslots said (follow()), or the hunt. A carrier with a wanted call on either timeslot is counted
// by -m, once; a timeslot's voice keeps the carrier unless that timeslot's call was refused, so a call
// refused on one timeslot does not let the other's wanted call go
enum asked_for {
  ASKED_NONE,                         // nothing announced for this timeslot
  ASKED_CALL,                         // a call to follow
  ASKED_UNWANTED,                     // a call refused (-g, -x, -m): left to run out
  ASKED_REST,                         // a site's rest channel
  ASKED_PROBE,                        // hunting a dark site's control channel
};
static struct {
  uint32_t ssrc;                      // SSRCs dmrd created in radiod (chanctl_ours(); under Ctl_mutex): a
  int radio;                          // decoder on one is a followed channel, even once radiod has let it go
  int64_t logged;
  enum asked_for purpose[2];          // TS1, TS2
  bool held;                          // -H forever, and it has been wanted for a call or as a rest channel
  int64_t last_call;                  // -H forever: last sign of a call there, since it stays up without one
} Asked[MAX_ASKED];
static int Nasked;
// SSRCs a decoder runs on (under Ctl_mutex; a session per sender, so an SSRC may be here twice): a
// channel radiod carries before its status has been seen or the site knows the decoder is on it, which
// follow() must not ask for (a command to a channel radiod made would give it a lifetime)
#define MAX_LIVE 1024
static uint32_t Live[MAX_LIVE];
static int Nlive;
struct tg_range { uint32_t lo,hi; };
#define MAX_TG_RANGES 64
static struct tg_range Allow[MAX_TG_RANGES],Deny[MAX_TG_RANGES]; // -g, -x
static int Nallow,Ndeny;
static int Max_calls;                 // -m: calls followed at once, 0 = no limit

// Global variables
static struct p25_audio_group *Audio_group;
static struct p25_audio_group *Packet_group; // NULL without --data-out
static struct dmr_voter *Voter;       // NULL without --pcm-out or a vocoder

static void *decode_task(void *arg);
static void look_around(int64_t now);
static char const *followed_gone(struct session const *sp,int64_t now);
static void decoder_started(struct session *sp);
static void decoder_stopped(struct session *sp);
static void decoder_event(struct decoder const *dp,int64_t when,char const *fmt,...) __attribute__((format(printf,3,4)));
static void voice_frame(void *arg,struct dmr_chan_frame const *f);
static void voice_event(void *arg,struct dmr_chan_event const *e);
static void voice_log(void *arg,int64_t when,char const *text);
static void voice_notice(void *arg,int64_t when,char const *text);
static void data_packet(void *arg,struct dmr_data_packet const *p);
static void data_single_block(void *arg,struct dmr_usbd const *u);
static void status_line(struct decoder const *dp);
static void vote_end(void *arg,struct dmr_vote_result const *r);
static void control_line(void *arg,struct dmr_control_line const *line);
static void control_clear(void *arg,struct dmr_site_context const *channel,uint8_t slot,char const *reason);
static int64_t control_wall_clock(void *arg);
static uint64_t control_site_clock(void *arg);
static void load_sites(char const *file,dictionary const *table);
static void site_summaries(void);
static void free_sites(void);
static struct configured_site *find_site(uint64_t frequency_hz,struct configured_channel **channel);
static void site_line(void *arg,struct dmr_control_line const *line);
static int64_t site_wall_clock(void *arg);
static uint64_t site_site_clock(void *arg);
static void observe_radio(struct session *sp);
static void site_follow(void *arg,struct dmr_site *site,struct dmr_follow const *f);
static void channel_follow(void *arg,struct dmr_site *site,struct dmr_follow const *f);
static void keep_followed(struct decoder *dp,int64_t now);
static void hunt(int64_t now);
static void hold_channels(void);
static int parse_ranges(struct tg_range *list,int n,char const *arg);

static struct option Options[] = {
  {"iface", required_argument, NULL, 'A'},
  {"color-code", required_argument, NULL, 'c'},
  {"hold", required_argument, NULL, 'H'},
  {"learn-crc-masks", no_argument, NULL, 'L'},
  {"talkgroups", required_argument, NULL, 'g'},
  {"exclude", required_argument, NULL, 'x'},
  {"max-calls", required_argument, NULL, 'm'},
  {"no-follow", no_argument, NULL, 'n'},
  {"sites", required_argument, NULL, 'f'},
  {"config", required_argument, NULL, 'f'},
  {"input", required_argument, NULL, 'I'},
  {"locale", required_argument, NULL, 'l'},
  {"mobile", no_argument, NULL, 'M'},
  {"stations", required_argument, NULL, 's'},
  {"name", required_argument, NULL, 'N'},
  {"source", required_argument, NULL, 'o'},
  {"tos", required_argument, NULL, 'p'},
  {"pcm-out", required_argument, NULL, 'R'},
  {"data-out", required_argument, NULL, 'D'},
  {"ssrc", required_argument, NULL, 'S'},
  {"timeout", required_argument, NULL, 't'},
  {"ttl", required_argument, NULL, 'T'},
  {"update", required_argument, NULL, 'u'},
  {"verbose", no_argument, NULL, 'v'},
  {"version", no_argument, NULL, 'V'},
  {"system-type", required_argument, NULL, 'y'},
  {NULL, 0, NULL, 0},
};
static char const Optstring[] = "A:c:D:f:g:H:I:l:Lm:MnN:o:p:R:s:S:t:T:u:vVx:y:";

static void usage(void){
  fprintf(stderr,"Usage: %s [-v|--verbose] [-V|--version] [-l|--locale locale] [-A|--iface interface] [-o|--source <source-name-or-address>] [-S|--ssrc ssrc] [-t|--timeout seconds] [-u|--update seconds] [-c|--color-code n|any|track] [-M|--mobile] [-s|--stations bs|ms|direct|all|auto] [-L|--learn-crc-masks] [-y|--system-type conventional|capacity_plus|...] [-f|--config file] [-n|--no-follow] [-H|--hold seconds] [-g|--talkgroups list] [-x|--exclude list] [-m|--max-calls n] [-R|--pcm-out audio_mcast_address] [-D|--data-out packet_mcast_address] [-N|--name service_name] [-T|--ttl ttl] [-p|--tos tos] [-I|--input] iq_mcast_address [iq_mcast_address ...]\n",App_path);
}

int main(int argc,char *argv[]){
  App_path = argv[0];
  Locale = getenv("LANG");

  int c;
  while((c = getopt_long(argc,argv,Optstring,Options,NULL)) != EOF){
    switch(c){
    case 'A':
      Default_mcast_iface = optarg;
      break;
    case 'c':
      if(strcmp(optarg,"any") == 0)
        Color_code = -2;
      else if(strcmp(optarg,"track") == 0)
        Color_code = -1;
      else {
        char *ptr = NULL;
        long const x = strtol(optarg,&ptr,0);
        if(ptr == optarg || *ptr != '\0' || x < 0 || x > 15){
          fprintf(stderr,"Bad colour code \"%s\": 0-15, any or track\n",optarg);
          exit(EX_USAGE);
        }
        Color_code = (int)x;
      }
      break;
    case 'f':
      Sites_file = optarg;
      break;
    case 'y':
      if(!dmr_system_type_from_name(optarg,&System_type)){
        fprintf(stderr,"Unknown system type \"%s\": conventional, tier3, capacity_plus, linked_capacity_plus, connect_plus, capacity_max, hytera_xpt or hytera_tier3\n",optarg);
        exit(EX_USAGE);
      }
      break;
    case 'I':
      iq_add_input(optarg);
      break;
    case 'l':
      Locale = optarg;
      break;
    case 'n':
      Follow = false;
      break;
    case 's':
      Stations_bs = Stations_ms = Stations_direct = Stations_auto = false;
      if(strcmp(optarg,"bs") == 0)
        Stations_bs = true;
      else if(strcmp(optarg,"ms") == 0)
        Stations_ms = true;
      else if(strcmp(optarg,"direct") == 0)
        Stations_direct = true;
      else if(strcmp(optarg,"all") == 0 || strcmp(optarg,"auto") == 0){
        Stations_bs = Stations_ms = Stations_direct = true;
        Stations_auto = strcmp(optarg,"auto") == 0;
      } else {
        fprintf(stderr,"Bad --stations \"%s\": bs, ms, direct, all or auto\n",optarg);
        exit(EX_USAGE);
      }
      break;
    case 'L':
      Learn_crc_masks = true;
      break;
    case 'g':
      Nallow = parse_ranges(Allow,Nallow,optarg);
      break;
    case 'x':
      Ndeny = parse_ranges(Deny,Ndeny,optarg);
      break;
    case 'm':
      Max_calls = atoi(optarg);
      break;
    case 'H':
      Hold_forever = strcasecmp(optarg,"forever") == 0;
      if(Hold_forever)
        break;
      Hold = strtod(optarg,NULL);
      if(Hold < 1)
        Hold = 1;
      break;
    case 'M':
      Mobile = true;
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
    case 'D':
      Packet_output = optarg;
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
      print_version("dmrd");
      exit(EX_OK);
    default:
      usage();
      exit(EX_USAGE);
    }
  }
  setlocale(LC_ALL,Locale);
  setlinebuf(stdout);
  setlinebuf(stderr);
  if(Iq_input.ssrc != 0 && Follow){
    if(Verbose)
      fprintf(stderr,"%s: --ssrc given, not following calls\n",App_path);
    Follow = false;
  }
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
  if(p25_vocoder_name(P25_CODEC_AMBE2) == NULL)
    fprintf(stderr,"%s: built without a vocoder: no voice output\n",App_path);
  Iq_input.decode = decode_task;
  Iq_input.scan_interval = BILLION / 4; // often enough for the hunt, and to see a followed channel go
  Iq_input.scan = look_around;
  Iq_input.started = decoder_started;
  Iq_input.stopped = decoder_stopped;
  if(Follow || Channels != NULL)
    Iq_input.status = observe_radio;
  if(Follow)
    Iq_input.expired = followed_gone;
  iq_open();
  if(Output != NULL && p25_vocoder_name(P25_CODEC_AMBE2) != NULL){
    if((Audio_group = p25_audio_open(Output,Default_mcast_iface,Mcast_ttl,IP_tos,Name)) == NULL)
      exit(EX_TEMPFAIL);
    Voter = dmr_voter_create(Audio_group,DMR_VOTE_DELAY_MS * 1000000LL);
    dmr_voter_set_end_handler(Voter,vote_end,NULL);
    if(Verbose)
      fprintf(stderr,"%s: voice to %s (%s)\n",App_path,Output,p25_vocoder_name(P25_CODEC_AMBE2));
  }
  if(Packet_output != NULL){
    if((Packet_group = p25_datagrams_open(Packet_output,Default_mcast_iface,Mcast_ttl,IP_tos,DMR_PACKET_PT)) == NULL)
      exit(EX_TEMPFAIL);
    if(Verbose)
      fprintf(stderr,"%s: packet data to %s\n",App_path,Packet_output);
  }
  iq_catch_signals();
  if(Channels != NULL){
    chanfile_start(Channels,Ctl_ttl);
    while(Nradios < MAX_RADIOS && chanfile_radio(Channels,Nradios,&Radios[Nradios].control,&Radios[Nradios].ctl,&Radios[Nradios].format))
      Radios[Nradios++].have_format = true; // follow in the form of the file's channels
  }
  iq_input_loop(); // returns on a signal
  iq_close_sessions("shutdown");
  chanfile_stop(Channels);
  site_summaries();
  free_sites(); // after every channel has gone: their pending counts are written here
  for(int i=0; i < Nradios; i++)
    chanctl_destroy(Radios[i].ctl); // the channels followed are released
  dmr_voter_destroy(Voter);
  p25_audio_close(Audio_group);
  p25_audio_close(Packet_group);
  if(Verbose)
    fprintf(stderr,"%s: caught signal %d: %s\n",App_path,(int)Signal,strsignal(Signal));
  exit((Signal == SIGTERM || Signal == SIGINT) ? EX_OK : EX_SOFTWARE);
}

// ---------------------------------------------------------------------------
// What dmrd adds to the input loop (iqinput.c), all on the input thread

static bool was_asked(uint32_t ssrc);

// Before each look through the sessions
static void look_around(int64_t now){
  static int64_t next_summary;
  if(Verbose && Update > 0 && Nsites > 0 && now >= next_summary){
    if(next_summary != 0)
      site_summaries();
    next_summary = now + (int64_t)Update * BILLION;
  }
  if(Follow && Nsites > 0)
    hunt(now);
  if(Hold_forever)
    hold_channels();
}

// radiod sends a channel's I/Q without a break while it exists: a followed one whose data has
// stopped is gone, and closing it now means that if it is asked for again, the new channel
// (its own RTP timestamps, under the same SSRC) starts a session of its own, timed by its status
static char const *followed_gone(struct session const *sp,int64_t now){
  return sp->running && now - sp->last_data >= BILLION && was_asked(sp->ssrc) ? "followed channel released" : NULL;
}

static void decoder_started(struct session *sp){
  pthread_mutex_lock(&Ctl_mutex);
  if(Nlive < MAX_LIVE)
    Live[Nlive++] = sp->ssrc;
  pthread_mutex_unlock(&Ctl_mutex);
}

static void decoder_stopped(struct session *sp){
  pthread_mutex_lock(&Ctl_mutex);
  for(int i=0; i < Nlive; i++){
    if(Live[i] == sp->ssrc){
      Live[i] = Live[--Nlive];
      break;
    }
  }
  pthread_mutex_unlock(&Ctl_mutex);
}

// Each configured site's summary (the -v status lines; at shutdown, always)
static void site_summaries(void){
  for(int i=0; i < Nsites; i++){
    char summary[4096];
    dmr_site_summary(summary,sizeof summary,Sites[i].site);
    char ts[100];
    int64_t const latest = atomic_load(&Sites[i].latest);
    format_gpstime(ts,sizeof ts,latest != 0 ? latest : gps_time_ns());
    pthread_mutex_lock(&Output_mutex);
    fprintf(stdout,"%s %s\n",ts,summary); // the summary names the site
    pthread_mutex_unlock(&Output_mutex);
  }
}

// ---------------------------------------------------------------------------
// Decoding

// One per channel: take blocks off the queue and run the carrier's decoder over them. A change of
// sample rate makes the decoder again
static void *decode_task(void *arg){
  struct session * const sp = (struct session *)arg;
  assert(sp != NULL);
  {
    char name[100];
    snprintf(name,sizeof(name),"dmr %u",sp->ssrc);
    pthread_setname(name);
  }
  struct decoder dec = {
    .sp = sp,
  };
  struct dmr_chan_handlers const h = {
    .frame = voice_frame,
    .event = voice_event,
    .log = voice_log,
    .notice = voice_notice,
    .data = voice_notice, // packet data lines: always written
    .packet = Packet_group != NULL ? data_packet : NULL,
    .single_block = Packet_group != NULL ? data_single_block : NULL,
    .arg = &dec,
  };
  snprintf(dec.channel_id,sizeof dec.channel_id,"%u",sp->ssrc);
  dec.system_name = "DMR";
  struct dmr_chan_config config;
  dmr_chan_config_init(&config);
  config.color_code = Color_code;
  config.base_station = Stations_bs || Mobile;
  config.mobile_station = Stations_ms || Mobile;
  config.direct = Stations_direct || Mobile;
  config.auto_stations = Stations_auto;
  config.learn_crc_masks = Learn_crc_masks;
  config.channel_id = dec.channel_id;
  struct block *bp;
  while((bp = iq_next_block(sp)) != NULL){ // NULL: told to terminate, and nothing left
    dec.block_time = bp->time; // the control plane's clocks read it from here on
    if(dec.chan != NULL && (uint64_t)llrint(bp->frequency) != config.frequency_hz){
      // Retuned: what was decided for the old frequency (its site, its LCN, its colour code, a site
      // of its own) is not the new one's. The decoder goes first (it detaches from its site), then the
      // rest, and the new frequency is looked up afresh below, configured or standalone
      dmr_chan_destroy(dec.chan); // ends what is in progress: voice_event() runs in here
      dec.chan = NULL;
      dmr_site_destroy(dec.site);
      dmr_control_log_destroy(dec.log);
      dec.site = NULL;
      dec.log = NULL;
      if(dec.configured_channel != NULL){
        uint32_t mine = sp->ssrc;
        atomic_compare_exchange_strong(&dec.configured_channel->ssrc,&mine,0);
      }
      dec.configured = NULL;
      dec.configured_channel = NULL;
      snprintf(dec.channel_id,sizeof dec.channel_id,"%u",sp->ssrc);
      dec.system_name = "DMR";
      config.site = NULL;
      config.log = NULL;
      config.lcn = 0;
      config.color_code = Color_code;
      config.learn_crc_masks = Learn_crc_masks;
      config.compressed_talkgroups = false;
      config.xpt_addresses = System_type == DMR_SYSTEM_HYTERA_XPT;
    }
    if(dec.configured == NULL && dec.site == NULL){
      struct configured_channel *ch = NULL;
      dec.configured = find_site((uint64_t)llrint(bp->frequency),&ch);
      dec.configured_channel = ch;
      if(dec.configured != NULL){
        // One of the sites file's repeaters: the site and its log are shared with the site's other channels
        atomic_store(&ch->ssrc,sp->ssrc);
        strlcpy(dec.channel_id,ch->channel_id,sizeof dec.channel_id);
        dec.system_name = dec.configured->system_name;
        config.site = dec.configured->site;
        config.log = dec.configured->log;
        config.lcn = ch->lcn;
        config.color_code = dec.configured->color_code;
        config.learn_crc_masks = dec.configured->learn_crc_masks;
        config.compressed_talkgroups = dec.configured->compressed_talkgroups;
        config.xpt_addresses = dec.configured->xpt_addresses;
      }
    }
    if(dec.configured != NULL){
      int64_t latest = atomic_load(&dec.configured->latest);
      while(bp->time > latest && !atomic_compare_exchange_weak(&dec.configured->latest,&latest,bp->time))
        ;
    }
    if(dec.configured == NULL && dec.site == NULL){
      // The site and its log: named after the carrier, its clocks the signal's
      struct dmr_control_log_options lo;
      dmr_control_log_options_init(&lo);
      strlcpy(lo.system_name,"DMR",sizeof lo.system_name);
      snprintf(lo.site_name,sizeof lo.site_name,"%.4lf",bp->frequency * 1e-6);
      lo.clock_us = control_wall_clock;
      lo.clock_arg = &dec;
      dec.log = dmr_control_log_create(&lo,control_line,&dec);
      struct dmr_site_config sc;
      dmr_site_config_init(&sc);
      strlcpy(sc.system_name,lo.system_name,sizeof sc.system_name);
      strlcpy(sc.site_name,lo.site_name,sizeof sc.site_name);
      sc.type = System_type;
      // not a repeater of the sites file: a site of its own
      sc.system_color_code = Color_code; // -1 and -2 are the site's TRACK and ANY too
      struct dmr_site_options so;
      dmr_site_options_init(&so);
      so.clock_us = control_site_clock;
      so.clock_arg = &dec;
      so.warnings_to_stderr = false; // they are lines of the log already
      struct dmr_site_handlers sh = {
        .clear = control_clear,
        .follow = channel_follow,
        .arg = &dec,
      };
      dec.site = dmr_site_create(&sc,dec.log,&so,&sh);
      config.site = dec.site;
      config.log = dec.log;
    }
    if(bp->samprate != dec.samprate || (uint64_t)llrint(bp->frequency) != config.frequency_hz){
      config.frequency_hz = (uint64_t)llrint(bp->frequency);
      dmr_chan_destroy(dec.chan); // ends what is in progress: voice_event() runs in here
      dec.samprate = bp->samprate;
      dec.samples = 0;
      dec.next_report = (uint64_t)(Update * dec.samprate);
      dec.chan = dmr_chan_create(&config,dec.samprate,&h);
      if(dec.chan == NULL)
        fprintf(stderr,"ssrc %u: can't create DMR receiver at %'.0lf Hz (needs %d Hz)\n",sp->ssrc,dec.samprate,4 * DMR_SYMBOL_RATE);
    }
    dec.frequency = bp->frequency;
    dec.bb_power = bp->bb_power;
    dec.n0 = bp->n0;
    dec.low = bp->low;
    dec.high = bp->high;
    dmr_voter_set_signal(Voter,sp->receiver,dec.frequency,dec.bb_power,dec.n0,dec.low,dec.high);
    if(dec.chan != NULL)
      dmr_chan_samples(dec.chan,bp->samples,bp->count,bp->time); // voice_frame(), voice_event() run in here
    if(Follow && dec.chan != NULL)
      keep_followed(&dec,bp->time);
    // Frames now due on the streams this channel is a source of are played. Before its status gives
    // the block a time, the channel has none to give (0, ignored): never dmrd's own clock
    int64_t const end = bp->time != 0 ? bp->time + llrint(1e9 * bp->count / dec.samprate) : 0;
    dmr_voter_poll(Voter,sp->receiver,end);
    dec.samples += bp->count;
    FREE(bp);
    if(Verbose && Update > 0 && dec.samples >= dec.next_report){
      status_line(&dec);
      dec.next_report += (uint64_t)(Update * dec.samprate);
    }
  }
  dmr_chan_destroy(dec.chan); // ends what is in progress: voice_event() runs in here
  dmr_site_destroy(dec.site);  // only a site of its own: a configured one outlives the channel
  dmr_control_log_destroy(dec.log); // its pending counts are written here
  return NULL;
}

// The stream a frame goes to: a group call's talkgroup, else the channel's for the slot (where two
// receivers of one frequency, under one SSRC, vote their copies of a private call)
static uint32_t frame_ssrc(struct decoder const *dp,struct dmr_chan_frame const *f){
  if(f->group && f->destination != 0)
    return f->destination;
  return dp->sp->ssrc * 10 + f->slot;
}
// The stream a receiver slot's frames move to when they turn out to be another conversation than their
// stream's: this receiver's own, so that two receivers of one frequency (one SSRC, the same
// ssrc * 10 + slot) hearing different calls each have one. 4,000,000,000 + receiver * 10 + slot: no
// talkgroup (24 bits), and no channel's stream below 400 GHz
#define OWN_STREAM_BASE 4000000000u
static uint32_t own_ssrc(struct decoder const *dp,int slot){
  return OWN_STREAM_BASE + (dp->sp->receiver % 29000000u) * 10 + (uint32_t)slot;
}

// The stream's description, for monitor's display: who, then the repeater it is being heard from,
// e.g. DMR TG 97150 src 3107001 "W6XYZ Bob" 442.5375 MHz TS2 CC1
static void describe(char *buf,size_t size,struct decoder const *dp,struct dmr_chan_frame const *f){
  int n;
  if(f->destination == 0)
    n = snprintf(buf,size,"%s",dp->system_name);
  else
    n = snprintf(buf,size,"%s %s %u",dp->system_name,f->group ? "TG" : "unit",f->destination);
  if(n > 0 && (size_t)n < size && f->source != 0)
    n += snprintf(buf + n,size - n," src %u",f->source);
  if(n > 0 && (size_t)n < size && f->alias[0] != '\0')
    n += snprintf(buf + n,size - n," \"%s\"",f->alias);
  if(n > 0 && (size_t)n < size && f->emergency)
    n += snprintf(buf + n,size - n," emergency");
  if(n > 0 && (size_t)n < size)
    snprintf(buf + n,size - n," %.4f MHz TS%d CC%d",dp->frequency * 1e-6,f->slot,f->color_code);
}

// A frame the call tracker released. Only clear frames are heard: they go to the voter
static void voice_frame(void *arg,struct dmr_chan_frame const *f){
  struct decoder * const dp = arg;
  if(f->slot < 1 || f->slot > 2 || f->label != DMR_CHAN_CLEAR || Voter == NULL)
    return;
  struct slot * const s = &dp->slot[f->slot - 1];
  uint32_t const ssrc = frame_ssrc(dp,f);
  if(ssrc != s->ssrc){
    if(s->ssrc != 0)
      dmr_voter_source_end(Voter,s->ssrc,dp->sp->receiver,f->slot); // the identity changed: a new stream
    s->ssrc = ssrc;
  }
  char desc[256];
  describe(desc,sizeof desc,dp,f);
  dmr_voter_frame(Voter,ssrc,own_ssrc(dp,f->slot),desc,dp->sp->receiver,dp->sp->ssrc,f->slot,f->bits,f->when);
}

// A transmission started or ended on a slot
static void voice_event(void *arg,struct dmr_chan_event const *e){
  struct decoder * const dp = arg;
  char who[160] = "";
  if(e->destination != 0){
    int n = snprintf(who,sizeof who,"%s %u",e->group ? "TG" : "unit",e->destination);
    if(n > 0 && (size_t)n < sizeof who && e->source != 0)
      snprintf(who + n,sizeof who - n," src %u",e->source);
  } else
    strlcpy(who,"(no LC yet)",sizeof who);
  if(e->start)
    decoder_event(dp,e->when,"slot %d transmission start %s cc %d (%s)",e->slot,who,e->color_code,e->how != NULL ? e->how : "");
  else {
    decoder_event(dp,e->when,"slot %d transmission end %s: %s, %d frames %s",e->slot,who,e->how != NULL ? e->how : "",
                  e->frames,e->label != NULL ? e->label : "");
    if(e->slot >= 1 && e->slot <= 2){
      struct slot * const s = &dp->slot[e->slot - 1];
      if(s->ssrc != 0)
        dmr_voter_source_end(Voter,s->ssrc,dp->sp->receiver,e->slot);
      s->ssrc = 0;
    }
  }
}

// A control log line as dmrd writes it after its own time and channel: slot, colour code, kind, text,
// and a count line's "(xN since ..., last ...)". False for a line not written at this verbosity: link
// control (LC, SLC) says again what the transmission lines say, so it is written only at -v
static bool control_text(char *buf,size_t size,struct dmr_control_line const *line){
  if(!Verbose && (strcmp(line->kind,"LC") == 0 || strcmp(line->kind,"SLC") == 0))
    return false;
  char cc[8] = "-";
  if(line->color_code != DMR_NO_COLOR_CODE)
    snprintf(cc,sizeof cc,"%u",line->color_code);
  // "SLC NULL", not "SLC SLC NULL"
  size_t const k = strlen(line->kind);
  bool const named = strncmp(line->text,line->kind,k) == 0 && line->text[k] == ' ';
  // The count is in the formatted line only, after the text
  char const *count = "";
  if(line->repeats != 0 && line->formatted != NULL){
    char const * const t = strstr(line->formatted,line->text);
    if(t != NULL)
      count = t + strlen(line->text);
  }
  char slot[16] = "";
  if(line->slot != 0)
    snprintf(slot,sizeof slot,"slot %u ",line->slot);
  snprintf(buf,size,"%scc %s %s%s%s%s",slot,cc,named ? "" : line->kind,named ? "" : " ",line->text,count);
  return true;
}

// A line of the carrier's control log (CSBKs, link control, the site's identity, rest channel, grants
// and warnings), on the channel's thread. Repeats are collapsed into counts by the log. Its own
// timestamp is local time; ours is the signal's, as for every other line
static void control_line(void *arg,struct dmr_control_line const *line){
  struct decoder const * const dp = arg;
  char text[DMR_SITE_LINE_MAX + 64];
  if(control_text(text,sizeof text,line))
    decoder_event(dp,dp->block_time,"%s",text);
}

// A P_CLEAR: the site has released the slot, so its call has ended
static void control_clear(void *arg,struct dmr_site_context const *channel,uint8_t slot,char const *reason){
  (void)arg; (void)reason;
  dmr_chan_end_call(channel->user,slot);
}

// The control plane's clocks: the signal's time where radiod gives it, so that its grace periods and
// counts run with the signal and not with how fast it is decoded
static int64_t control_wall_clock(void *arg){
  struct decoder const * const dp = arg;
  int64_t const gps = dp->block_time != 0 ? dp->block_time : gps_time_ns();
  return gps / 1000 + ((int64_t)UNIX_EPOCH - GPS_UTC_OFFSET) * 1000000;
}
static uint64_t control_site_clock(void *arg){
  struct decoder * const dp = arg;
  int64_t const gps = dp->block_time != 0 ? dp->block_time : gps_time_ns();
  if((uint64_t)(gps / 1000) > dp->site_clock)
    dp->site_clock = (uint64_t)(gps / 1000);
  return dp->site_clock;
}

// ---------------------------------------------------------------------------
// The sites file (-f): one section per site, e.g.
//   [SCMTD 1]
//   system = SCMTD          (default: the section's name)
//   site = 1                (default: the section's name)
//   type = capacity_plus    (default: -y's, else conventional)
//   color-code = 0          (0-15, track, any; default: -c's)
//   freq = "453m4250 460m1375"   the site's repeater outputs
//   lcn = "1 2"             each one's logical channel number, in the same order (trunked systems)
// A channel whose frequency the file lists joins that site; any other is a site of its own

static char const *Site_keys[] = { "system", "site", "type", "color-code", "freq", "lcn", "learn-crc-masks", "compressed-talkgroups", NULL };

static int parse_color_code(char const *s,int def){
  if(s == NULL)
    return def;
  if(strcmp(s,"any") == 0)
    return -2;
  if(strcmp(s,"track") == 0)
    return -1;
  char *ptr = NULL;
  long const x = strtol(s,&ptr,0);
  return (ptr == s || *ptr != '\0' || x < 0 || x > 15) ? -3 : (int)x;
}

static void load_sites(char const *file,dictionary const *table){
  int const nsect = iniparser_getnsec(table);
  Sites = calloc(nsect > 0 ? (size_t)nsect : 1,sizeof *Sites);
  assert(Sites != NULL);
  for(int sect=0; sect < nsect; sect++){
    char const * const name = iniparser_getsecname(table,sect);
    if(chanfile_global(name))
      continue; // the radiod, and what the channels asked of it have in common: chanfile.c
    config_validate_section(stderr,table,name,Site_keys,Chanfile_keys);
    struct configured_site * const cs = &Sites[Nsites];
    strlcpy(cs->system_name,config_getstring(table,name,"system",name),sizeof cs->system_name);
    strlcpy(cs->site_name,config_getstring(table,name,"site",name),sizeof cs->site_name);
    cs->color_code = parse_color_code(config_getstring(table,name,"color-code",NULL),Color_code);
    cs->learn_crc_masks = config_getboolean(table,name,"learn-crc-masks",Learn_crc_masks);
    cs->compressed_talkgroups = config_getboolean(table,name,"compressed-talkgroups",false);
    enum dmr_system_type type = System_type;
    char const * const t = config_getstring(table,name,"type",NULL);
    if(cs->color_code < -2 || (t != NULL && !dmr_system_type_from_name(t,&type))){
      fprintf(stderr,"%s [%s]: bad %s\n",file,name,cs->color_code < -2 ? "color-code (0-15, track or any)" : "type");
      exit(EX_USAGE);
    }
    cs->xpt_addresses = type == DMR_SYSTEM_HYTERA_XPT;
    // The frequencies, and their LCNs
    char const * const freqs = config_getstring(table,name,"freq",NULL);
    char const * const lcns = config_getstring(table,name,"lcn","");
    if(freqs == NULL){
      fprintf(stderr,"%s [%s]: no freq: skipped\n",file,name);
      continue;
    }
    char fbuf[4096],lbuf[4096];
    strlcpy(fbuf,freqs,sizeof fbuf);
    strlcpy(lbuf,lcns,sizeof lbuf);
    char *fsave = NULL,*lsave = NULL;
    for(char *f = strtok_r(fbuf," \t,\"",&fsave); f != NULL; f = strtok_r(NULL," \t,\"",&fsave)){
      char const * const l = strtok_r(cs->nchannels == 0 ? lbuf : NULL," \t,\"",&lsave);
      double const hz = parse_frequency(f,false);
      if(hz <= 0){
        fprintf(stderr,"%s [%s]: bad frequency %s\n",file,name,f);
        exit(EX_USAGE);
      }
      cs->channels = realloc(cs->channels,(size_t)(cs->nchannels + 1) * sizeof *cs->channels);
      assert(cs->channels != NULL);
      struct configured_channel * const ch = &cs->channels[cs->nchannels++];
      memset(ch,0,sizeof *ch);
      ch->frequency_hz = (uint64_t)llrint(hz);
      ch->lcn = l != NULL ? (uint16_t)strtoul(l,NULL,0) : 0;
      snprintf(ch->channel_id,sizeof ch->channel_id,"%.4lf",hz * 1e-6);
    }
    // The site, its plan and its log
    struct dmr_site_channel_config *plan = calloc((size_t)cs->nchannels,sizeof *plan);
    assert(plan != NULL);
    for(int i=0; i < cs->nchannels; i++){
      dmr_site_channel_config_init(&plan[i]);
      plan[i].lcn = cs->channels[i].lcn;
      plan[i].frequency_hz = cs->channels[i].frequency_hz;
      strlcpy(plan[i].channel_id,cs->channels[i].channel_id,sizeof plan[i].channel_id);
    }
    struct dmr_control_log_options lo;
    dmr_control_log_options_init(&lo);
    strlcpy(lo.system_name,cs->system_name,sizeof lo.system_name);
    strlcpy(lo.site_name,cs->site_name,sizeof lo.site_name);
    lo.clock_us = site_wall_clock;
    lo.clock_arg = cs;
    cs->log = dmr_control_log_create(&lo,site_line,cs);
    struct dmr_site_config sc;
    dmr_site_config_init(&sc);
    strlcpy(sc.system_name,cs->system_name,sizeof sc.system_name);
    strlcpy(sc.site_name,cs->site_name,sizeof sc.site_name);
    sc.type = type;
    sc.system_color_code = cs->color_code;
    sc.compressed_talkgroups = cs->compressed_talkgroups;
    sc.nchannels = cs->nchannels;
    sc.channels = plan;
    struct dmr_site_options so;
    dmr_site_options_init(&so);
    so.clock_us = site_site_clock;
    so.clock_arg = cs;
    so.warnings_to_stderr = false;
    struct dmr_site_handlers const sh = {
      .clear = control_clear,
      .follow = site_follow,
      .arg = cs,
    };
    cs->site = dmr_site_create(&sc,cs->log,&so,&sh);
    free(plan);
    if(cs->site == NULL || cs->log == NULL){
      fprintf(stderr,"%s [%s]: can't create the site\n",file,name);
      exit(EX_SOFTWARE);
    }
    if(Verbose)
      fprintf(stderr,"site %s/%s: %s, %d channels\n",cs->system_name,cs->site_name,dmr_system_type_name(type),cs->nchannels);
    Nsites++;
  }
}

static void free_sites(void){
  for(int i=0; i < Nsites; i++){
    dmr_site_destroy(Sites[i].site);
    dmr_control_log_destroy(Sites[i].log);
    free(Sites[i].channels);
  }
  free(Sites);
  Sites = NULL;
  Nsites = 0;
}

// The configured site and channel of a carrier, by its frequency (within 1 kHz); NULL if none
static struct configured_site *find_site(uint64_t frequency_hz,struct configured_channel **channel){
  for(int i=0; i < Nsites; i++){
    for(int j=0; j < Sites[i].nchannels; j++){
      uint64_t const f = Sites[i].channels[j].frequency_hz;
      if((f > frequency_hz ? f - frequency_hz : frequency_hz - f) <= 1000){
        *channel = &Sites[i].channels[j];
        return &Sites[i];
      }
    }
  }
  return NULL;
}

// A line of a configured site's control log, on the thread of the channel that wrote it. Lines about
// a channel carry its SSRC and frequency, as every other line; lines about the site its name
static void site_line(void *arg,struct dmr_control_line const *line){
  struct configured_site const * const cs = arg;
  int64_t const when = atomic_load(&cs->latest);
  char text[DMR_SITE_LINE_MAX + 64];
  if(!control_text(text,sizeof text,line))
    return;
  for(int j=0; j < cs->nchannels; j++){
    struct configured_channel const * const ch = &cs->channels[j];
    if(strcmp(ch->channel_id,line->channel_id) == 0){
      char ts[100];
      format_gpstime(ts,sizeof ts,when != 0 ? when : gps_time_ns());
      pthread_mutex_lock(&Output_mutex);
      fprintf(stdout,"%s ssrc %u %.6lf MHz %s\n",ts,atomic_load(&ch->ssrc),ch->frequency_hz * 1e-6,text);
      pthread_mutex_unlock(&Output_mutex);
      return;
    }
  }
  char ts[100];
  format_gpstime(ts,sizeof ts,when != 0 ? when : gps_time_ns());
  pthread_mutex_lock(&Output_mutex);
  fprintf(stdout,"%s site %s/%s %s\n",ts,cs->system_name,cs->site_name,text);
  pthread_mutex_unlock(&Output_mutex);
}

// A configured site's clocks: the latest signal time its channels have decoded (they share radiod's
// time base), so they run with the signal as a single channel's do
static int64_t site_wall_clock(void *arg){
  struct configured_site const * const cs = arg;
  int64_t const latest = atomic_load(&cs->latest);
  int64_t const gps = latest != 0 ? latest : gps_time_ns();
  return gps / 1000 + ((int64_t)UNIX_EPOCH - GPS_UTC_OFFSET) * 1000000;
}
static uint64_t site_site_clock(void *arg){
  struct configured_site * const cs = arg;
  int64_t const latest = atomic_load(&cs->latest);
  uint64_t const now = (uint64_t)((latest != 0 ? latest : gps_time_ns()) / 1000);
  uint64_t prev = atomic_load(&cs->site_clock);
  while(now > prev && !atomic_compare_exchange_weak(&cs->site_clock,&prev,now))
    ;
  return now > prev ? now : prev;
}

// ---------------------------------------------------------------------------
// Call following. A site announces each voice call on one of its repeaters (dmr_site_handlers.follow:
// a Capacity Plus Site Status, a grant, their repeats). When no decoder is on that repeater, dmrd asks
// a radiod for a channel there, in the form of the I/Q channels it already decodes from that radiod
// (chanctl.c), for Hold seconds; each repeat of the announcement asks again, and the followed channel's
// decoder keeps it while it carries voice. Its I/Q then arrives like any other channel's, joins the
// site by its frequency, and is decoded and voted as the rest. Repeaters radiod already carries (its
// configured channels, and channels someone else asked for) are left as they are

// The radiod a status packet came from: its command handle, and the format to ask for channels in
static void observe_radio(struct session *sp){
  struct sockaddr_storage const *control = &sp->frontend.metadata_dest_socket;
  if(control->ss_family != AF_INET && control->ss_family != AF_INET6)
    return; // radiod's command address isn't known (yet)
  pthread_mutex_lock(&Ctl_mutex);
  struct radio *r = NULL;
  for(int i=0; i < Nradios && r == NULL; i++){
    if(address_match(&Radios[i].control,control) == 1 && getportnumber(&Radios[i].control) == getportnumber(control))
      r = &Radios[i];
  }
  if(r == NULL && Nradios < MAX_RADIOS){
    struct chanctl * const ctl = chanctl_create(control,Default_mcast_iface,Ctl_ttl);
    if(ctl == NULL)
      fprintf(stderr,"%s: can't open radiod command channel %s: %s\n",App_path,formatsock(control,false),strerror(errno));
    else {
      r = &Radios[Nradios++];
      memset(r,0,sizeof *r);
      r->control = *control;
      r->ctl = ctl;
      if(Verbose)
        fprintf(stderr,"%s: radiod commands to %s\n",App_path,formatsock(control,false));
    }
  }
  if(r != NULL){
    chanctl_observe(r->ctl,&sp->frontend,&sp->chan);
    if(!r->have_format && !chanctl_ours(r->ctl,sp->ssrc) && sp->chan.output.channels == 2
       && iq_sample_size(sp->chan.output.encoding) != 0)
      r->have_format = chanctl_format(&r->format,&sp->frontend,&sp->chan) == 0;
  }
  pthread_mutex_unlock(&Ctl_mutex);
}

// Talkgroup ranges (-g, -x): DMR talkgroups are 24 bits, so ranges rather than lists
static bool in_ranges(struct tg_range const *r,int n,struct dmr_follow const *f){
  for(int i=0; i < n; i++){
    if(f->talkgroup_bits >= 24){
      if(f->talkgroup >= r[i].lo && f->talkgroup <= r[i].hi)
        return true;
    } else {
      // Only the low bits are known (Capacity Plus Site Status): any talkgroup of the range with them
      uint32_t const mask = (1u << f->talkgroup_bits) - 1;
      if(r[i].hi - r[i].lo >= mask)
        return true;
      for(uint32_t g = r[i].lo; g <= r[i].hi; g++)
        if((g & mask) == (f->talkgroup & mask))
          return true;
    }
  }
  return false;
}
// -g and -x apply to group calls whose talkgroup the announcement gives; any other call is followed
static bool talkgroup_wanted(struct dmr_follow const *f){
  if(!f->group || f->talkgroup_bits == 0)
    return true;
  if(in_ranges(Deny,Ndeny,f))
    return false;
  return Nallow == 0 || in_ranges(Allow,Nallow,f);
}
static bool live_ssrc(uint32_t ssrc){ // under Ctl_mutex
  for(int i=0; i < Nlive; i++)
    if(Live[i] == ssrc)
      return true;
  return false;
}
static int find_asked(uint32_t ssrc){ // under Ctl_mutex; -1: not asked for
  for(int j=0; j < Nasked; j++)
    if(Asked[j].ssrc == ssrc)
      return j;
  return -1;
}
// An announcement for timeslot 1 or 2 says what that timeslot is wanted for; one that names neither (or
// the hunt), both. Any announcement ends a probe on both: the carrier's purpose is known, and a timeslot
// left a probe would keep the carrier on any burst (keeps_carrier()), a refused call's included. Under
// Ctl_mutex
static void set_purpose(int asked,int timeslot,enum asked_for p){
  for(int t=1; t <= 2; t++){
    if(timeslot != 1 && timeslot != 2 ? true : timeslot == t)
      Asked[asked].purpose[t - 1] = p;
    else if(p != ASKED_PROBE && Asked[asked].purpose[t - 1] == ASKED_PROBE)
      Asked[asked].purpose[t - 1] = ASKED_NONE;
  }
}
static bool purpose_either(int asked,enum asked_for p){
  return Asked[asked].purpose[0] == p || Asked[asked].purpose[1] == p;
}
// Calls followed now (under Ctl_mutex): channels dmrd asked for for a wanted call on either timeslot,
// still asked for or up, but Asked[except]. One held for good (-H forever) is up with or without a call:
// it counts for Hold's 5 s after the last sign of one, as it would if it were let go then
static int calls_followed(int except){
  int n = 0;
  int64_t const now = Hold_forever ? gps_time_ns() : 0;
  for(int j=0; j < Nasked; j++){
    if(j == except || !purpose_either(j,ASKED_CALL))
      continue;
    if(Hold_forever && now - Asked[j].last_call > (int64_t)(Hold * BILLION))
      continue;
    enum chanctl_state const st = chanctl_state(Radios[Asked[j].radio].ctl,Asked[j].ssrc,NULL,NULL);
    n += st == CHANCTL_PENDING || st == CHANCTL_UP;
  }
  return n;
}
// One line per refused call every 30 s (its announcements repeat several times a second)
static bool refusal_due(uint64_t hz,uint32_t talkgroup){
  static struct { uint64_t hz; uint32_t talkgroup; int64_t logged; } Refused[64];
  static int Next;
  int64_t const now = gps_time_ns();
  for(int i=0; i < 64; i++){
    if(Refused[i].hz == hz && Refused[i].talkgroup == talkgroup){
      if(now - Refused[i].logged < 30 * (int64_t)BILLION)
        return false;
      Refused[i].logged = now;
      return true;
    }
  }
  Refused[Next].hz = hz;
  Refused[Next].talkgroup = talkgroup;
  Refused[Next].logged = now;
  Next = (Next + 1) % 64;
  return true;
}

// Ask for the repeater an announcement names, unless a decoder is already on it that dmrd did not ask
// for, or the call is one not to follow (-g, -x, -m; never the rest channel). Every announcement of a
// channel dmrd asked for says what its timeslot is wanted for now: a call on the rest channel dmrd follows
// (as a Capacity Plus call takes the rest channel) is checked and counted like any other, and a refused
// one's voice no longer keeps the carrier (the other timeslot's wanted call still does). 'who' and 'when'
// are for the lines written
static void follow(char const *who,int64_t when,struct dmr_follow const *f){
  if(f->frequency_hz == 0)
    return; // nowhere to tune: the site has logged it
  char text[320] = "";
  char where[64];
  {
    char lcn[16] = "",ts[8] = "";
    if(f->lcn != 0)
      snprintf(lcn,sizeof lcn," LCN %u",f->lcn);
    if(f->timeslot == 1 || f->timeslot == 2)
      snprintf(ts,sizeof ts," TS%u",f->timeslot);
    snprintf(where,sizeof where,"%.6lf MHz%s%s",f->frequency_hz * 1e-6,lcn,ts);
  }
  pthread_mutex_lock(&Ctl_mutex);
  bool covered = false,tried = false;
  for(int i=0; i < Nradios; i++){
    struct radio * const r = &Radios[i];
    if(!r->have_format)
      continue;
    tried = true;
    uint32_t const ssrc = chanctl_ssrc(r->ctl,(double)f->frequency_hz,&r->format);
    if(ssrc == 0){
      covered = true; // radiod's channels aren't known yet: the announcement will be repeated
      break;
    }
    int asked = find_asked(ssrc);
    if(asked < 0 && (f->attached || (live_ssrc(ssrc) && chanctl_state(r->ctl,ssrc,NULL,NULL) == CHANCTL_NONE))){
      covered = true;
      break; // a channel radiod carries anyway (the site may not know the decoder yet): nothing to do
    }
    if(!f->rest){
      // A call: is it one to follow? (A call dmrd follows already counts itself once)
      char why[96] = "";
      if(!talkgroup_wanted(f))
        snprintf(why,sizeof why,"talkgroup %u%s not wanted (-g, -x)",f->talkgroup,f->talkgroup_bits < 24 ? " (low 8 bits)" : "");
      else if(Max_calls > 0 && calls_followed(asked) >= Max_calls)
        snprintf(why,sizeof why,"already following %d calls (-m)",Max_calls);
      if(why[0] != '\0'){
        if(asked >= 0)
          set_purpose(asked,f->timeslot,ASKED_UNWANTED); // its voice no longer keeps the carrier
        if(refusal_due(f->frequency_hz,f->talkgroup))
          snprintf(text,sizeof text,"not followed %s: %s; %s",where,why,f->what);
        covered = true;
        break;
      }
    }
    errno = 0;
    int const rc = chanctl_request(r->ctl,ssrc,(double)f->frequency_hz,&r->format,Hold_forever ? Held_lifetime : Hold);
    if(rc < 0 && errno == ERANGE)
      continue; // outside this radiod's front end: the next
    covered = true;
    if(rc < 0){
      // (Neither radiod restarted since nor an SSRC that someone else has taken stops the next announcement)
      if(errno != EAGAIN && errno != EEXIST && refusal_due(f->frequency_hz,0))
        snprintf(text,sizeof text,"can't follow %s: %s",where,strerror(errno));
      break;
    }
    // Recorded only if dmrd made it: a channel radiod already had (seen in its status) is not ours to
    // count or keep
    if(asked < 0 && Nasked < MAX_ASKED && chanctl_ours(r->ctl,ssrc)){
      asked = Nasked++;
      Asked[asked].ssrc = ssrc;
      Asked[asked].radio = i;
      Asked[asked].logged = 0;
      Asked[asked].purpose[0] = Asked[asked].purpose[1] = ASKED_NONE;
      Asked[asked].held = false;
      Asked[asked].last_call = 0;
    }
    if(asked >= 0){
      set_purpose(asked,f->timeslot,f->rest ? ASKED_REST : ASKED_CALL);
      Asked[asked].held = Hold_forever;
      if(!f->rest)
        Asked[asked].last_call = gps_time_ns();
    }
    // A line when the channel is asked for while no decoder is on it (at most every 2 s: the
    // announcements repeat until its I/Q arrives)
    int64_t const now_ns = gps_time_ns();
    if(!f->attached && asked >= 0 && now_ns - Asked[asked].logged >= 2 * (int64_t)BILLION){
      Asked[asked].logged = now_ns;
      snprintf(text,sizeof text,"follow %s%s ssrc %u: %s",f->rest ? "rest channel " : "",where,ssrc,f->what);
    }
    break;
  }
  if(tried && !covered && refusal_due(f->frequency_hz,1))
    snprintf(text,sizeof text,"can't follow %s: no radiod covers it; %s",where,f->what);
  pthread_mutex_unlock(&Ctl_mutex);
  if(text[0] != '\0'){
    char ts[100];
    format_gpstime(ts,sizeof ts,when != 0 ? when : gps_time_ns());
    pthread_mutex_lock(&Output_mutex);
    fprintf(stdout,"%s %s %s\n",ts,who,text);
    pthread_mutex_unlock(&Output_mutex);
  }
}

static void site_follow(void *arg,struct dmr_site *site,struct dmr_follow const *f){
  (void)site;
  struct configured_site const * const cs = arg;
  if(!Follow)
    return;
  char who[2 * DMR_SITE_NAME_MAX + 8];
  snprintf(who,sizeof who,"site %s/%s",cs->system_name,cs->site_name);
  follow(who,atomic_load(&cs->latest),f);
}
static void channel_follow(void *arg,struct dmr_site *site,struct dmr_follow const *f){
  (void)site;
  struct decoder const * const dp = arg;
  if(!Follow)
    return;
  char who[64];
  snprintf(who,sizeof who,"ssrc %u %.6lf MHz",dp->sp->ssrc,dp->frequency * 1e-6);
  follow(who,dp->block_time,f);
}

// Talkgroup list: decimal numbers or ranges, comma separated ("1,3,9000-9099"), added to list[n]
static int parse_ranges(struct tg_range *list,int n,char const *arg){
  char const *cp = arg;
  while(*cp != '\0'){
    char *end = NULL;
    long const a = strtol(cp,&end,0);
    long b = a;
    if(end == cp || a < 1 || a > 0xFFFFFF)
      goto bad;
    cp = end;
    if(*cp == '-'){
      b = strtol(cp + 1,&end,0);
      if(end == cp + 1 || b < a || b > 0xFFFFFF)
        goto bad;
      cp = end;
    }
    if(n == MAX_TG_RANGES){
      fprintf(stderr,"Too many talkgroup ranges; max %d\n",MAX_TG_RANGES);
      exit(EX_USAGE);
    }
    list[n].lo = (uint32_t)a;
    list[n].hi = (uint32_t)b;
    n++;
    if(*cp == ',')
      cp++;
    else if(*cp != '\0')
      goto bad;
  }
  return n;
 bad:
  fprintf(stderr,"Bad talkgroup list \"%s\": numbers 1-16777215 or ranges, comma separated\n",arg);
  exit(EX_USAGE);
}

static bool was_asked(uint32_t ssrc){
  pthread_mutex_lock(&Ctl_mutex);
  bool asked = false;
  for(int j=0; j < Nasked && !asked; j++)
    asked = Asked[j].ssrc == ssrc;
  pthread_mutex_unlock(&Ctl_mutex);
  return asked;
}

// A followed channel is kept while it carries voice, checked twice a second, on a timeslot whose call
// was not refused (-g, -x, -m): a call refused on one timeslot leaves the other's call kept. Voice whose
// timeslot is not known yet keeps it unless both were refused. Not any burst: a repeater that is also a
// rest channel sends its beacons between calls.
// A probe (hunting) is kept while it carries any bursts: a control channel's beacons are what was sought.
// Each channel of a configured site also says when the site was last heard, for hunting
static bool keeps_carrier(int asked,bool const voice_on[3]){ // under Ctl_mutex; asked -1: not asked for
  if(asked >= 0 && purpose_either(asked,ASKED_PROBE))
    return true;
  for(int t=1; t <= 2; t++)
    if(voice_on[t] && (asked < 0 || Asked[asked].purpose[t - 1] != ASKED_UNWANTED))
      return true;
  return voice_on[0] && (asked < 0 || Asked[asked].purpose[0] != ASKED_UNWANTED || Asked[asked].purpose[1] != ASKED_UNWANTED);
}
// -H forever: every channel asked for for a call or as a rest channel is asked for on and on, a few times
// a second (chanctl sends only when one is due), and so is asked for afresh if radiod restarts. Not a
// probe that found nothing. Input thread, from look_around()
static void hold_channels(void){
  pthread_mutex_lock(&Ctl_mutex);
  for(int j=0; j < Nasked; j++)
    if(Asked[j].held && chanctl_refresh(Radios[Asked[j].radio].ctl,Asked[j].ssrc) < 0 && errno == ENOENT)
      Asked[j].held = false; // someone else has its SSRC now: the next announcement asks under another
  pthread_mutex_unlock(&Ctl_mutex);
}

static void keep_followed(struct decoder *dp,int64_t now){
  if(now == 0 || now < dp->next_refresh)
    return;
  dp->next_refresh = now + BILLION / 2;
  struct dmr_chan_stats st;
  dmr_chan_get_stats(dp->chan,&st);
  bool const bursts = st.bursts != dp->refresh_bursts;
  bool voice_on[3];
  for(int t=0; t < 3; t++){
    voice_on[t] = st.voice_by_slot[t] != dp->refresh_voice[t];
    dp->refresh_voice[t] = st.voice_by_slot[t];
  }
  dp->refresh_bursts = st.bursts;
  if(bursts && dp->configured != NULL)
    atomic_store(&dp->configured->last_heard,gps_time_ns());
  if(!bursts)
    return;
  pthread_mutex_lock(&Ctl_mutex);
  int const asked = find_asked(dp->sp->ssrc);
  if(keeps_carrier(asked,voice_on)){
    if(asked >= 0 && (voice_on[0] || voice_on[1] || voice_on[2]))
      Asked[asked].last_call = gps_time_ns();
    for(int i=0; i < Nradios; i++){
      if(chanctl_ours(Radios[i].ctl,dp->sp->ssrc)){
        chanctl_refresh(Radios[i].ctl,dp->sp->ssrc);
        break;
      }
    }
  }
  pthread_mutex_unlock(&Ctl_mutex);
}

// Hunting (input thread, from scan_sessions()). A configured site of more than one repeater none of whose
// channels has decoded a burst for Hunt_dark seconds (every repeater dmrd decodes there is dark: none is
// the control or rest channel) has its other repeaters probed one at a time, each asked for Probe_time
// seconds; one that carries bursts is kept while it does (keep_followed()), and its messages then name
// the control or rest channel, which is followed as usual. A repeater a configured channel already
// carries is not probed
static double const Hunt_dark = 5.0;
static double const Probe_time = 2.0;
static bool live_session(uint32_t ssrc){
  for(struct session *sp = Sessions; sp != NULL; sp = sp->next)
    if(sp->ssrc == ssrc && sp->running)
      return true;
  return false;
}
static void hunt(int64_t now){
  for(int i=0; i < Nsites; i++){
    struct configured_site * const cs = &Sites[i];
    if(cs->nchannels < 2)
      continue;
    int64_t const heard = atomic_load(&cs->last_heard);
    if(heard != 0 && now - heard < (int64_t)(Hunt_dark * BILLION)){
      cs->hunt_start = 0;
      continue;
    }
    if(cs->hunt_start == 0)
      cs->hunt_start = now; // dark (or not heard since the start): from now
    if(now - cs->hunt_start < (int64_t)(Hunt_dark * BILLION) || now < cs->probe_until)
      continue;
    // The next repeater no live channel carries
    pthread_mutex_lock(&Ctl_mutex);
    for(int tries=0; tries < cs->nchannels; tries++){
      struct configured_channel * const ch = &cs->channels[cs->probe_next];
      cs->probe_next = (cs->probe_next + 1) % cs->nchannels;
      bool done = false;
      for(int r=0; r < Nradios && !done; r++){
        struct radio * const rd = &Radios[r];
        if(!rd->have_format)
          continue;
        uint32_t const ssrc = chanctl_ssrc(rd->ctl,(double)ch->frequency_hz,&rd->format);
        if(ssrc == 0)
          continue; // its channels aren't known yet
        if(live_session(ssrc) || chanctl_carried(rd->ctl,(double)ch->frequency_hz,&rd->format.data) != 0){
          done = true; // carried already (it is dark too): the next
          break;
        }
        errno = 0;
        if(chanctl_request(rd->ctl,ssrc,(double)ch->frequency_hz,&rd->format,Probe_time) < 0){
          if(errno == ERANGE)
            continue; // the next radiod
          break;
        }
        int asked = find_asked(ssrc);
        if(asked < 0 && Nasked < MAX_ASKED && chanctl_ours(rd->ctl,ssrc)){
          asked = Nasked++;
          Asked[asked].ssrc = ssrc;
          Asked[asked].radio = r;
          Asked[asked].logged = 0;
          Asked[asked].held = false;
          Asked[asked].last_call = 0;
        }
        if(asked >= 0)
          set_purpose(asked,0,ASKED_PROBE);
        cs->probe_until = now + (int64_t)(Probe_time * BILLION);
        if(Verbose){
          char ts[100];
          format_gpstime(ts,sizeof ts,gps_time_ns());
          pthread_mutex_lock(&Output_mutex);
          fprintf(stdout,"%s site %s/%s nothing heard for %.0f s: probing %.6lf MHz LCN %u ssrc %u\n",ts,cs->system_name,
                  cs->site_name,(now - cs->hunt_start) * 1e-9,ch->frequency_hz * 1e-6,ch->lcn,ssrc);
          pthread_mutex_unlock(&Output_mutex);
        }
        tries = cs->nchannels; // one probe at a time
        done = true;
      }
    }
    pthread_mutex_unlock(&Ctl_mutex);
  }
}

// A voted stream ended: how many frames each repeater supplied
static void vote_end(void *arg,struct dmr_vote_result const *r){
  (void)arg;
  char text[512];
  int n = snprintf(text,sizeof text,"stream %u ended: %d frames played, %d lost;",r->ssrc,r->frames,r->lost);
  for(int i=0; i < r->sources && n > 0 && (size_t)n < sizeof text; i++)
    n += snprintf(text + n,sizeof text - n," %u slot %d chose %d of %d (%d corrections)%s",r->source[i].channel,
                  r->source[i].slot,r->source[i].chosen,r->source[i].frames,r->source[i].fec,
                  r->source[i].aligned ? "" : " unaligned");
  pthread_mutex_lock(&Output_mutex);
  char timestring[100];
  format_gpstime(timestring,sizeof(timestring),gps_time_ns());
  fprintf(stdout,"%s %s\n",timestring,text);
  pthread_mutex_unlock(&Output_mutex);
}

static void voice_log(void *arg,int64_t when,char const *text){
  struct decoder * const dp = arg;
  if(Verbose)
    decoder_event(dp,when,"%s",text);
}
// The packet stream (--data-out): each packet that ended, and each unified single block, as one
// datagram (dmrpacket.h) on the channel's SSRC; the RTP timestamp is the first burst's time in ms
static void send_packet_datagram(struct decoder const *dp,uint8_t const *buf,size_t len,uint64_t when_us){
  if(len > 0)
    p25_datagram_send(Packet_group,dp->sp->ssrc,(uint32_t)(when_us / 1000),false,buf,len);
}
static void data_packet(void *arg,struct dmr_data_packet const *p){
  struct decoder const * const dp = arg;
  static _Thread_local uint8_t buf[DMR_PACKET_MAX];
  send_packet_datagram(dp,buf,dmr_packet_encode(buf,sizeof buf,p,(uint32_t)llround(dp->frequency)),p->first_timestamp_us);
}
static void data_single_block(void *arg,struct dmr_usbd const *u){
  struct decoder const * const dp = arg;
  uint8_t buf[DMR_PACKET_HEADER + 16];
  send_packet_datagram(dp,buf,dmr_packet_encode_single_block(buf,sizeof buf,u,(uint32_t)llround(dp->frequency)),u->timestamp_us);
}

static void voice_notice(void *arg,int64_t when,char const *text){
  decoder_event(arg,when,"%s",text);
}

static void status_line(struct decoder const *dp){
  struct dmr_chan_stats st;
  memset(&st,0,sizeof st);
  dmr_chan_get_stats(dp->chan,&st);
  decoder_event(dp,0,"bursts %'llu syncs %'llu acquisitions %'llu voice %'llu frames clear %'llu encrypted %'llu unconfirmed %'llu cc %d offset %+.0f Hz",
                (unsigned long long)st.bursts,(unsigned long long)st.syncs,(unsigned long long)st.acquisitions,
                (unsigned long long)st.voice_bursts,(unsigned long long)st.frames_clear,(unsigned long long)st.frames_encrypted,
                (unsigned long long)st.frames_unconfirmed,st.color_code,st.frequency_offset);
  if(dp->site != NULL){ // a site of its own: its summary with the channel's status
    char summary[4096];
    dmr_site_summary(summary,sizeof summary,dp->site);
    decoder_event(dp,0,"%s",summary);
  }
  uint64_t const nonfinite = atomic_load(&dp->sp->nonfinite);
  if(nonfinite != 0)
    decoder_event(dp,0,"input values not finite (NaN or infinite), taken as 0: %'llu",(unsigned long long)nonfinite);
  if(st.learned[0] + st.learned[1] + st.learned[2] != 0)
    decoder_event(dp,0,"accepted with a learned CRC mask: csbk %'llu lc %'llu emblc %'llu",(unsigned long long)st.learned[0],
                  (unsigned long long)st.learned[1],(unsigned long long)st.learned[2]);
  if(st.data_packets != 0)
    decoder_event(dp,0,"data packets %'llu, complete %'llu",(unsigned long long)st.data_packets,
                  (unsigned long long)st.data_packets_complete);
}

// ---------------------------------------------------------------------------
// Logging

static void decoder_event(struct decoder const *dp,int64_t when,char const *fmt,...){
  va_list ap;
  va_start(ap,fmt);
  log_event(dp->sp->ssrc,dp->frequency,when,fmt,ap);
  va_end(ap);
}
