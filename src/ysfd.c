// Yaesu System Fusion (YSF) decoder daemon for ka9q-radio
// Reads complex baseband (I/Q) RTP streams from radiod, runs one YSF receiver per SSRC and logs the
// calls it decodes, one timestamped line per event, on standard output; sends their voice (DN and VW)
// as RTP audio streams
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (YSF)
// main(), its options and decode_task() are adapted from nxdnd.c (Matthew Kaufman, KA6SQG, this
// project, GPL-3.0-or-later)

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
#include <locale.h>
#include <signal.h>
#include <getopt.h>
#include <sysexits.h>
#include <iniparser/iniparser.h>

#include "misc.h"
#include "multicast.h"
#include "status.h"
#include "client_status.h"
#include "timing.h"
#include "config.h"
#include "defaults.h"
#include "chanctl.h"
#include "chanfile.h"
#include "iqinput.h"
#include "version.h"
#include "p25audio.h"
#include "ysfaudio.h"
#include "ysfgps.h"
#include "ysfrx.h"

// Theory of operation
//
// Input, as nxdnd. One input thread (main(), iq_input_loop()) reads every input group and hands each
// channel's samples, in order and with the time of the signal, to a decode thread of the channel's own
// (iqinput.c; decode_task()). That thread alone runs the channel's receiver (ysfrx.c) and owns its
// struct decoder, so the receiver's callbacks keep state without locking. A channel must be at 19,200
// Hz, the receiver's four samples a symbol; any other rate is said once and not decoded.
//
// Calls. YSF is conventional: a transmission is a header frame, communication frames, and a
// terminator. A call starts at the first frame whose FICH passes and says header or communication
// (a header missed costs only the callsigns it carries until the data channel repeats them; a
// terminator alone starts none), and ends at the terminator, when the frame lock is lost, when a
// new header comes, when another station's callsign or radio ID comes (its header and the last
// call's terminator missed), or when the channel is retuned or closed. The callsigns come from the
// header and terminator (CSD1, CSD2) and, in DN, from the data channel of frames 0 to 3 of each
// superframe, the radio's ID from frame 5, and the radio's position (if it sends one) from frames 6
// and 7 (ysfgps.c). A superframe's fields (its DG-ID too) are the call's when it ends, if it has
// the call's source or radio ID (or the call knows neither and it has one), so that one station's
// are never another's; and a terminator's callsigns are not taken by a call that has a radio ID but
// no source, which could be another's. CALL_START is logged
// at a call's first frame with what is known then, CALL_UPDATE when a callsign, the radio's ID,
// its position, the DG-ID or the mode is first learned or changes, and
// CALL_END with how long the call lasted and how much of it was voice. A field of text from the air
// with a character outside letters, digits, space and a few marks is not taken (garbage passes the
// data channel's CRC now and then); a destination of five '*' then anything is ten '*'.
//
// Time. A frame's time is the sender's, from the stream; until that is known, our clock's at the
// receiver's first sample and the sample count since, so that frames and voice keep their spacing
// (taken again after a gap in the stream, whose samples the count lacks). Within a call, times
// are the call's first frame's and the receiver's time since: a change of clock there (the
// sender's found or lost) moves neither the call's length nor its voice.
//
// Voice. DN and VW are decoded (ysfaudio.c); V/D mode 1 and data FR are logged, not heard. YSF has
// no encryption. A frame whose FICH fails within a call, but whose sync word is there, is taken to
// carry what the call's last frame did, so one damaged frame's voice is not lost (the vocoder repeats
// or mutes it if it is bad); one more than Inherit_max frames after the last good FICH, none is
// until a FICH passes. Which frame of its superframe it is comes from the frame numbers.
// VW's frame 0 in a superframe of two has data in its first three blocks, voice only in its last
// two. The stream has the channel's SSRC and the call's source in its description.

#define CALLSIGN 10                   // characters of a callsign field
#define RADIO_ID 5

// Tuning constants
static int const Ctl_ttl = 1;         // Commands to radiod, as tune and control send them
static int64_t const Frame_ns = 100 * 1000000LL;
static int64_t const Voice_ns = 20 * 1000000LL;
static int const Inherit_max = 3;     // frames in a row a call's mode is kept through a failed FICH

// Decode thread view of a channel
struct decoder {
  struct session *sp;
  struct ysf_rx *rx;
  struct ysf_audio *audio;   // NULL without --pcm-out or a vocoder
  double samprate;
  bool usable;               // at the receiver's sample rate
  double frequency;          // of the block being decoded
  int64_t block_time;        // sender's time of the block's first sample, 0 if unknown
  uint64_t block_start;      // sample count at the start of the block being decoded
  uint64_t samples;          // samples fed to the receiver since it was created
  uint64_t next_report;      // sample count for the next -v status line
  int64_t local_origin;      // without the sender's time: our clock's at the receiver's first sample, 0 not yet
  bool have_timestamp;
  uint32_t next_timestamp;   // RTP timestamp the next block should have

  // The call in progress
  bool in_call;
  int64_t call_start;        // sender time of its first frame (signal_time())
  double call_start_rx;      // and the receiver's (seconds into its signal): the call's timeline
  double call_last_rx;       // is call_start plus the receiver's time since, so that a change of
                             // clock (the sender's found or lost) moves neither its length nor its voice
  int fi,dt;                 // its last good FICH's
  int fn,ft;                 // frame in the superframe, and the superframe's last
  uint64_t fich_number;      // and the receiver's number for its frame
  int dgid;
  uint64_t voice_frames;     // 20 ms frames of voice
  char dest[CALLSIGN + 1],src[CALLSIGN + 1],down[CALLSIGN + 1],up[CALLSIGN + 1],radio[RADIO_ID + 1];
  bool have_position;
  struct ysf_position position;

  // DN: what the superframe being received has said so far, which the call takes when it ends if
  // it is the call's station's (take_superframe())
  struct {
    bool open;
    bool taken;
    uint64_t base;           // the receiver's number for its frame 0
    int dgid;
    char dest[CALLSIGN + 1],src[CALLSIGN + 1],down[CALLSIGN + 1],up[CALLSIGN + 1],radio[RADIO_ID + 1];
    uint8_t gps[YSF_GPS_OCTETS];
    bool have_gps6;          // frame 6's half of the position
    bool have_position;
    struct ysf_position position;
  } sf;

  uint64_t frames,bad,calls; // for the status line
};

// Command line params
const char *App_path;
int Verbose;
static char const *Locale;
static int Update = 10;               // Seconds of stream between -v status lines
static char const *Output;            // Speech output group (--pcm-out), NULL for none
static char const *Name = "ysfd";     // Service name it is advertised under
static int Mcast_ttl = DEFAULT_TTL;   // of the voice output
static int IP_tos = DEFAULT_IP_TOS;
static char const *Config_file;       // -f
static struct chanfile *Channels;     // those the file asks radiod for; NULL: none
static struct chanfile_form const Forms[] = { { YSF_RX_SAMPRATE, 6250 }, { 0, 0 } };

// Global variables
static struct p25_audio_group *Audio_group;

static void *decode_task(void *arg);
static void start_receiver(struct decoder *dp,double samprate);
static void on_frame(void *arg,struct ysf_received const *r);
static void on_lock(void *arg,bool locked);
static void end_call(struct decoder *dp,char const *why);
static bool take_superframe(struct decoder *dp);
static int64_t call_time(struct decoder const *dp,double seconds);
static void status_line(struct decoder const *dp);
static void decoder_event(struct decoder const *dp,int64_t when,char const *fmt,...) __attribute__((format(printf,3,4)));
static void load_config(char const *file);

static struct option Options[] = {
  {"iface", required_argument, NULL, 'A'},
  {"config", required_argument, NULL, 'f'},
  {"input", required_argument, NULL, 'I'},
  {"locale", required_argument, NULL, 'l'},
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
  {NULL, 0, NULL, 0},
};
static char const Optstring[] = "A:f:I:l:N:o:p:R:S:t:T:u:vV";

static void usage(void){
  fprintf(stderr,"Usage: %s [-v|--verbose] [-V|--version] [-l|--locale locale] [-A|--iface interface] [-o|--source <source-name-or-address>] [-S|--ssrc ssrc] [-t|--timeout seconds] [-u|--update seconds] [-f|--config file] [-R|--pcm-out audio_mcast_address] [-N|--name service_name] [-T|--ttl ttl] [-p|--tos tos] [-I|--input] iq_mcast_address [iq_mcast_address ...]\n",App_path);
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
    case 'f':
      Config_file = optarg;
      break;
    case 'I':
      iq_add_input(optarg);
      break;
    case 'l':
      Locale = optarg;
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
      if(Update < 0)
        Update = 0; // (none)
      break;
    case 'v':
      Verbose++;
      break;
    case 'V':
      print_version("ysfd");
      exit(EX_OK);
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
  if(Config_file != NULL)
    load_config(Config_file); // exits if there is anything wrong with it
  if(Iq_input.ninputs == 0){
    fprintf(stderr,"Specify at least one I/Q multicast group\n");
    usage();
    exit(EX_USAGE);
  }
  if(p25_vocoder_name(P25_CODEC_AMBE2) == NULL)
    fprintf(stderr,"%s: built without a vocoder: no voice output\n",App_path);
  Iq_input.decode = decode_task;
  iq_open();
  if(Output != NULL && p25_vocoder_name(P25_CODEC_AMBE2) != NULL){
    if((Audio_group = p25_audio_open(Output,Default_mcast_iface,Mcast_ttl,IP_tos,Name)) == NULL)
      exit(EX_TEMPFAIL); // Let systemd restart us
    if(Verbose)
      fprintf(stderr,"%s: voice to %s (%s)\n",App_path,Output,p25_vocoder_name(P25_CODEC_AMBE2));
  }
  iq_catch_signals();
  if(Channels != NULL)
    chanfile_start(Channels,Ctl_ttl);
  iq_input_loop(); // Returns on a signal
  iq_close_sessions("shutdown");
  if(Channels != NULL){
    chanfile_stop(Channels);
    // Release what the file asked for: destroying a radiod's handle does
    struct sockaddr_storage control;
    struct chanctl *ctl;
    struct chanctl_format format;
    for(int i=0; chanfile_radio(Channels,i,&control,&ctl,&format); i++)
      chanctl_destroy(ctl);
  }
  p25_audio_close(Audio_group);
  if(Verbose)
    fprintf(stderr,"%s: caught signal %d: %s\n",App_path,(int)Signal,strsignal(Signal));
  exit((Signal == SIGTERM || Signal == SIGINT) ? EX_OK : EX_SOFTWARE);
}

// The configuration file: only the channels to ask radiod for (chanfile.c); every section but
// [global] is a list of them
static void load_config(char const *file){
  dictionary * const table = iniparser_load(file);
  if(table == NULL){
    fprintf(stderr,"Can't load config file %s\n",file);
    exit(EX_NOINPUT);
  }
  int const nsect = iniparser_getnsec(table);
  for(int i=0; i < nsect; i++){
    char const * const name = iniparser_getsecname(table,i);
    if(chanfile_global(name))
      continue;
    config_validate_section(stderr,table,name,Chanfile_keys,NULL);
    if(config_getstring(table,name,"freq",NULL) == NULL)
      fprintf(stderr,"%s [%s]: no freq: skipped\n",file,name);
  }
  Channels = chanfile_load(file,table,Forms); // NULL if it asks for none
  if(Channels == NULL){
    fprintf(stderr,"%s: no \"radio =\" says which radiod to ask for its channels\n",file);
    exit(EX_CONFIG);
  }
  iniparser_freedict(table);
}

// ---------------- decoding ----------------

// One per channel: take blocks off the queue and run the receiver over them; its callbacks
// (on_frame(), on_lock()) do everything else
static void *decode_task(void *arg){
  struct session * const sp = (struct session *)arg;
  assert(sp != NULL);
  {
    char name[100];
    snprintf(name,sizeof(name),"ysf %u",sp->ssrc);
    pthread_setname(name);
  }
  struct decoder dec = {
    .sp = sp,
  };
  struct decoder * const dp = &dec;
  dp->audio = ysf_audio_create(Audio_group,sp->ssrc);

  struct block *bp;
  while((bp = iq_next_block(sp)) != NULL){ // NULL: told to terminate, and nothing left
    // Retuned: what the receiver holds (a frame half read, its timing, its carrier) is another
    // frequency's, so it starts again
    bool const retuned = dp->rx != NULL && dp->frequency != bp->frequency;
    if(retuned){
      take_superframe(dp); // (what it adds is in the CALL_END)
      end_call(dp,"retuned");
    }
    dp->frequency = bp->frequency;
    dp->block_time = bp->time;
    dp->block_start = dp->samples;
    if(bp->samprate != dp->samprate || retuned)
      start_receiver(dp,bp->samprate);
    else if(dp->have_timestamp && bp->timestamp != dp->next_timestamp && dp->rx != NULL){
      ysf_rx_restart(dp->rx); // samples lost, and too many to fill: on_lock() runs in here if it was locked
      dp->sf.open = false;    // (the frame numbers go on, but not as the frames sent)
      dp->local_origin = 0;   // and the sample count no longer tells the time: our clock's is taken again
    }
    dp->have_timestamp = true;
    dp->next_timestamp = bp->timestamp + bp->count;
    if(bp->time == 0 && dp->local_origin == 0 && dp->samprate > 0)
      dp->local_origin = gps_time_ns() - llrint(1e9 * (double)dp->samples / dp->samprate);

    ysf_audio_set_signal(dp->audio,dp->frequency,bp->bb_power,bp->n0,bp->low,bp->high);
    if(dp->rx != NULL)
      ysf_rx_samples(dp->rx,bp->samples,bp->count); // on_frame(), on_lock() run in here
    dp->samples += bp->count;
    // A transmission's voice ends when none has come for a while, by the call's timeline as its
    // voice was placed (only a call's voice is played)
    if(dp->in_call && dp->rx != NULL)
      ysf_audio_poll(dp->audio,call_time(dp,ysf_rx_signal_time(dp->rx)));
    FREE(bp);

    if(Verbose && Update > 0 && dp->samples >= dp->next_report){
      if(dp->rx != NULL)
	status_line(dp);
      dp->next_report += (uint64_t)(Update * dp->samprate);
    }
  }
  take_superframe(dp);
  end_call(dp,"closed");
  ysf_audio_destroy(dp->audio);
  delete_ysf_rx(dp->rx);
  return NULL;
}

// First block, or the sample rate changed
static void start_receiver(struct decoder *dp,double samprate){
  if(dp->rx != NULL){
    end_call(dp,"lost");
    delete_ysf_rx(dp->rx);
    dp->rx = NULL;
  }
  dp->samprate = samprate;
  dp->samples = dp->block_start = 0;
  dp->sf.open = false;
  dp->local_origin = 0;
  dp->next_report = (uint64_t)(Update * samprate);
  if(samprate != YSF_RX_SAMPRATE){
    decoder_event(dp,dp->block_time,"can't decode at %'.0lf Hz: YSF needs %'d Hz",samprate,YSF_RX_SAMPRATE);
    return;
  }
  struct ysf_rx_config config;
  ysf_rx_config_defaults(&config);
  if((dp->rx = create_ysf_rx(&config)) == NULL){
    fprintf(stderr,"ssrc %u: can't create YSF receiver\n",dp->sp->ssrc);
    return;
  }
  ysf_rx_set_frame_handler(dp->rx,on_frame,dp);
  ysf_rx_set_lock_handler(dp->rx,on_lock,dp);
}

// Sender's time 'seconds' into the receiver's signal. Until the stream's clock is known, our own at the
// receiver's first sample and the sample count since, so that frames keep their spacing
static int64_t signal_time(struct decoder const *dp,double seconds){
  if(dp->samprate <= 0)
    return gps_time_ns();
  if(dp->block_time == 0)
    return (dp->local_origin != 0 ? dp->local_origin : gps_time_ns()) + llrint(1e9 * seconds);
  return dp->block_time + llrint(1e9 * (seconds - (double)dp->block_start / dp->samprate));
}

// ---------------- calls ----------------

// A field of text from the air, as it is logged, its padding (spaces or NULs at its end) dropped;
// false if it has a character no callsign, room or radio ID has (letters, digits, space and
// */-.#), or a NUL before its end: then it is garbage, which now and then passes the data
// channel's CRC, and is not taken
static bool field_text(char *out,uint8_t const *in,int n){
  static char const allowed[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789 */-.#";
  int end = n;
  while(end > 0 && (in[end-1] == ' ' || in[end-1] == 0))
    end--;
  for(int i=0; i < end; i++){
    if(in[i] == 0 || strchr(allowed,in[i]) == NULL)
      return false;
    out[i] = (char)in[i];
  }
  out[end] = '\0';
  return true;
}
// A field for the log: quoted, since it may hold a blank; ? unknown
static char const *shown(char *buf,size_t size,char const *s){
  if(s[0] == '\0')
    return "?";
  snprintf(buf,size,"\"%s\"",s);
  return buf;
}
static char const *mode_name(int dt){
  static char const *names[] = { "V/D1", "data-FR", "DN", "VW" };
  return names[dt & 3];
}

// The call's identity, for the log lines
static void call_text(struct decoder const *dp,char *out,size_t size){
  char a[CALLSIGN + 3],b[CALLSIGN + 3];
  int n = snprintf(out,size,"src=%s dst=%s",shown(a,sizeof a,dp->src),shown(b,sizeof b,dp->dest));
  if(n >= 0 && (size_t)n < size && (dp->down[0] != '\0' || dp->up[0] != '\0'))
    n += snprintf(out + n,size - (size_t)n," down=%s up=%s",shown(a,sizeof a,dp->down),shown(b,sizeof b,dp->up));
  if(n >= 0 && (size_t)n < size && dp->radio[0] != '\0')
    n += snprintf(out + n,size - (size_t)n," radio=%s",shown(a,sizeof a,dp->radio));
  if(n >= 0 && (size_t)n < size && dp->have_position)
    n += snprintf(out + n,size - (size_t)n," lat=%.5f lon=%.5f",dp->position.latitude,dp->position.longitude);
  if(n >= 0 && (size_t)n < size)
    snprintf(out + n,size - (size_t)n," dgid=%d %s",dp->dgid,mode_name(dp->dt));
}
static void set_description(struct decoder *dp){
  char d[64];
  snprintf(d,sizeof d,"YSF %s",dp->src[0] != '\0' ? dp->src : "?");
  ysf_audio_set_description(dp->audio,d);
}

// The call's time of the receiver's 'seconds'
static int64_t call_time(struct decoder const *dp,double seconds){
  return dp->call_start + llrint(1e9 * (seconds - dp->call_start_rx));
}
static void end_call(struct decoder *dp,char const *why){
  if(!dp->in_call)
    return;
  ysf_audio_end(dp->audio);
  char text[160];
  call_text(dp,text,sizeof text);
  decoder_event(dp,call_time(dp,dp->call_last_rx),"CALL_END %s %s after %.1f s, %.1f s of voice",text,why,
                dp->call_last_rx - dp->call_start_rx + Frame_ns * 1e-9,dp->voice_frames * 0.02);
  dp->in_call = false;
}
static void start_call(struct decoder *dp,uint32_t fich,int64_t when,double rx_time){
  dp->in_call = true;
  dp->calls++;
  dp->call_start = when;
  dp->call_start_rx = dp->call_last_rx = rx_time;
  dp->fi = ysf_fich_fi(fich);
  dp->dt = ysf_fich_dt(fich);
  dp->dgid = ysf_fich_sc(fich);
  dp->voice_frames = 0;
  dp->dest[0] = dp->src[0] = dp->down[0] = dp->up[0] = dp->radio[0] = '\0';
  dp->have_position = false;
}
// Text from the air as a field (field_text()), or "" if it is not one
static void air_text(char *out,uint8_t const *in,int n){
  if(!field_text(out,in,n))
    out[0] = '\0';
}
// A destination: one that starts with five '*' is everyone's, as ten are (a radio may send its
// own ID in the second five, in some fields and not others: that would be a change each time)
static void dest_text(char *out,uint8_t const *in){
  uint8_t d[CALLSIGN];
  memcpy(d,in,CALLSIGN);
  if(memcmp(d,"*****",5) == 0)
    memset(d,'*',CALLSIGN);
  air_text(out,d,CALLSIGN);
}
// A field of the call's from text heard: true if it is new to the call
static bool take(char *field,char const *text){
  if(text[0] == '\0' || strcmp(text,field) == 0)
    return false;
  strcpy(field,text);
  return true;
}
// Two stations: both known, and not the same
static bool differ(char const *known,char const *heard){
  return known[0] != '\0' && heard[0] != '\0' && strcmp(known,heard) != 0;
}
// The position heard: true if it is new to the call (to the 5 decimals logged: one that moves
// less is not news)
static bool take_position(struct decoder *dp,struct ysf_position const *p){
  bool const moved = !dp->have_position || fabs(p->latitude - dp->position.latitude) >= 0.5e-5
    || fabs(p->longitude - dp->position.longitude) >= 0.5e-5;
  dp->position = *p;
  dp->have_position = true;
  return moved;
}

// The superframe's fields to the call, if they are its station's: the superframe has the call's
// source or radio ID, or the call has neither and the superframe one of them. (Another station's,
// its header and the last call's terminator missed, would have ended the call as it came, if they
// differ from the call's; a superframe with neither, which could be anyone's, gives nothing.)
// True if anything is new
static bool take_superframe(struct decoder *dp){
  if(!dp->in_call || !dp->sf.open || dp->sf.taken)
    return false;
  dp->sf.taken = true;
  bool const ours = (dp->sf.src[0] != '\0' && strcmp(dp->sf.src,dp->src) == 0)
    || (dp->sf.radio[0] != '\0' && strcmp(dp->sf.radio,dp->radio) == 0)
    || (dp->src[0] == '\0' && dp->radio[0] == '\0' && (dp->sf.src[0] != '\0' || dp->sf.radio[0] != '\0'));
  if(!ours)
    return false;
  bool changed = take(dp->dest,dp->sf.dest);
  changed |= take(dp->src,dp->sf.src);
  changed |= take(dp->down,dp->sf.down);
  changed |= take(dp->up,dp->sf.up);
  changed |= take(dp->radio,dp->sf.radio);
  if(dp->sf.have_position)
    changed |= take_position(dp,&dp->sf.position);
  if(dp->sf.dgid != dp->dgid){
    dp->dgid = dp->sf.dgid;
    changed = true;
  }
  return changed;
}
static void call_update(struct decoder *dp,double rx_time){
  char text[160];
  call_text(dp,text,sizeof text);
  decoder_event(dp,call_time(dp,rx_time),"CALL_UPDATE %s",text);
  set_description(dp);
}

// The receiver's frame lock came or went
static void on_lock(void *arg,bool locked){
  struct decoder * const dp = arg;
  if(Verbose > 1)
    decoder_event(dp,dp->block_time,"frame sync %s",locked ? "acquired" : "lost");
  if(!locked){
    take_superframe(dp); // (what it adds is in the CALL_END)
    end_call(dp,"lost");
    dp->sf.open = false;
  }
}

// A DN frame's data channel, into the superframe's fields
static void hear_dch(struct decoder *dp,int fn,struct ysf_dch const *dch){
  switch(fn){
  case 0: dest_text(dp->sf.dest,dch->octets); break;
  case 1: air_text(dp->sf.src,dch->octets,CALLSIGN); break;
  case 2: air_text(dp->sf.down,dch->octets,CALLSIGN); break;
  case 3: air_text(dp->sf.up,dch->octets,CALLSIGN); break;
  case 5: air_text(dp->sf.radio,dch->octets + RADIO_ID,RADIO_ID); break;
  case 6: // the position's first half
    memcpy(dp->sf.gps,dch->octets,10);
    dp->sf.have_gps6 = true;
    break;
  case 7: // its second, if this superframe's frame 6 (the one before) was heard
    if(dp->sf.have_gps6){
      memcpy(dp->sf.gps + 10,dch->octets,10);
      dp->sf.have_position = ysf_dn_position(&dp->sf.position,dp->sf.gps);
    }
    break;
  default: break; // remarks and data
  }
}

// Each frame, as the receiver reads it
static void on_frame(void *arg,struct ysf_received const *r){
  struct decoder * const dp = arg;
  int64_t const when = signal_time(dp,r->time);
  dp->frames++;
  int fn = dp->fn;  // this frame's, for VW's voice
  if(!r->fich.valid){
    dp->bad++;
    // Only a frame with its sync word, and only a few after the last good FICH, are taken to carry
    // what that one's did, a frame on in its superframe: after that, nothing until a FICH says
    // again what is sent
    uint64_t const since = r->number - dp->fich_number;
    if(!dp->in_call || dp->fi != YSF_FI_COMMUNICATION || !r->sync_found || since > (uint64_t)Inherit_max)
      return;
    fn = (int)((dp->fn + since) % (uint64_t)(dp->ft + 1));
  } else {
    uint32_t const f = r->fich.value;
    int const fi = ysf_fich_fi(f);
    if(fi == YSF_FI_TEST)
      return;
    fn = ysf_fich_fn(f);
    bool const dn = fi == YSF_FI_COMMUNICATION && ysf_fich_dt(f) == YSF_DT_VD2;
    // A DN superframe ends at its last frame, or at a frame of another (its last missed)
    if(dn && dp->sf.open && dp->sf.base != r->number - (uint64_t)fn && take_superframe(dp))
      call_update(dp,dp->call_last_rx);
    if(fi == YSF_FI_HEADER && dp->in_call && dp->fi != YSF_FI_HEADER){
      take_superframe(dp);
      end_call(dp,"new header"); // a transmission without its terminator (a header repeated is not one)
    }
    if(fi == YSF_FI_TERMINATOR && take_superframe(dp))
      call_update(dp,dp->call_last_rx);
    // The frame's fields, before anything is learned from them
    char csd_dest[CALLSIGN + 1] = "",csd_src[CALLSIGN + 1] = "",csd_down[CALLSIGN + 1] = "",csd_up[CALLSIGN + 1] = "";
    if(fi == YSF_FI_HEADER || fi == YSF_FI_TERMINATOR){
      struct ysf_dch csd;
      ysf_csd_decode(&csd,r->soft,0);
      if(csd.valid){
        dest_text(csd_dest,csd.octets);
        air_text(csd_src,csd.octets + CALLSIGN,CALLSIGN);
      }
      ysf_csd_decode(&csd,r->soft,1);
      if(csd.valid){
        air_text(csd_down,csd.octets,CALLSIGN);
        air_text(csd_up,csd.octets + CALLSIGN,CALLSIGN);
      }
    } else if(dn){
      if(!dp->sf.open || dp->sf.base != r->number - (uint64_t)fn){
        memset(&dp->sf,0,sizeof dp->sf);
        dp->sf.open = true;
        dp->sf.base = r->number - (uint64_t)fn;
      }
      dp->sf.dgid = ysf_fich_sc(f);
      struct ysf_dch dch;
      ysf_dn_dch_decode(&dch,r->soft);
      if(dch.valid)
        hear_dch(dp,fn,&dch);
    }
    // Another station (its header and the last call's terminator missed): a source or radio ID
    // heard, in a header or terminator or this superframe, that is not the call's
    if(dp->in_call && (differ(dp->src,csd_src) || (dn && (differ(dp->src,dp->sf.src) || differ(dp->radio,dp->sf.radio)))))
      end_call(dp,"new source");
    if(fi == YSF_FI_TERMINATOR && !dp->in_call)
      return; // a terminator alone (another station's too) is the end of a call not heard
    // A terminator's callsigns, for a call with a radio ID but no source yet, could be another
    // station (that station's header and radio ID missed, and the call's terminator): not taken,
    // nor its DG-ID
    bool const withheld = fi == YSF_FI_TERMINATOR && dp->src[0] == '\0' && dp->radio[0] != '\0';
    if(withheld)
      csd_dest[0] = csd_src[0] = csd_down[0] = csd_up[0] = '\0';
    bool const fresh = !dp->in_call;
    if(fresh)
      start_call(dp,f,when,r->time);
    bool changed = false;
    if(!dn && !withheld){ // (DN's DG-ID is the superframe's, taken with it)
      changed = !fresh && dp->dgid != ysf_fich_sc(f);
      dp->dgid = ysf_fich_sc(f);
    }
    // the mode changing within a call (DN to VW with no new header, say); a withheld terminator's
    // could be another station's, and is not taken
    if(!withheld){
      changed |= !fresh && dp->dt != ysf_fich_dt(f);
      dp->dt = ysf_fich_dt(f);
    }
    dp->fi = fi;
    dp->fn = fn;
    dp->ft = ysf_fich_ft(f);
    dp->fich_number = r->number;
    changed |= take(dp->dest,csd_dest);
    changed |= take(dp->src,csd_src);
    changed |= take(dp->down,csd_down);
    changed |= take(dp->up,csd_up);
    if(dn && fn >= dp->ft)
      changed |= take_superframe(dp); // its last frame
    if(fresh || changed){
      char text[160];
      call_text(dp,text,sizeof text);
      decoder_event(dp,call_time(dp,r->time),"%s %s",fresh ? "CALL_START" : "CALL_UPDATE",text);
      set_description(dp);
    }
    if(fi == YSF_FI_TERMINATOR){
      dp->call_last_rx = r->time;
      end_call(dp,"end");
      return;
    }
  }
  dp->call_last_rx = r->time;
  if(dp->fi != YSF_FI_COMMUNICATION)
    return;
  int64_t const at = call_time(dp,r->time);
  if(dp->dt == YSF_DT_VD2){
    for(int b=0; b < YSF_BLOCKS; b++){
      struct ysf_ambe a;
      ysf_dn_voice(&a,r->bits,b);
      ysf_audio_dn(dp->audio,&a,at + b * Voice_ns);
      dp->voice_frames++;
    }
  } else if(dp->dt == YSF_DT_VOICE_FR){
    for(int b=ysf_vw_first_voice(fn,dp->ft); b < YSF_BLOCKS; b++){
      uint8_t raw[YSF_VW_VOICE_BITS];
      ysf_vw_voice(raw,r->bits,b);
      ysf_audio_vw(dp->audio,raw,at + b * Voice_ns);
      dp->voice_frames++;
    }
  }
}

static void status_line(struct decoder const *dp){
  struct session const * const sp = dp->sp;
  struct ysf_rx_status st;
  ysf_rx_get_status(dp->rx,&st);
  decoder_event(dp,0,"status: %s, offset %+.0f Hz, frames %'llu bad %'llu, calls %'llu, packets %'llu drops %'llu dupes %'llu filled %'llu resyncs %'llu overruns %'llu",
		st.frame_locked ? "locked" : "searching",st.afc_offset,
		(unsigned long long)dp->frames,(unsigned long long)dp->bad,(unsigned long long)dp->calls,
		(unsigned long long)atomic_load(&sp->packets),(unsigned long long)atomic_load(&sp->drops),
		(unsigned long long)atomic_load(&sp->dupes),(unsigned long long)atomic_load(&sp->filled),
		(unsigned long long)atomic_load(&sp->resyncs),(unsigned long long)atomic_load(&sp->overruns));
}

static void decoder_event(struct decoder const *dp,int64_t when,char const *fmt,...){
  va_list ap;
  va_start(ap,fmt);
  log_event(dp->sp->ssrc,dp->frequency,when,fmt,ap);
  va_end(ap);
}
