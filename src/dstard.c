// D-STAR decoder daemon for ka9q-radio
// Reads complex baseband (I/Q) RTP streams from radiod, runs one D-STAR receiver per SSRC and logs the
// calls it decodes, one timestamped line per event, on standard output; sends their voice as RTP audio
// streams
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (D-STAR)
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
#include "dstaraudio.h"
#include "dstarrx.h"
#include "dstarslow.h"

// Theory of operation
//
// Input, as ysfd and nxdnd. One input thread (main(), iq_input_loop()) reads every input group and
// hands each channel's samples, in order and with the time of the signal, to a decode thread of the
// channel's own (iqinput.c; decode_task()). That thread alone runs the channel's receiver (dstarrx.c)
// and owns its struct decoder, so the receiver's callbacks keep state without locking. A channel must
// be at 19,200 Hz, the receiver's four samples a symbol; any other rate is said once and not decoded.
//
// Calls. D-STAR is conventional: a transmission is a radio header, voice frames, and the end pattern.
// A call starts at a header that passes its CRC, with its callsigns (MY and its suffix, UR, RPT1,
// RPT2) and flags, or, joining a transmission late, at the frame lock (two frame syncs) with none,
// which the slow data's copy of the header gives within a superframe or two (0.42 s each). It ends at
// the end pattern, when the frame lock is lost (three frames of noise, or three frame syncs missed), at a new header, when the slow data's header has
// another MY (another station: its header and the last call's end missed), or when the channel is
// retuned or closed. The slow data's header fills in a call that had no header of its own; a call
// that had one keeps its, as a repeater may send another RPT1 and RPT2 in each. The text message and
// the position (D-PRS or NMEA, dstargps.c) come from the slow data too, which starts afresh with each
// call, so they are always the call's station's. CALL_START is logged at a call's first header or
// frame with what is known then, CALL_UPDATE when the callsigns, the message or the position are
// first learned or change, and CALL_END with how long the call lasted and how much of it was voice.
// Text from the air is logged with anything but printable ASCII as '?', a message's quotes as '.
//
// Time, as ysfd. A frame's time is the sender's, from the stream; until that is known, our clock's at
// the receiver's first sample and the sample count since. Within a call, times are the call's first
// frame's and the receiver's time since.
//
// Voice. Every voice frame of a call goes to the vocoder (dstaraudio.c), which repeats or mutes the
// damaged ones. D-STAR has no encryption. The stream has the channel's SSRC and the call's source in
// its description.

#define CALLSIGN 8                    // characters of a callsign field
#define SUFFIX 4

// Tuning constants
static int const Ctl_ttl = 1;         // Commands to radiod, as tune and control send them
static int64_t const Frame_ns = 20 * 1000000LL;

// Decode thread view of a channel
struct decoder {
  struct session *sp;
  struct dstar_rx *rx;
  struct dstar_audio *audio; // NULL without --pcm-out or a vocoder
  double samprate;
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
  bool have_header;          // its own radio header was heard (not only the slow data's copy)
  int64_t call_start;        // sender time of its first header or frame (signal_time())
  double call_start_rx;      // and the receiver's (seconds into its signal): the call's timeline
  double call_last_rx;       // is call_start plus the receiver's time since
  uint64_t voice_frames;     // 20 ms frames of voice
  char src[CALLSIGN + 1],suffix[SUFFIX + 1],dest[CALLSIGN + 1],rpt1[CALLSIGN + 1],rpt2[CALLSIGN + 1];
  uint8_t flags[3];
  char message[DSTAR_MESSAGE + 1];
  char gps_message[DSTAR_GPS_MESSAGE + 1]; // an Icom radio's, from its NMEA mode
  bool have_position;
  double latitude,longitude;
  struct dstar_slow slow;    // the call's slow data
  // A message and position from the slow data that may not be this call's: until a slow-data header
  // says the station is the call's (or the call ends) they could be another's, whose header and this
  // call's end were missed. Taken into the call then, dropped if the header names another station. A
  // D-PRS position and an Icom GPS message name their sender: dropped too if it is not the call's
  bool pending_message,pending_position,pending_gps_message;
  char next_message[DSTAR_MESSAGE + 1];
  double next_latitude,next_longitude;
  char next_position_source[DSTAR_GPS_CALL + 1]; // "": NMEA, which names nobody
  char next_gps_message[DSTAR_GPS_MESSAGE + 1],next_gps_message_source[9];

  uint64_t frames,erased,headers,calls; // for the status line
};

// Command line params
const char *App_path;
int Verbose;
static char const *Locale;
static int Update = 10;               // Seconds of stream between -v status lines
static char const *Output;            // Speech output group (--pcm-out), NULL for none
static char const *Name = "dstard";     // Service name it is advertised under
static int Mcast_ttl = DEFAULT_TTL;   // of the voice output
static int IP_tos = DEFAULT_IP_TOS;
static char const *Config_file;       // -f
static struct chanfile *Channels;     // those the file asks radiod for; NULL: none
static struct chanfile_form const Forms[] = { { DSTAR_RX_SAMPRATE, 6250 }, { 0, 0 } }; // four samples a symbol

// Global variables
static struct p25_audio_group *Audio_group;

static void *decode_task(void *arg);
static void start_receiver(struct decoder *dp,double samprate);
static void on_frame(void *arg,struct dstar_received const *r);
static void on_lock(void *arg,bool locked);
static void end_call(struct decoder *dp,char const *why);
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
      print_version("dstard");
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
  if(p25_vocoder_name(P25_CODEC_AMBE) == NULL)
    fprintf(stderr,"%s: built without a vocoder: no voice output\n",App_path);
  Iq_input.decode = decode_task;
  iq_open();
  if(Output != NULL && p25_vocoder_name(P25_CODEC_AMBE) != NULL){
    if((Audio_group = p25_audio_open(Output,Default_mcast_iface,Mcast_ttl,IP_tos,Name)) == NULL)
      exit(EX_TEMPFAIL); // Let systemd restart us
    if(Verbose)
      fprintf(stderr,"%s: voice to %s (%s)\n",App_path,Output,p25_vocoder_name(P25_CODEC_AMBE));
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
  if(Channels == NULL)
    fprintf(stderr,"%s: no \"radio =\": it asks radiod for nothing\n",file);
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
    snprintf(name,sizeof(name),"dstar %u",sp->ssrc);
    pthread_setname(name);
  }
  struct decoder dec = {
    .sp = sp,
  };
  struct decoder * const dp = &dec;
  dp->audio = dstar_audio_create(Audio_group,sp->ssrc);

  struct block *bp;
  while((bp = iq_next_block(sp)) != NULL){ // NULL: told to terminate, and nothing left
    // Retuned: what the receiver holds (a frame half read, its timing, its carrier) is another
    // frequency's, so it starts again
    bool const retuned = dp->rx != NULL && dp->frequency != bp->frequency;
    if(retuned){
      end_call(dp,"retuned");
    }
    dp->frequency = bp->frequency;
    dp->block_time = bp->time;
    dp->block_start = dp->samples;
    if(bp->samprate != dp->samprate || retuned)
      start_receiver(dp,bp->samprate);
    else if(dp->have_timestamp && bp->timestamp != dp->next_timestamp && dp->rx != NULL){
      dstar_rx_restart(dp->rx); // samples lost, and too many to fill: on_lock() runs in here if it was locked
      dp->local_origin = 0;   // and the sample count no longer tells the time: our clock's is taken again
    }
    dp->have_timestamp = true;
    dp->next_timestamp = bp->timestamp + bp->count;
    if(bp->time == 0 && dp->local_origin == 0 && dp->samprate > 0)
      dp->local_origin = gps_time_ns() - llrint(1e9 * (double)dp->samples / dp->samprate);

    dstar_audio_set_signal(dp->audio,dp->frequency,bp->bb_power,bp->n0,bp->low,bp->high);
    if(dp->rx != NULL)
      dstar_rx_samples(dp->rx,bp->samples,bp->count); // on_frame(), on_lock() run in here
    dp->samples += bp->count;
    // A transmission's voice ends when none has come for a while, by the call's timeline as its
    // voice was placed (only a call's voice is played)
    if(dp->in_call && dp->rx != NULL)
      dstar_audio_poll(dp->audio,call_time(dp,dstar_rx_signal_time(dp->rx)));
    FREE(bp);

    if(Verbose && Update > 0 && dp->samples >= dp->next_report){
      if(dp->rx != NULL)
	status_line(dp);
      dp->next_report += (uint64_t)(Update * dp->samprate);
    }
  }
  end_call(dp,"closed");
  dstar_audio_destroy(dp->audio);
  delete_dstar_rx(dp->rx);
  return NULL;
}

// First block, or the sample rate changed
static void start_receiver(struct decoder *dp,double samprate){
  if(dp->rx != NULL){
    end_call(dp,"lost");
    delete_dstar_rx(dp->rx);
    dp->rx = NULL;
  }
  dp->samprate = samprate;
  dp->samples = dp->block_start = 0;
  dp->local_origin = 0;
  dp->next_report = (uint64_t)(Update * samprate);
  if(samprate != DSTAR_RX_SAMPRATE){
    decoder_event(dp,dp->block_time,"can't decode at %'.0lf Hz: D-STAR needs %'d Hz",samprate,DSTAR_RX_SAMPRATE);
    return;
  }
  struct dstar_rx_config config;
  dstar_rx_config_defaults(&config);
  if((dp->rx = create_dstar_rx(&config)) == NULL){
    fprintf(stderr,"ssrc %u: can't create D-STAR receiver\n",dp->sp->ssrc);
    return;
  }
  dstar_rx_set_frame_handler(dp->rx,on_frame,dp);
  dstar_rx_set_lock_handler(dp->rx,on_lock,dp);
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

// A field of text from the air as it is logged: unprintable characters as '?', a quote as ', blanks
// at either end dropped (the repeater commands are right-justified: "       E", the echo test)
static void air_text(char *out,uint8_t const *in,int n){
  int start = 0,end = n;
  while(start < end && (in[start] == ' ' || in[start] == 0))
    start++;
  while(end > start && (in[end-1] == ' ' || in[end-1] == 0))
    end--;
  int k = 0;
  for(int i=start; i < end; i++)
    out[k++] = in[i] == '"' ? '\'' : in[i] >= 0x20 && in[i] < 0x7f ? (char)in[i] : '?';
  out[k] = '\0';
}
// A field for the log: quoted, since it may hold blanks, '/' or '=' (air_text() makes any '"' a '); ?
// unknown
static char const *shown(char *buf,size_t size,char const *s){
  if(s[0] == '\0')
    return "?";
  snprintf(buf,size,"\"%s\"",s);
  return buf;
}

// Degrees to 5 decimals with a point, whatever the locale's
static char *degrees(char *out,size_t size,double v){
  long const n = lround(fabs(v) * 1e5);
  snprintf(out,size,"%s%ld.%05ld",v < 0 && n != 0 ? "-" : "",n / 100000,n % 100000);
  return out;
}

// The call's identity, for the log lines
static void call_text(struct decoder const *dp,char *out,size_t size){
  char a[24],b[24];
  int n = snprintf(out,size,"src=%s",shown(a,sizeof a,dp->src));
  if(n >= 0 && (size_t)n < size && dp->suffix[0] != '\0')
    n += snprintf(out + n,size - (size_t)n," suffix=%s",shown(a,sizeof a,dp->suffix));
  if(n >= 0 && (size_t)n < size)
    n += snprintf(out + n,size - (size_t)n," dst=%s",shown(a,sizeof a,dp->dest));
  if(n >= 0 && (size_t)n < size && (dp->rpt1[0] != '\0' || dp->rpt2[0] != '\0'))
    n += snprintf(out + n,size - (size_t)n," rpt1=%s rpt2=%s",shown(a,sizeof a,dp->rpt1),shown(b,sizeof b,dp->rpt2));
  if(n >= 0 && (size_t)n < size && (dp->flags[0] | dp->flags[1] | dp->flags[2]) != 0)
    n += snprintf(out + n,size - (size_t)n," flags=%02x%02x%02x",dp->flags[0],dp->flags[1],dp->flags[2]);
  if(n >= 0 && (size_t)n < size && dp->message[0] != '\0')
    n += snprintf(out + n,size - (size_t)n," msg=\"%s\"",dp->message);
  if(n >= 0 && (size_t)n < size && dp->gps_message[0] != '\0')
    n += snprintf(out + n,size - (size_t)n," gpsmsg=\"%s\"",dp->gps_message);
  if(n >= 0 && (size_t)n < size && dp->have_position){
    char lat[24],lon[24];
    snprintf(out + n,size - (size_t)n," lat=%s lon=%s",degrees(lat,sizeof lat,dp->latitude),
             degrees(lon,sizeof lon,dp->longitude));
  }
}
static void set_description(struct decoder *dp){
  char d[64];
  snprintf(d,sizeof d,"D-STAR %s",dp->src[0] != '\0' ? dp->src : "?");
  dstar_audio_set_description(dp->audio,d);
}

// The call's time of the receiver's 'seconds'
static int64_t call_time(struct decoder const *dp,double seconds){
  return dp->call_start + llrint(1e9 * (seconds - dp->call_start_rx));
}
static void call_event(struct decoder *dp,double rx_time,char const *what){
  char text[384];
  call_text(dp,text,sizeof text);
  decoder_event(dp,call_time(dp,rx_time),"%s %s",what,text);
  set_description(dp);
}
// Whether a sender a GPS report names (a D-PRS packet's, its SSID included; an Icom GPS message's) is
// the call's station, its header's MY: the same callsign, before any SSID or a space. A report that
// names nobody (NMEA) goes by the headers alone; one that names somebody needs the call's station known
// and the same
static bool same_station(char const *source,char const *src){
  if(source[0] == '\0')
    return true;
  if(src[0] == '\0')
    return false;
  size_t const a = strcspn(source,"-"), b = strcspn(src," ");
  return a == b && memcmp(source,src,a) == 0;
}
// The slow data's message and position into the call: true if either changed
static bool take_pending(struct decoder *dp){
  bool changed = false;
  if(dp->pending_message && strcmp(dp->next_message,dp->message) != 0){
    strcpy(dp->message,dp->next_message);
    changed = true;
  }
  if(dp->pending_gps_message && same_station(dp->next_gps_message_source,dp->src)
     && strcmp(dp->next_gps_message,dp->gps_message) != 0){
    strcpy(dp->gps_message,dp->next_gps_message);
    changed = true;
  }
  if(dp->pending_position && same_station(dp->next_position_source,dp->src)){
    // Only a move the 5 decimals logged show is news, measured from the position last logged (so a
    // slow drift adds up)
    if(!dp->have_position || lround(dp->next_latitude * 1e5) != lround(dp->latitude * 1e5)
       || lround(dp->next_longitude * 1e5) != lround(dp->longitude * 1e5)){
      dp->latitude = dp->next_latitude;
      dp->longitude = dp->next_longitude;
      dp->have_position = true;
      changed = true;
    }
  }
  dp->pending_message = dp->pending_position = dp->pending_gps_message = false;
  return changed;
}
static void end_call(struct decoder *dp,char const *why){
  if(!dp->in_call)
    return;
  take_pending(dp); // nothing said they were another's
  dstar_audio_end(dp->audio);
  char text[384];
  call_text(dp,text,sizeof text);
  decoder_event(dp,call_time(dp,dp->call_last_rx),"CALL_END %s %s after %.1f s, %.1f s of voice",text,why,
                dp->call_last_rx - dp->call_start_rx + 1e-9 * Frame_ns,dp->voice_frames * 0.02);
  dp->in_call = false;
}
static void start_call(struct decoder *dp,int64_t when,double rx_time){
  dp->in_call = true;
  dp->have_header = false;
  dp->calls++;
  dp->call_start = when;
  dp->call_start_rx = dp->call_last_rx = rx_time;
  dp->voice_frames = 0;
  dp->src[0] = dp->suffix[0] = dp->dest[0] = dp->rpt1[0] = dp->rpt2[0] = dp->message[0] = dp->gps_message[0] = '\0';
  memset(dp->flags,0,sizeof dp->flags);
  dp->have_position = false;
  dp->pending_message = dp->pending_position = dp->pending_gps_message = false;
  dstar_slow_reset(&dp->slow);
}
// A header's fields into the call: true if any changed
static bool take_header(struct decoder *dp,struct dstar_header const *h){
  char src[CALLSIGN + 1],suffix[SUFFIX + 1],dest[CALLSIGN + 1],rpt1[CALLSIGN + 1],rpt2[CALLSIGN + 1];
  air_text(src,(uint8_t const *)h->my,CALLSIGN);
  air_text(suffix,(uint8_t const *)h->suffix,SUFFIX);
  air_text(dest,(uint8_t const *)h->ur,CALLSIGN);
  air_text(rpt1,(uint8_t const *)h->rpt1,CALLSIGN);
  air_text(rpt2,(uint8_t const *)h->rpt2,CALLSIGN);
  bool const changed = strcmp(src,dp->src) != 0 || strcmp(suffix,dp->suffix) != 0 || strcmp(dest,dp->dest) != 0
    || strcmp(rpt1,dp->rpt1) != 0 || strcmp(rpt2,dp->rpt2) != 0 || memcmp(h->flags,dp->flags,3) != 0;
  strcpy(dp->src,src);
  strcpy(dp->suffix,suffix);
  strcpy(dp->dest,dest);
  strcpy(dp->rpt1,rpt1);
  strcpy(dp->rpt2,rpt2);
  memcpy(dp->flags,h->flags,3);
  return changed;
}

// The receiver's frame lock came or went
static void on_lock(void *arg,bool locked){
  struct decoder * const dp = arg;
  if(Verbose > 1)
    decoder_event(dp,dp->block_time,"frame sync %s",locked ? "acquired" : "lost");
  if(!locked)
    end_call(dp,"lost");
}

// Each header and frame, as the receiver reads them
static void on_frame(void *arg,struct dstar_received const *r){
  struct decoder * const dp = arg;
  int64_t const when = signal_time(dp,r->time);
  switch(r->kind){
  case DSTAR_HEADER:
    dp->headers++;
    end_call(dp,"new header"); // a transmission without its end
    start_call(dp,when,r->time);
    dp->have_header = true;
    take_header(dp,&r->header);
    call_event(dp,r->time,"CALL_START");
    return;
  case DSTAR_END:
    if(dp->in_call)
      dp->call_last_rx = r->time;
    end_call(dp,"end");
    return;
  case DSTAR_VOICE:
    break;
  }
  dp->frames++;
  if(!dp->in_call){
    start_call(dp,when,r->time);
    call_event(dp,r->time,"CALL_START");
  }
  struct dstar_ambe a;
  dstar_ambe_decode(&a,r->bits);
  dstar_audio_frame(dp->audio,&a,call_time(dp,r->time));
  // The call's length and its voice: frames taken as speech, as the audio takes them (not noise, the
  // framer's rule, as its last frames before it lets go may be; no word known wrong)
  bool const erased = dstar_ambe_erased(&a);
  if(!erased){
    dp->call_last_rx = r->time;
    dp->voice_frames++;
  } else
    dp->erased++;

  // An erased frame's slow data is as likely noise as its voice, and the message has no check of its
  // own: the block it is in is dropped (the sync frame, which carries none, still starts the
  // superframe)
  int got = 0;
  if(erased && r->index != 0)
    dstar_slow_break(&dp->slow);
  else
    got = dstar_slow_frame(&dp->slow,r->index,r->bits + DSTAR_AMBE_BITS);
  bool changed = false;
  if(got & DSTAR_SLOW_MESSAGE){
    // As the log has it (printable already; a quote as '), to compare with the last
    for(int i=0; i <= DSTAR_MESSAGE; i++)
      dp->next_message[i] = dp->slow.message[i] == '"' ? '\'' : dp->slow.message[i];
    dp->pending_message = true;
  }
  // A report naming another station than the call's, known, is not the call's: it doesn't displace one
  // waiting for the next header (checked again when taken, for a station learned meanwhile)
  if((got & DSTAR_SLOW_POSITION) && (dp->src[0] == '\0' || same_station(dp->slow.gps.source,dp->src))){
    dp->next_latitude = dp->slow.gps.latitude;
    dp->next_longitude = dp->slow.gps.longitude;
    strcpy(dp->next_position_source,dp->slow.gps.source);
    dp->pending_position = true;
  }
  if((got & DSTAR_SLOW_GPS_MESSAGE) && (dp->src[0] == '\0' || same_station(dp->slow.gps.message_source,dp->src))){
    // As the log has it: printable already; a quote as '
    for(int i=0; i <= DSTAR_GPS_MESSAGE; i++)
      dp->next_gps_message[i] = dp->slow.gps.message[i] == '"' ? '\'' : dp->slow.gps.message[i];
    strcpy(dp->next_gps_message_source,dp->slow.gps.message_source);
    dp->pending_gps_message = true;
  }
  if(got & DSTAR_SLOW_HEADER){
    struct dstar_header const header = dp->slow.header;
    char my[CALLSIGN + 1];
    air_text(my,(uint8_t const *)header.my,CALLSIGN);
    // (one that names no station is neither this call's nor another's: its fields not taken)
    if(my[0] != '\0' && dp->src[0] != '\0' && strcmp(my,dp->src) != 0){
      // Another station: its header and the last call's end were missed. What the slow data said
      // since the last header that named the call's station could be either's: dropped, with any
      // blocks half assembled
      dp->pending_message = dp->pending_position = dp->pending_gps_message = false;
      end_call(dp,"new source");
      start_call(dp,when,r->time);
      take_header(dp,&header);
      call_event(dp,r->time,"CALL_START");
      return;
    }
    if(my[0] != '\0'){
      if(!dp->have_header)
        changed |= take_header(dp,&header);
      changed |= take_pending(dp); // the call's station, still
    }
  }
  if(changed)
    call_event(dp,r->time,"CALL_UPDATE");
}

static void status_line(struct decoder const *dp){
  struct session const * const sp = dp->sp;
  struct dstar_rx_status st;
  dstar_rx_get_status(dp->rx,&st);
  decoder_event(dp,0,"status: %s, offset %+.0f Hz, headers %'llu frames %'llu erased %'llu syncs %'llu missed %'llu hunts %'llu slips %'llu faded %'llu, calls %'llu, packets %'llu drops %'llu dupes %'llu filled %'llu resyncs %'llu overruns %'llu",
		st.frame_locked ? "locked" : "searching",st.afc_offset,
		(unsigned long long)dp->headers,(unsigned long long)dp->frames,(unsigned long long)dp->erased,
		(unsigned long long)st.framer.syncs,(unsigned long long)st.framer.missed_syncs,
		(unsigned long long)st.framer.hunts,(unsigned long long)st.framer.slips,(unsigned long long)st.framer.faded,
		(unsigned long long)dp->calls,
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
