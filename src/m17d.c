// M17 decoder daemon for ka9q-radio
// Reads complex baseband (I/Q) RTP streams from radiod, runs one M17 receiver per SSRC and logs the
// calls and packets it decodes, one timestamped line per event, on standard output; sends their voice
// as RTP audio streams
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (M17)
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
#include "m17audio.h"
#include "m17rx.h"

// Theory of operation
//
// Input, as dstard and nxdnd. One input thread (main(), iq_input_loop()) reads every input group and
// hands each channel's samples, in order and with the time of the signal, to a decode thread of the
// channel's own (iqinput.c; decode_task()). That thread alone runs the channel's receiver (m17rx.c)
// and owns its struct decoder, so the receiver's callbacks keep state without locking. A channel must
// be at 19,200 Hz, the receiver's four samples a symbol; any other rate is said once and not decoded.
//
// Calls. M17 is conventional and has no repeater protocol of its own on the air: a transmission is a
// link setup frame (LSF) and stream frames, or an LSF and packet frames, then the end of transmission
// marker (EoT). A call (a stream) starts at an LSF whose CRC passes, with its addresses (DST, SRC),
// TYPE and META, or, joining a stream late or missing its LSF, at its first stream frame with none:
// each stream frame's link information channel (LICH) carries a sixth of the LSF, so the six of a
// superframe (240 ms) give it whole, checked by its CRC. It ends (M17 2.2, section 2.4) at the EoT, at
// a new LSF, when the frame lock is lost (six frame periods without a good frame, the specification's
// 240 ms; logged as an end if the end-of-stream bit came), when the frame number goes back or an LSF
// from the LICH names another source or destination (another transmission whose LSF and the last's
// end were missed), or when the channel is retuned or closed. The frame number and its end-of-stream
// bit have no CRC, and a frame decoded to the wrong codeword reads clean: so the bit alone ends
// nothing, and a number is believed when it is the last believed moved on by the frame periods since,
// or when the next clean frame's is it moved on so (frame_number()); a call's first number only when
// the next agrees. CALL_START is logged at a call's
// start with what is known then, CALL_UPDATE when the LSF is first learned or its META says something
// new (a text message complete, a position, extended callsigns), and CALL_END with how long the call
// lasted and how much of it was voice. META may change at each superframe (a GNSS position does), so
// each LSF the LICH gives is read again. Text from the air is logged with anything but printable ASCII
// as '?', a message's quotes as '.
//
// Packets. A packet transmission's LSF and frames (up to 33 of 25 bytes) are put together and the
// packet's CRC checked (m17fec.c); PACKET is logged with its addresses and protocol, and an SMS's text;
// an encrypted one (its LSF says so) with its cipher and length only, as the specification has it
// discarded.
// A packet that misses a frame or fails its CRC is logged as such at the EoT or the lock's loss.
//
// Signed streams (TYPE's signed bit) end with an authentication frame (number 7FFB: the signer's
// callsign) and four frames of signature; the signer is logged, the signature is not checked (no
// keys), and those frames are not voice.
//
// Time, as dstard. A frame's time is the sender's, from the stream; until that is known, our clock's
// at the receiver's first sample and the sample count since. Within a call, times are the call's first
// frame's and the receiver's time since.
//
// Voice. A stream whose TYPE says voice or voice+data and no encryption has each frame's payload go to
// Codec 2 (m17audio.c, when built with it), a frame whose convolutional code changed more than
// M17_MAX_STREAM_ERRORS bits (the payload has no CRC) concealed as a lost one. Encrypted streams are
// logged and not played. Until a call's LSF is known (joined late) its frames are not played: the
// specification forbids playing what may be encrypted. The stream has the channel's SSRC and the
// call's source in its description.

// Tuning constants
static int const Ctl_ttl = 1;         // Commands to radiod, as tune and control send them
static int64_t const Frame_ns = 40 * 1000000LL;
static uint16_t const Auth_fn = 0x7FFB;  // a signed stream's authentication frame

// Decode thread view of a channel
struct decoder {
  struct session *sp;
  struct m17_rx *rx;
  struct m17_audio *audio;   // NULL without --pcm-out or Codec 2
  double samprate;
  double frequency;          // of the block being decoded
  int64_t block_time;        // sender's time of the block's first sample, 0 if unknown
  uint64_t block_start;      // sample count at the start of the block being decoded
  uint64_t samples;          // samples fed to the receiver since it was created
  uint64_t next_report;      // sample count for the next -v status line
  int64_t local_origin;      // without the sender's time: our clock's at the receiver's first sample, 0 not yet
  bool have_timestamp;
  uint32_t next_timestamp;   // RTP timestamp the next block should have

  // The LSF as the stream frames' LICH carry it: chunks so far (a bit map)
  struct m17_lich_lsf lich;      // the LSF from the LICH

  // The call in progress
  bool in_call;
  bool have_lsf;             // its LSF is known (its own, or the LICH's)
  uint8_t lsf[M17_LSF_BYTES];
  int64_t call_start;        // sender time of its first frame (signal_time())
  double call_start_rx;      // and the receiver's (seconds into its signal): the call's timeline
  double call_last_rx;       // is call_start plus the receiver's time since
  uint64_t voice_frames;     // 40 ms frames of voice
  // Frame numbers have no CRC, and a frame decoded to the wrong codeword reads clean: a number is
  // believed when it is the last believed moved on by the frame periods since, or when the next clean
  // frame's is it moved on so (a candidate until then). A call's first number is believed only when
  // the next clean frame's agrees with it
  bool have_fn;
  bool fn_sure;              // the last number believed from two frames, not the call's first alone
  uint16_t last_fn;          // the last frame number believed (end bit cleared)
  double last_fn_time;       // its frame's receiver time, seconds
  bool have_candidate;
  uint16_t candidate_fn;     // a number out of step, not yet believed
  double candidate_time;
  bool eos;                  // the end of stream bit read, not yet confirmed by the EoT or the lock's loss
  struct m17_text text;
  char message[M17_TEXT_MAX + 1];
  bool have_position;
  struct m17_gnss gnss;
  char origin[M17_ADDRESS_TEXT],reflector[M17_ADDRESS_TEXT]; // extended callsigns
  char signer[M17_ADDRESS_TEXT];
  char pending_signer[M17_ADDRESS_TEXT]; // from a clean authentication frame, till the next clean frame
  double pending_signer_time;            // that frame's receiver time

  // The packet in progress
  bool in_packet;            // frames or an LSF of one
  bool packet_failed;        // a frame lost or its CRC failed: logged, the rest ignored until its end
  bool packet_lsf;           // its LSF is known
  uint8_t packet_lsf_bytes[M17_LSF_BYTES];
  struct m17_packet packet;
  int64_t packet_start;

  uint64_t frames,lsfs,calls,packets; // for the status line
};

// Command line params
const char *App_path;
int Verbose;
static char const *Locale;
static int Update = 10;               // Seconds of stream between -v status lines
static char const *Output;            // Speech output group (--pcm-out), NULL for none
static char const *Name = "m17d";     // Service name it is advertised under
static int Mcast_ttl = DEFAULT_TTL;   // of the voice output
static int IP_tos = DEFAULT_IP_TOS;
static char const *Config_file;       // -f
static struct chanfile *Channels;     // those the file asks radiod for; NULL: none
static struct chanfile_form const Forms[] = { { M17_RX_SAMPRATE, 6250 }, { 0, 0 } }; // four samples a symbol

// Global variables
static struct p25_audio_group *Audio_group;

static void *decode_task(void *arg);
static void start_receiver(struct decoder *dp,double samprate);
static void on_frame(void *arg,struct m17_received const *r);
static void on_lock(void *arg,bool locked);
static void end_call(struct decoder *dp,char const *why);
static void end_packet(struct decoder *dp,char const *why);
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
      print_version("m17d");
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
  if(m17_codec_name() == NULL)
    fprintf(stderr,"%s: built without Codec 2: no voice output\n",App_path);
  Iq_input.decode = decode_task;
  iq_open();
  if(Output != NULL && m17_codec_name() != NULL){
    if((Audio_group = p25_audio_open(Output,Default_mcast_iface,Mcast_ttl,IP_tos,Name)) == NULL)
      exit(EX_TEMPFAIL); // Let systemd restart us
    if(Verbose)
      fprintf(stderr,"%s: voice to %s (%s)\n",App_path,Output,m17_codec_name());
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
    snprintf(name,sizeof(name),"m17 %u",sp->ssrc);
    pthread_setname(name);
  }
  struct decoder dec = {
    .sp = sp,
  };
  struct decoder * const dp = &dec;
  dp->audio = m17_audio_create(Audio_group,sp->ssrc);

  struct block *bp;
  while((bp = iq_next_block(sp)) != NULL){ // NULL: told to terminate, and nothing left
    // Retuned: what the receiver holds (a frame half read, its timing, its carrier) is another
    // frequency's, so it starts again
    bool const retuned = dp->rx != NULL && dp->frequency != bp->frequency;
    if(retuned){
      end_call(dp,"retuned");
      end_packet(dp,"retuned");
    }
    dp->frequency = bp->frequency;
    dp->block_time = bp->time;
    dp->block_start = dp->samples;
    if(bp->samprate != dp->samprate || retuned)
      start_receiver(dp,bp->samprate);
    else if(dp->have_timestamp && bp->timestamp != dp->next_timestamp && dp->rx != NULL){
      m17_rx_restart(dp->rx); // samples lost, and too many to fill: on_lock() runs in here if it was locked
      dp->local_origin = 0;   // and the sample count no longer tells the time: our clock's is taken again
    }
    dp->have_timestamp = true;
    dp->next_timestamp = bp->timestamp + bp->count;
    if(bp->time == 0 && dp->local_origin == 0 && dp->samprate > 0)
      dp->local_origin = gps_time_ns() - llrint(1e9 * (double)dp->samples / dp->samprate);

    m17_audio_set_signal(dp->audio,dp->frequency,bp->bb_power,bp->n0,bp->low,bp->high);
    if(dp->rx != NULL)
      m17_rx_samples(dp->rx,bp->samples,bp->count); // on_frame(), on_lock() run in here
    dp->samples += bp->count;
    // A transmission's voice ends when none has come for a while, by the call's timeline as its
    // voice was placed (only a call's voice is played)
    if(dp->in_call && dp->rx != NULL)
      m17_audio_poll(dp->audio,call_time(dp,m17_rx_signal_time(dp->rx)));
    FREE(bp);

    if(Verbose && Update > 0 && dp->samples >= dp->next_report){
      if(dp->rx != NULL)
	status_line(dp);
      dp->next_report += (uint64_t)(Update * dp->samprate);
    }
  }
  end_call(dp,"closed");
  end_packet(dp,"closed");
  m17_audio_destroy(dp->audio);
  delete_m17_rx(dp->rx);
  return NULL;
}

// First block, or the sample rate changed
static void start_receiver(struct decoder *dp,double samprate){
  if(dp->rx != NULL){
    end_call(dp,"lost");
    end_packet(dp,"lost");
    delete_m17_rx(dp->rx);
    dp->rx = NULL;
  }
  dp->samprate = samprate;
  dp->samples = dp->block_start = 0;
  dp->local_origin = 0;
  dp->next_report = (uint64_t)(Update * samprate);
  if(samprate != M17_RX_SAMPRATE){
    decoder_event(dp,dp->block_time,"can't decode at %'.0lf Hz: M17 needs %'d Hz",samprate,M17_RX_SAMPRATE);
    return;
  }
  struct m17_rx_config config;
  m17_rx_config_defaults(&config);
  if((dp->rx = create_m17_rx(&config)) == NULL){
    fprintf(stderr,"ssrc %u: can't create M17 receiver\n",dp->sp->ssrc);
    return;
  }
  m17_rx_set_frame_handler(dp->rx,on_frame,dp);
  m17_rx_set_lock_handler(dp->rx,on_lock,dp);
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

// Text from the air as it is logged: anything but printable ASCII as '?', a quote as '
static void air_text(char *s){
  for(; *s != '\0'; s++)
    if(*s == '"')
      *s = '\'';
    else if(*s < 0x20 || *s >= 0x7f)
      *s = '?';
}

// Degrees to 5 decimals with a point, whatever the locale's
static char *degrees(char *out,size_t size,double v){
  long const n = lround(fabs(v) * 1e5);
  snprintf(out,size,"%s%ld.%05ld",v < 0 && n != 0 ? "-" : "",n / 100000,n % 100000);
  return out;
}

// An LSF's addresses, TYPE and the call's META, for the log lines
static int lsf_text(char *out,size_t size,bool have,uint8_t const lsf[M17_LSF_BYTES]){
  if(!have)
    return snprintf(out,size,"src=? dst=?");
  char src[M17_ADDRESS_TEXT],dst[M17_ADDRESS_TEXT];
  struct m17_type const t = m17_type_of(lsf);
  // (quoted: base-40 has a space, so a reflector's module is "M17-XYZ A")
  int n = snprintf(out,size,"src=\"%s\" dst=\"%s\"",m17_address_text(src,lsf + 6),m17_address_text(dst,lsf));
  if(n >= 0 && (size_t)n < size && t.stream)
    n += snprintf(out + n,size - (size_t)n," %s",m17_data_name(t.data));
  if(n >= 0 && (size_t)n < size && t.can != 0)
    n += snprintf(out + n,size - (size_t)n," can=%d",t.can);
  char const *cipher = m17_encryption_name(t); // (a packet's too: it is then not read)
  if(n >= 0 && (size_t)n < size && cipher != NULL)
    n += snprintf(out + n,size - (size_t)n," cipher=%s",cipher);
  if(n >= 0 && (size_t)n < size && t.stream && t.signed_stream)
    n += snprintf(out + n,size - (size_t)n," signed");
  return n;
}
// A position as logged
static int position_text(char *out,size_t size,struct m17_gnss const *g){
  char lat[24],lon[24];
  int n = snprintf(out,size," lat=%s lon=%s",degrees(lat,sizeof lat,g->latitude),degrees(lon,sizeof lon,g->longitude));
  if(n >= 0 && (size_t)n < size && g->altitude_valid)
    n += snprintf(out + n,size - (size_t)n," alt=%.0f",g->altitude);
  if(n >= 0 && (size_t)n < size && g->velocity_valid)
    n += snprintf(out + n,size - (size_t)n," speed=%ld.%ld bearing=%d",lround(g->speed * 10) / 10,
                  lround(g->speed * 10) % 10,g->bearing); // (a point, whatever the locale's)
  return n;
}
static void call_text(struct decoder const *dp,char *out,size_t size){
  int n = lsf_text(out,size,dp->have_lsf,dp->lsf);
  if(n >= 0 && (size_t)n < size && dp->origin[0] != '\0')
    n += snprintf(out + n,size - (size_t)n," orig=\"%s\"",dp->origin);
  if(n >= 0 && (size_t)n < size && dp->reflector[0] != '\0')
    n += snprintf(out + n,size - (size_t)n," refl=\"%s\"",dp->reflector);
  if(n >= 0 && (size_t)n < size && dp->signer[0] != '\0')
    n += snprintf(out + n,size - (size_t)n," signer=\"%s\"",dp->signer);
  if(n >= 0 && (size_t)n < size && dp->message[0] != '\0')
    n += snprintf(out + n,size - (size_t)n," msg=\"%s\"",dp->message);
  if(n >= 0 && (size_t)n < size && dp->have_position)
    position_text(out + n,size - (size_t)n,&dp->gnss);
}
static void set_description(struct decoder *dp){
  char d[64],src[M17_ADDRESS_TEXT];
  snprintf(d,sizeof d,"M17 %s",dp->have_lsf ? m17_address_text(src,dp->lsf + 6) : "?");
  m17_audio_set_description(dp->audio,d);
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
static void end_call(struct decoder *dp,char const *why){
  if(!dp->in_call)
    return;
  m17_audio_end(dp->audio);
  char text[384];
  call_text(dp,text,sizeof text);
  decoder_event(dp,call_time(dp,dp->call_last_rx),"CALL_END %s %s after %.1f s, %.1f s of voice",text,why,
                dp->call_last_rx - dp->call_start_rx + 1e-9 * Frame_ns,dp->voice_frames * 0.04);
  dp->in_call = false;
}
static void start_call(struct decoder *dp,int64_t when,double rx_time){
  dp->in_call = true;
  dp->have_lsf = false;
  dp->calls++;
  dp->call_start = when;
  dp->call_start_rx = dp->call_last_rx = rx_time;
  dp->voice_frames = 0;
  dp->have_fn = dp->fn_sure = dp->have_candidate = dp->eos = false;
  m17_lich_reset(&dp->lich);
  m17_text_reset(&dp->text);
  dp->message[0] = dp->origin[0] = dp->reflector[0] = dp->signer[0] = dp->pending_signer[0] = '\0';
  dp->have_position = false;
}
static bool same_parties(uint8_t const a[M17_LSF_BYTES],uint8_t const b[M17_LSF_BYTES]){
  return memcmp(a,b,12) == 0;
}
// An LSF (its own, or the LICH's) into the call: true if anything logged changed
static bool take_lsf(struct decoder *dp,uint8_t const lsf[M17_LSF_BYTES]){
  bool changed = !dp->have_lsf || memcmp(dp->lsf,lsf,14) != 0; // addresses and TYPE
  memcpy(dp->lsf,lsf,M17_LSF_BYTES);
  dp->have_lsf = true;
  uint8_t const *meta = lsf + 14;
  switch(m17_meta_type(m17_type_of(lsf))){
  case M17_META_TEXT:
    if(m17_text_add(&dp->text,meta)){
      char message[M17_TEXT_MAX + 1];
      m17_text_get(&dp->text,message);
      air_text(message);
      if(strcmp(message,dp->message) != 0){
        strcpy(dp->message,message);
        changed = true;
      }
    }
    break;
  case M17_META_GNSS:
    {
      struct m17_gnss g;
      if(m17_gnss_parse(&g,meta) && g.position_valid){
        // Only a change the log shows is news (a move of the 5 decimals logged, the altitude, the velocity)
        char now[128],last[128];
        position_text(now,sizeof now,&g);
        if(dp->have_position)
          position_text(last,sizeof last,&dp->gnss);
        if(!dp->have_position || strcmp(now,last) != 0){
          dp->gnss = g;
          dp->have_position = true;
          changed = true;
        }
      }
    }
    break;
  case M17_META_EXTENDED:
    {
      char origin[M17_ADDRESS_TEXT],reflector[M17_ADDRESS_TEXT];
      static uint8_t const none[6];
      m17_address_text(origin,meta);
      if(memcmp(meta,none,6) == 0)
        origin[0] = '\0';
      m17_address_text(reflector,meta + 6);
      if(memcmp(meta + 6,none,6) == 0)
        reflector[0] = '\0';
      if(strcmp(origin,dp->origin) != 0 || strcmp(reflector,dp->reflector) != 0){
        strcpy(dp->origin,origin);
        strcpy(dp->reflector,reflector);
        changed = true;
      }
    }
    break;
  case M17_META_RESERVED:
    break;
  }
  return changed;
}

// ---------------- packets ----------------

static void packet_event(struct decoder *dp,char const *what){
  char text[384];
  int n = lsf_text(text,sizeof text,dp->packet_lsf,dp->packet_lsf_bytes);
  if(n >= 0 && (size_t)n < sizeof text && what != NULL)
    n += snprintf(text + n,sizeof text - (size_t)n," %s",what);
  if(n >= 0 && (size_t)n < sizeof text && dp->packet_lsf && m17_meta_type(m17_type_of(dp->packet_lsf_bytes)) == M17_META_TEXT){
    // A packet's META text is one block
    uint8_t const *meta = dp->packet_lsf_bytes + 14;
    struct m17_text t;
    m17_text_reset(&t);
    char message[M17_TEXT_MAX + 1];
    if(m17_text_add(&t,meta)){
      m17_text_get(&t,message);
      air_text(message);
      snprintf(text + n,sizeof text - (size_t)n," meta=\"%s\"",message);
    }
  }
  decoder_event(dp,dp->packet_start,"PACKET %s",text);
}
static void start_packet(struct decoder *dp,int64_t when,uint8_t const *lsf){
  dp->in_packet = true;
  dp->packet_failed = false;
  dp->packet_lsf = lsf != NULL;
  if(lsf != NULL)
    memcpy(dp->packet_lsf_bytes,lsf,M17_LSF_BYTES);
  dp->packet_start = when;
  m17_packet_reset(&dp->packet);
}
// A packet's end without its last frame (or with frames lost)
static void end_packet(struct decoder *dp,char const *why){
  if(!dp->in_packet)
    return;
  dp->in_packet = false;
  if(dp->packet_failed)
    return; // (said)
  char what[64];
  snprintf(what,sizeof what,"incomplete (%s)",why);
  packet_event(dp,what);
}
static char const *protocol_name(long p){
  static char const *const Names[] = { "raw", "AX.25", "APRS", "6LoWPAN", "IPv4", "SMS", "Winlink" };
  return p >= 0 && p < (long)(sizeof Names / sizeof Names[0]) ? Names[p] : NULL;
}
static void packet_frame(struct decoder *dp,struct m17_received const *r,int64_t when){
  uint8_t const meta = r->frame.packet[M17_PACKET_CHUNK];
  if(dp->in_packet && (meta & 0x80) == 0 && ((meta >> 2) & 0x1F) == 0
     && (dp->packet.length > 0 || dp->packet_failed)){
    // A first frame in a packet: another packet, perhaps another station's, whose LSF failed. The
    // last one's LSF is not this one's
    end_packet(dp,"new packet");
  }
  if(!dp->in_packet)
    start_packet(dp,when,NULL);
  if(dp->packet_failed)
    return;
  switch(m17_packet_add(&dp->packet,r->frame.packet)){
  case M17_PACKET_MORE:
    return;
  case M17_PACKET_BAD:
    packet_event(dp,"failed (a frame lost, or its CRC)");
    dp->packet_failed = true;
    return;
  case M17_PACKET_DONE:
    break;
  }
  dp->packets++;
  dp->in_packet = false;
  if(dp->packet_lsf && m17_type_of(dp->packet_lsf_bytes).encryption != M17_ENCRYPTION_NONE){
    // Encrypted (the LSF says, and lsf_text() logs its cipher): the spec has it discarded, so its
    // length only, nothing of what it holds
    char what[64];
    snprintf(what,sizeof what,"bytes=%d",dp->packet.length);
    packet_event(dp,what);
    return;
  }
  int used = 0;
  long const protocol = m17_packet_protocol(dp->packet.data,dp->packet.length,&used);
  char what[256];
  char const *name = protocol_name(protocol);
  int n = name != NULL ? snprintf(what,sizeof what,"proto=%s",name) : snprintf(what,sizeof what,"proto=%ld",protocol);
  if(protocol == 5 || protocol == 2){
    // SMS: UTF-8 text to its NUL; APRS: its text (TNC2 form)
    char text[200];
    int k = 0;
    for(int i=used; i < dp->packet.length && dp->packet.data[i] != 0 && k < (int)sizeof text - 4; i++)
      text[k++] = (char)dp->packet.data[i];
    if(k == (int)sizeof text - 4){
      memcpy(text + k,"...",3);
      k += 3;
    }
    text[k] = '\0';
    air_text(text);
    snprintf(what + n,sizeof what - (size_t)n," msg=\"%s\"",text);
  } else
    snprintf(what + n,sizeof what - (size_t)n," bytes=%d",dp->packet.length - used);
  packet_event(dp,what);
}

// ---------------- frames ----------------

// The receiver's frame lock came or went
static void on_lock(void *arg,bool locked){
  struct decoder * const dp = arg;
  if(Verbose > 1)
    decoder_event(dp,dp->block_time,"frame sync %s",locked ? "acquired" : "lost");
  if(!locked){
    m17_lich_reset(&dp->lich);
    end_call(dp,dp->eos ? "end" : "lost"); // an end of stream bit, confirmed by the signal's going
    end_packet(dp,"lost");
  }
}

// A stream frame's LICH: when it completes an LSF whose CRC passes (m17_lich_add()), that LSF into the
// call
static void lich_chunk(struct decoder *dp,struct m17_frame const *f,double rx_time,int64_t when){
  if(f->lich.corrected > M17_MAX_LICH_CORRECTED || !m17_lich_add(&dp->lich,&f->lich)
     || !m17_type_of(dp->lich.lsf).stream)
    return;
  if(dp->have_lsf && !same_parties(dp->lsf,dp->lich.lsf)){
    // Another transmission: its LSF and the last call's end were missed
    uint8_t lsf[M17_LSF_BYTES];
    memcpy(lsf,dp->lich.lsf,sizeof lsf); // (start_call() starts the LICH afresh)
    end_call(dp,"new source");
    start_call(dp,when,rx_time);
    take_lsf(dp,lsf);
    call_event(dp,rx_time,"CALL_START");
    return;
  }
  bool const first = !dp->have_lsf;
  if(take_lsf(dp,dp->lich.lsf) || first)
    call_event(dp,rx_time,"CALL_UPDATE");
}

// Frame periods from one receiver time to another
static long periods(double from,double to){
  return lround((to - from) / (Frame_ns * 1e-9));
}

// A clean stream frame's number, at receiver time 'time': true if it, with a clean frame before it,
// says a new stream has begun (the number gone back, not wrapping). A number that is the last believed
// moved on by the frame periods since (frames lost between) is believed; one that isn't is a candidate,
// believed when the next clean frame's is the candidate moved on so. A number out of step in one frame,
// ahead or behind, is not believed, and the next right one clears it. A call's first number is only
// taken until the next clean frame's agrees with it: one that doesn't takes its place (a wrong first
// number would otherwise make the right ones that follow look gone back)
static bool frame_number(struct decoder *dp,uint16_t number,double time){
  bool const agrees = dp->have_fn && number == ((dp->last_fn + periods(dp->last_fn_time,time)) & 0x7FFF);
  if(!dp->have_fn || !dp->fn_sure || agrees){
    dp->fn_sure = agrees;
    dp->last_fn = number;
    dp->last_fn_time = time;
    dp->have_fn = true;
    dp->have_candidate = false;
    return false;
  }
  if(dp->have_candidate && number == ((dp->candidate_fn + periods(dp->candidate_time,time)) & 0x7FFF)){
    bool const back = dp->candidate_fn < dp->last_fn && !(dp->last_fn >= 0x7F00 && dp->candidate_fn < 0x100);
    dp->last_fn = number;
    dp->last_fn_time = time;
    dp->have_candidate = false;
    return back; // (a jump ahead is the same stream's: a signed stream's authentication frame)
  }
  dp->candidate_fn = number;
  dp->candidate_time = time;
  dp->have_candidate = true;
  return false;
}

// Each frame, as the receiver reads it
static void on_frame(void *arg,struct m17_received const *r){
  struct decoder * const dp = arg;
  struct m17_frame const *f = &r->frame;
  int64_t const when = signal_time(dp,r->time);
  switch(f->kind){
  case M17_KIND_LSF:
    if(!f->lsf_valid){
      // Another transmission, whose LSF failed: the last one's call or packet ends here, and what
      // follows is nobody's until the LICH says (a stream: no voice till then) or for good (a packet)
      m17_lich_reset(&dp->lich);
      end_call(dp,"new LSF");
      end_packet(dp,"new LSF");
      return;
    }
    dp->lsfs++;
    m17_lich_reset(&dp->lich);
    end_call(dp,"new LSF"); // a transmission without its end
    end_packet(dp,"new LSF");
    if(!m17_type_of(f->lsf).stream){
      start_packet(dp,when,f->lsf);
      return;
    }
    start_call(dp,when,r->time);
    take_lsf(dp,f->lsf);
    call_event(dp,r->time,"CALL_START");
    return;
  case M17_KIND_EOT: // (which confirms an end of stream bit, if one came)
    end_call(dp,"end");
    end_packet(dp,"end");
    return;
  case M17_KIND_PACKET:
    end_call(dp,"packet");
    packet_frame(dp,r,when);
    return;
  case M17_KIND_STREAM:
    break;
  case M17_KIND_BERT:
  case M17_KINDS:
    return;
  }
  dp->frames++;
  uint16_t const number = f->fn & 0x7FFF;
  bool const erased = f->errors > M17_MAX_STREAM_ERRORS;
  bool const clean = f->errors <= M17_MAX_STREAM_ERRORS / 4;
  // A frame number that goes back (not wrapping) is another stream, its LSF and the last one's end
  // missed: believed only from two clean frames, the second the first moved on by the periods between
  bool new_stream = false;
  if(clean)
    new_stream = frame_number(dp,number,r->time);
  if(new_stream && dp->in_call)
    end_call(dp,"new stream");
  if(!dp->in_call){
    end_packet(dp,"stream");
    start_call(dp,when,r->time);
    call_event(dp,r->time,"CALL_START");
  }
  lich_chunk(dp,f,r->time,when); // (may end the call and start another: this frame is the new one's)
  dp->call_last_rx = r->time;
  if(clean && !dp->have_fn) // (a new call's, when frame_number() said the last one ended)
    frame_number(dp,number,r->time);
  // The authentication frame comes once, and has no CRC: its signer, from a clean one, is taken when
  // the next clean frame is a signature frame numbered as the periods since say (a frame decoded to the
  // wrong codeword seldom keeps its number, and the next is a frame of its own). Any other clean
  // frame first drops it
  if(clean && number != Auth_fn && dp->pending_signer[0] != '\0'){
    if(number > Auth_fn && number - Auth_fn == periods(dp->pending_signer_time,r->time)
       && strcmp(dp->pending_signer,dp->signer) != 0){
      strcpy(dp->signer,dp->pending_signer);
      call_event(dp,r->time,"CALL_UPDATE");
    }
    dp->pending_signer[0] = '\0';
  }
  struct m17_type const t = m17_type_of(dp->lsf);
  bool const signature = dp->have_lsf && t.signed_stream && number >= Auth_fn;
  if(signature){
    if(number == Auth_fn && clean){
      m17_address_text(dp->pending_signer,f->payload);
      dp->pending_signer_time = r->time;
    }
  } else if(dp->have_lsf && (t.data == M17_DATA_VOICE || t.data == M17_DATA_VOICE_DATA)
            && t.encryption == M17_ENCRYPTION_NONE){
    m17_audio_frame(dp->audio,f->payload,t.data == M17_DATA_VOICE_DATA,erased,call_time(dp,r->time));
    if(!erased)
      dp->voice_frames++;
  }
  // The end of stream bit, no surer than the number: the call ends at the EoT or the lock's loss,
  // logged "end" if the bit came; a clean frame without it after says it was wrong
  if(clean)
    dp->eos = (f->fn & 0x8000) != 0;
}

static void status_line(struct decoder const *dp){
  struct session const * const sp = dp->sp;
  struct m17_rx_status st;
  m17_rx_get_status(dp->rx,&st);
  decoder_event(dp,0,"status: %s, offset %+.0f Hz, LSFs %'llu frames %'llu bad %'llu, calls %'llu packets %'llu, input packets %'llu drops %'llu dupes %'llu filled %'llu resyncs %'llu overruns %'llu",
		st.frame_locked ? "locked" : "searching",st.afc_offset,
		(unsigned long long)dp->lsfs,(unsigned long long)dp->frames,(unsigned long long)st.framer.bad_frames,
		(unsigned long long)dp->calls,(unsigned long long)dp->packets,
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
