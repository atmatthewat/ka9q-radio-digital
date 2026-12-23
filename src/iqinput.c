// I/Q input shared by the digital voice decoders (p25d and its companions)
// Reads the RTP and status streams of radiod's complex baseband (I/Q) channels, puts each channel's
// packets back in order and hands its samples to a decode thread of its own
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <assert.h>
#include <errno.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sysexits.h>
#include <sys/socket.h>

#include "misc.h"
#include "multicast.h"
#include "rtp.h"
#include "status.h"
#include "client_status.h"
#include "import.h"
#include "timing.h"
#include "defaults.h"
#include "iqinput.h"

// Theory of operation
//
// Threads. One input thread (the program's main(), in iq_input_loop()) reads every status and data
// packet of every input group, so the session table and each session's RTP state are its alone and
// need no lock. Each channel (SSRC) gets a decode thread at its first usable data packet
// (start_decoder()), which runs the program's own code, so a channel that decodes slowly holds up no
// other. What the threads share here is the log (Output_mutex: one whole line at a time) and each
// session's queue.
//
// Sessions and formats. A session is one {SSRC, sender address and port}: radiod sends a
// channel's status from the socket it sends the channel's data from, so the two have one source
// address and port, and the port is what tells two radiods on one host apart (pcmrecord compares
// both too: same_socket()). radiod's payload types are dynamic, so a data packet means nothing
// until a status from its sender has said which sample rate, channel count and encoding its payload
// type stands for. So a session is made by its first status, data before that is dropped, and data
// whose type is not (yet) known to be two-channel I/Q in an encoding convert_iq() reads is counted
// as unusable. Each block carries the sample rate
// and channel frequency it arrived with. The status also gives the stream's clock reference (GPS
// time against an RTP timestamp), from which each block is stamped with the time of the signal, not
// of its decoding (session_time(); 0 until a reference that fits has arrived).
//
// The queue. Packets are put back in sequence order in a window of IQ_RESEQ packets and passed on
// as soon as nothing is missing before them; a missing one is waited for until a packet IQ_RESEQ
// later arrives, then given up for lost. A gap in the timestamps up to Max_fill is filled with
// zeroes, because the receivers measure time in samples: symbol timing and every count of what was
// lost on the air go by it, and closing a gap up would look to them like a jump in the middle of a
// symbol. A longer gap is not filled (a resync), nor is one before a packet with the RTP marker;
// event times stay right either way, since each block has its own time from the clock reference.
// Between the input thread and a decode thread the blocks go through a list under the session's
// qmutex, bounded at Max_queue of samples: a decoder that falls that far behind loses whole blocks
// (overruns) rather than letting the queue grow. A session closes after Iq_input.timeout without
// data (without status, if no decode thread was started for it); its decode thread first decodes
// what is queued.

extern const char *App_path;
extern int Verbose;

struct iq_input Iq_input = {
  .timeout = 20,
  .scan_interval = BILLION,
};
struct session *Sessions;
pthread_mutex_t Output_mutex = PTHREAD_MUTEX_INITIALIZER;
volatile sig_atomic_t Terminate;
volatile sig_atomic_t Signal;

// Tuning constants
static double const Max_fill = 1.0;   // Fill gaps up to this many seconds with zeroes; resynchronize on longer ones
static int64_t const Max_clock_error = 2 * BILLION; // A status's clock reference further off than this isn't used
static double const Max_queue = 5.0;  // Seconds of samples queued to a decoder before blocks are dropped

static int Data_fd[IQ_MAX_MCAST];
static int Status_fd[IQ_MAX_MCAST];

static void process_status(int fd);
static void process_data(int fd);
static void scan_sessions(int64_t now);
static struct session *lookup_session(struct sockaddr_storage const *sender,uint32_t ssrc);
static struct session *create_session(struct sockaddr_storage const *sender,uint32_t ssrc);
static void close_session(struct session *sp,char const *reason);
static int start_decoder(struct session *sp);
static void receive_packet(struct session *sp,struct rtp_header const *rtp,uint8_t const *data,int frames,enum encoding encoding);
static void send_queue(struct session *sp,bool flush);
static struct block *new_block(struct session const *sp,int count,uint32_t timestamp);
static void enqueue_block(struct session *sp,struct block *bp);
static int convert_iq(float complex *out,uint8_t const *in,int frames,enum encoding encoding);
static int zero_nonfinite(float complex *samples,int frames);
static int64_t session_time(struct session const *sp,uint32_t timestamp);
static int calculate_deadline(struct timespec *deadline,int64_t timeout);

int iq_add_input(char const *name){
  if(Iq_input.ninputs == IQ_MAX_MCAST){
    fprintf(stderr,"Too many multicast addresses; max %d\n",IQ_MAX_MCAST);
    return -1;
  }
  Iq_input.input[Iq_input.ninputs++] = name;
  return 0;
}

// Data and status for each group: same name, different ports
// resolve_mcast() keeps retrying until the name resolves, so starting before avahi is ready is OK
void iq_open(void){
  struct sockaddr_storage *source = NULL; // Remains NULL if there is none
  if(Iq_input.source != NULL){
    source = calloc(1,sizeof(struct sockaddr_storage));
    assert(source != NULL);
    resolve_mcast(Iq_input.source,source,0,NULL,0,0);
  }
  for(int i=0; i < Iq_input.ninputs; i++){
    struct sockaddr_storage sock;
    char iface[1024];
    resolve_mcast(Iq_input.input[i],&sock,DEFAULT_RTP_PORT,iface,sizeof(iface),0);
    Data_fd[i] = listen_mcast(source,&sock,iface);
    resolve_mcast(Iq_input.input[i],&sock,DEFAULT_STAT_PORT,iface,sizeof(iface),0);
    Status_fd[i] = listen_mcast(source,&sock,iface);
    if(Data_fd[i] == -1 || Status_fd[i] == -1){
      fprintf(stderr,"Can't set up input from %s, exiting\n",Iq_input.input[i]);
      exit(EX_TEMPFAIL); // Let systemd restart us
    }
    int const n = 1 << 20; // 1 MB
    if(setsockopt(Data_fd[i],SOL_SOCKET,SO_RCVBUF,&n,sizeof(n)) == -1)
      perror("setsockopt");
    if(Verbose)
      fprintf(stderr,"%s: listening to %s\n",App_path,Iq_input.input[i]);
  }
  FREE(source);
}

static void closedown(int a){
  Signal = a;
  Terminate = 1; // iq_input_loop() sees it within a second
}

// Increase or decrease logging level, as in radiod
static void verbosity(int a){
  if(a == SIGUSR1)
    Verbose++;
  else if(a == SIGUSR2)
    Verbose = (Verbose <= 0) ? 0 : Verbose - 1;
}

// Graceful signal catch
void iq_catch_signals(void){
  signal(SIGINT,closedown);
  signal(SIGQUIT,closedown);
  signal(SIGTERM,closedown);
  signal(SIGPIPE,SIG_IGN);
  signal(SIGUSR1,verbosity);
  signal(SIGUSR2,verbosity);
}

// Read both data and status in one thread, as pcmrecord does,
// so the session table and RTP state need no locks
void iq_input_loop(void){
  int const ninputs = Iq_input.ninputs;
  struct pollfd pfd[2*IQ_MAX_MCAST];
  for(int i=0; i < ninputs; i++){
    pfd[2*i].fd = Data_fd[i];
    pfd[2*i].events = POLLIN;
    pfd[2*i+1].fd = Status_fd[i];
    pfd[2*i+1].events = POLLIN;
  }
  int64_t last_scan = gps_time_ns();
  while(!Terminate){
    int const n = poll(pfd,2*ninputs,1000); // Wait 1 sec max so we can scan the session list
    if(n < 0){
      if(errno == EINTR)
	continue;
      perror("poll");
      break;
    }
    for(int i=0; i < ninputs; i++){
      if(pfd[2*i+1].revents & (POLLIN|POLLPRI))
	process_status(Status_fd[i]);
      if(pfd[2*i].revents & (POLLIN|POLLPRI))
	process_data(Data_fd[i]);
    }
    int64_t const now = gps_time_ns();
    if(now >= last_scan + Iq_input.scan_interval){
      scan_sessions(now);
      last_scan = now;
    }
  }
}

// Channel status from radiod: sample rate, channels, encoding, frequency, and the clock reference for RTP timestamps
static void process_status(int fd){
  uint8_t buffer[PKTSIZE];
  struct sockaddr_storage sender;
  socklen_t socksize = sizeof(sender);
  ssize_t const length = recvfrom(fd,buffer,sizeof(buffer),0,(struct sockaddr *)&sender,&socksize);
  if(length < 0){
    if(errno != EINTR)
      perror("recvfrom status");
    return;
  }
  if(length < 3 || buffer[0] != STATUS)
    return; // Ignore commands

  uint32_t const ssrc = get_ssrc(buffer+1,length-1);
  if(ssrc == 0)
    return; // Front end status only
  if(Iq_input.ssrc != 0 && ssrc != Iq_input.ssrc)
    return;

  struct session *sp = lookup_session(&sender,ssrc);
  bool const new_session = (sp == NULL);
  if(sp == NULL && (sp = create_session(&sender,ssrc)) == NULL)
    return;

  // Decode directly into the session's copy, since not every parameter is in every status message
  decode_client_status(&sp->status,buffer+1,length-1);
  sp->last_status = gps_time_ns();

  // Cache this sender's payload type for the data path
  int const type = sp->status.rtp_pt & 0x7f;
  sp->pt_table[type].encoding = sp->status.output_encoding;
  sp->pt_table[type].samprate = sp->status.output_samprate;
  sp->pt_table[type].channels = sp->status.output_channels;
  if(Iq_input.status != NULL)
    Iq_input.status(sp);

  if(new_session && Verbose)
    session_event(sp,0,"new channel: %s, %'d Hz, %d channels, %s, %s demod, filter %+.0f to %+.0f Hz, agc %s, from %s",
		  sp->status.description,sp->status.output_samprate,sp->status.output_channels,
		  encoding_string(sp->status.output_encoding),demod_name_from_type(sp->status.demod_type),
		  sp->status.low_edge,sp->status.high_edge,sp->status.agc_enable ? "on" : "off",
		  formatsock(&sender,false));

  if(!sp->warned && (sp->status.output_channels != 2 || iq_sample_size(sp->status.output_encoding) == 0)){
    session_event(sp,0,"can't decode: need 2 channels (I/Q) of s16le, s16be, f32le or f32be; stream is %d channels %s",
		  sp->status.output_channels,encoding_string(sp->status.output_encoding));
    sp->warned = true;
  }
}

// RTP data. Packets are dropped until the channel's status has arrived, as in pcmrecord:
// radiod's payload types are dynamic so the status is the only way to know the format
static void process_data(int fd){
  uint8_t buffer[PKTSIZE];
  struct sockaddr_storage sender;
  socklen_t socksize = sizeof(sender);
  ssize_t size = recvfrom(fd,buffer,sizeof(buffer),0,(struct sockaddr *)&sender,&socksize);
  if(size < 0){
    if(errno != EINTR)
      perror("recvfrom");
    return;
  }
  if(size < RTP_MIN_SIZE)
    return; // Too small for RTP, ignore

  struct rtp_header rtp;
  uint8_t const * const dp = ntoh_rtp(&rtp,buffer);
  size -= dp - buffer;
  if(size <= 0)
    return; // Bogus RTP header
  if(rtp.pad){
    // Remove padding
    size -= dp[size-1];
    rtp.pad = 0;
  }
  if(size <= 0)
    return;

  if(Iq_input.ssrc != 0 && rtp.ssrc != Iq_input.ssrc)
    return;

  struct session * const sp = lookup_session(&sender,rtp.ssrc);
  if(sp == NULL)
    return; // Wait for the status to create it

  sp->last_data = gps_time_ns();
  atomic_fetch_add(&sp->packets,1);

  struct pt_table const * const pt = &sp->pt_table[rtp.type & 0x7f];
  int const sampsize = iq_sample_size(pt->encoding);
  if(pt->channels != 2 || pt->samprate <= 0 || sampsize == 0){
    atomic_fetch_add(&sp->unusable,1);
    return; // Not yet known, or not I/Q
  }
  int const frames = (int)(size / (2 * sampsize));
  if(frames <= 0)
    return;

  if(!sp->running && start_decoder(sp) != 0)
    return;

  if(pt->samprate != sp->samprate){
    // New stream, or the sample rate changed: deliver what's waiting and start over
    if(sp->samprate != 0){
      send_queue(sp,true);
      if(Verbose)
	session_event(sp,0,"sample rate changed from %'d to %'d Hz",sp->samprate,pt->samprate);
    }
    sp->samprate = pt->samprate;
    sp->rtp.init = false;
  }
  receive_packet(sp,&rtp,dp,frames,pt->encoding);
}

// Resequence, then pass samples to the decoder in RTP timestamp order
// Modelled on pcmrecord's process_data() and send_wav_queue()
// A packet older than the next one expected is a duplicate or came too late, and is dropped.
// But if the next packet to arrive is the one after it in sequence, the sender has restarted with
// new sequence numbers: what is queued goes out and reception starts again from there. A packet
// IQ_RESEQ or more ahead gives up on the missing ones; how far the timestamps then jump decides
// between filling and resynchronizing (send_queue())
static void receive_packet(struct session *sp,struct rtp_header const *rtp,uint8_t const *data,int frames,enum encoding encoding){
  if(sp->rtp.odd_seq_set){
    if(rtp->seq == sp->rtp.odd_seq){
      // Sender probably restarted; flush queue and start over
      send_queue(sp,true);
      sp->rtp.init = false;
      atomic_fetch_add(&sp->resyncs,1);
    } else
      sp->rtp.odd_seq_set = false;
  }
  if(!sp->rtp.init){
    sp->rtp.seq = rtp->seq;
    sp->rtp.timestamp = rtp->timestamp;
    sp->rtp.init = true;
    sp->rtp.odd_seq_set = false;
    if(Verbose > 1)
      session_event(sp,0,"init seq %u timestamp %u",rtp->seq,rtp->timestamp);
  }
  int16_t const seqdiff = rtp->seq - sp->rtp.seq;
  if(seqdiff < 0){
    // Old or duplicate; its place has already been taken. But the sender may have restarted, so remember it
    atomic_fetch_add(&sp->dupes,1);
    sp->rtp.odd_seq = rtp->seq + 1;
    sp->rtp.odd_seq_set = true;
    return;
  } else if(seqdiff >= IQ_RESEQ){
    // Give up waiting for the lost packet(s), deliver what we have
    send_queue(sp,true);
    int16_t const lost = rtp->seq - sp->rtp.seq;
    if(lost >= IQ_RESEQ){
      // Long outage; the timestamp jump decides between filling and resynchronizing
      atomic_fetch_add(&sp->drops,lost);
      sp->rtp.seq = rtp->seq;
    }
  }
  sp->rtp.odd_seq_set = false;
  struct block ** const qp = &sp->reseq[rtp->seq % IQ_RESEQ];
  if(*qp != NULL){
    atomic_fetch_add(&sp->dupes,1); // Already have this one
    return;
  }
  struct block * const bp = new_block(sp,frames,rtp->timestamp);
  if(bp == NULL)
    return;
  convert_iq(bp->samples,data,frames,encoding);
  int const bad = zero_nonfinite(bp->samples,frames);
  if(bad > 0 && atomic_fetch_add(&sp->nonfinite,bad) == 0)
    session_event(sp,bp->time,"NaN or infinite I/Q values in the stream, fed to the decoder as zero");
  bp->marker = rtp->marker;
  *qp = bp;
  sp->pending++;
  send_queue(sp,false);
}

// If !flush, deliver everything on the resequencing queue up to the first missing packet
// If flush, empty the entire queue, counting the missing packets as drops
// Timestamp gaps up to Max_fill seconds become zeroes so the decoder's symbol timing isn't broken
static void send_queue(struct session *sp,bool flush){
  for(int i=0; i < IQ_RESEQ; i++,sp->rtp.seq++){
    struct block ** const qp = &sp->reseq[sp->rtp.seq % IQ_RESEQ];
    struct block * const bp = *qp;
    if(bp == NULL){
      if(!flush || sp->pending == 0)
	break; // Stop on first empty entry if we're not resynchronizing, or when the queue is empty
      atomic_fetch_add(&sp->drops,1);
      continue;
    }
    *qp = NULL;
    sp->pending--;
    int32_t const jump = (int32_t)(bp->timestamp - sp->rtp.timestamp);
    if(jump > 0 && !bp->marker){
      // Timestamp jumped: lost packet(s), or the sender paused
      if(jump <= Max_fill * sp->samprate){
	struct block * const zp = new_block(sp,jump,sp->rtp.timestamp);
	if(zp != NULL){
	  memset(zp->samples,0,jump * sizeof(zp->samples[0]));
	  enqueue_block(sp,zp);
	  atomic_fetch_add(&sp->filled,jump);
	}
	if(Verbose > 1)
	  session_event(sp,bp->time,"timestamp jump %'d samples, filled with zeroes",jump);
      } else {
	atomic_fetch_add(&sp->resyncs,1);
	if(Verbose)
	  session_event(sp,bp->time,"timestamp jump %'d samples (%.1f sec), resynchronizing",jump,(double)jump / sp->samprate);
      }
    } else if(jump < 0){
      // Timestamp went backward, probably a sender restart; just carry on from here
      atomic_fetch_add(&sp->resyncs,1);
      if(Verbose > 1)
	session_event(sp,bp->time,"timestamp went back %'d samples",-jump);
    }
    sp->rtp.timestamp = bp->timestamp + bp->count;
    enqueue_block(sp,bp);
  }
}

// Allocate a block for 'count' samples starting at RTP time 'timestamp', filling in what the decoder needs
static struct block *new_block(struct session const *sp,int count,uint32_t timestamp){
  struct block * const bp = malloc(sizeof(*bp) + count * sizeof(bp->samples[0]));
  if(bp == NULL)
    return NULL;
  bp->next = NULL;
  bp->timestamp = timestamp;
  bp->marker = false;
  bp->samprate = sp->samprate;
  bp->frequency = sp->status.radio_frequency;
  bp->bb_power = client_status_has(&sp->status,BASEBAND_POWER) ? dB2power(sp->status.baseband_power) : 0;
  bp->n0 = client_status_has(&sp->status,NOISE_DENSITY) ? dB2power(sp->status.noise_density) : 0;
  bp->low = sp->status.low_edge;
  bp->high = sp->status.high_edge;
  bp->time = session_time(sp,timestamp);
  bp->count = count;
  return bp;
}

// Hand a block to the session's decode thread
static void enqueue_block(struct session *sp,struct block *bp){
  bp->next = NULL;
  pthread_mutex_lock(&sp->qmutex);
  if(sp->qsamples + bp->count > Max_queue * sp->samprate){
    // Decoder has fallen far behind; drop rather than grow without limit
    pthread_mutex_unlock(&sp->qmutex);
    atomic_fetch_add(&sp->overruns,1);
    FREE(bp);
    return;
  }
  if(sp->qtail != NULL)
    sp->qtail->next = bp;
  else
    sp->queue = bp;
  sp->qtail = bp;
  sp->qsamples += bp->count;
  pthread_cond_signal(&sp->qcond);
  pthread_mutex_unlock(&sp->qmutex);
}

// Sender's clock time of an RTP timestamp, in ns since the GPS epoch, from the status stream's
// GPS_TIME/RTP_TIMESNAP pair (as pcmrecord computes file start times). 0 if not known.
// The pair is believed only if the timestamp has moved on from it by about as long as it is since that
// status came. The first status of a channel radiod has just made on request may not fit its data: radiod
// starts the channel at its template's sample rate, with a timestamp made from its own uptime at that
// rate, then starts it again at the rate asked for with a timestamp made at that one, but the status
// answering the request still has the first. Going by it would put the channel ahead by a fraction of
// radiod's uptime (seconds, or hours) until the next status, and time out every call on it
static int64_t session_time(struct session const *sp,uint32_t timestamp){
  if(sp->status.gps_time == 0 || sp->samprate <= 0)
    return 0;
  int64_t const since = (int64_t)BILLION * (int32_t)(timestamp - sp->status.rtp_timesnap) / sp->samprate;
  if(llabs(since - (gps_time_ns() - sp->last_status)) > Max_clock_error)
    return 0;
  return sp->status.gps_time + since;
}

// Walk through session list, close idle ones
// A channel with a decoder is idle when its data stops; one that has only sent status, when that stops
static void scan_sessions(int64_t now){
  if(Iq_input.scan != NULL)
    Iq_input.scan(now);
  struct session *next = NULL;
  for(struct session *sp = Sessions; sp != NULL; sp = next){
    next = sp->next; // save in case sp is closed
    int64_t const last = sp->running ? sp->last_data : sp->last_status;
    if(now - last >= Iq_input.timeout * BILLION)
      close_session(sp,"idle timeout");
    else if(Iq_input.expired != NULL){
      char const * const reason = Iq_input.expired(sp,now);
      if(reason != NULL)
	close_session(sp,reason);
    }
  }
}

// The same address and port
bool same_socket(struct sockaddr_storage const *a,struct sockaddr_storage const *b){
  return address_match(a,b) == 1 && getportnumber(a) == getportnumber(b);
}

// Find existing session, move it to the top of the list to speed later lookups
// Sessions are defined by {ssrc, sender address and port}
static struct session *lookup_session(struct sockaddr_storage const *sender,uint32_t ssrc){
  struct session *sp;
  for(sp = Sessions; sp != NULL; sp = sp->next){
    if(sp->ssrc == ssrc && same_socket(&sp->sender,sender))
      break;
  }
  if(sp != NULL && sp->prev != NULL){
    sp->prev->next = sp->next;
    if(sp->next != NULL)
      sp->next->prev = sp->prev;
    sp->next = Sessions;
    sp->prev = NULL;
    Sessions->prev = sp;
    Sessions = sp;
  }
  return sp;
}

// Create a new session from its first status packet. The decode thread starts with the first data
static struct session *create_session(struct sockaddr_storage const *sender,uint32_t ssrc){
  struct session * const sp = calloc(1,sizeof(*sp));
  if(sp == NULL)
    return NULL; // Unlikely
  static uint32_t receivers;
  sp->ssrc = ssrc;
  sp->receiver = ++receivers;
  memcpy(&sp->sender,sender,sizeof(sp->sender));
  memcpy(sp->pt_table,PT_table,sizeof(sp->pt_table));
  sp->last_status = sp->last_data = gps_time_ns();
  pthread_mutex_init(&sp->qmutex,NULL);
  pthread_cond_init(&sp->qcond,NULL);
  atomic_init(&sp->terminate,false);
  atomic_init(&sp->site,NULL);

  sp->prev = NULL;
  sp->next = Sessions;
  if(sp->next != NULL)
    sp->next->prev = sp;
  Sessions = sp;
  return sp;
}

static int start_decoder(struct session *sp){
  if(pthread_create(&sp->thread,NULL,Iq_input.decode,sp) != 0){
    perror("pthread_create");
    return -1;
  }
  sp->running = true;
  if(Iq_input.started != NULL)
    Iq_input.started(sp);
  return 0;
}

// Stop the decode thread (it finishes what's queued), remove from the list and free
static void close_session(struct session *sp,char const *reason){
  if(sp == NULL)
    return;
  if(sp->running){
    send_queue(sp,true);
    atomic_store(&sp->terminate,true);
    pthread_mutex_lock(&sp->qmutex);
    pthread_cond_broadcast(&sp->qcond);
    pthread_mutex_unlock(&sp->qmutex);
    pthread_join(sp->thread,NULL);
    sp->running = false;
    if(Iq_input.stopped != NULL)
      Iq_input.stopped(sp);
  }
  if(Verbose)
    session_event(sp,0,"closed (%s): packets %'llu drops %'llu dupes %'llu filled %'llu resyncs %'llu overruns %'llu unusable %'llu nonfinite %'llu",
		  reason,
		  (unsigned long long)sp->packets,(unsigned long long)sp->drops,(unsigned long long)sp->dupes,
		  (unsigned long long)sp->filled,(unsigned long long)sp->resyncs,(unsigned long long)sp->overruns,
		  (unsigned long long)sp->unusable,(unsigned long long)sp->nonfinite);

  if(sp->prev != NULL)
    sp->prev->next = sp->next;
  else
    Sessions = sp->next;
  if(sp->next != NULL)
    sp->next->prev = sp->prev;

  for(int i=0; i < IQ_RESEQ; i++)
    FREE(sp->reseq[i]);
  struct block *next = NULL;
  for(struct block *bp = sp->queue; bp != NULL; bp = next){
    next = bp->next;
    FREE(bp);
  }
  pthread_mutex_destroy(&sp->qmutex);
  pthread_cond_destroy(&sp->qcond);
  FREE(sp);
}

void iq_close_sessions(char const *reason){
  while(Sessions != NULL)
    close_session(Sessions,reason);
}

// Take the next block off the session's queue. NULL once the session is closing and nothing is left
struct block *iq_next_block(struct session *sp){
  pthread_mutex_lock(&sp->qmutex);
  while(sp->queue == NULL && !atomic_load(&sp->terminate)){
    struct timespec deadline;
    calculate_deadline(&deadline,BILLION); // 1 second backstop
    pthread_cond_timedwait(&sp->qcond,&sp->qmutex,&deadline);
  }
  struct block * const bp = sp->queue;
  if(bp != NULL){
    sp->queue = bp->next;
    if(sp->queue == NULL)
      sp->qtail = NULL;
    sp->qsamples -= bp->count;
  }
  pthread_mutex_unlock(&sp->qmutex);
  return bp;
}

// Bytes per sample (one of I or Q) for the encodings we can decode, 0 for the rest
int iq_sample_size(enum encoding encoding){
  switch(encoding){
  case S16LE:
  case S16BE:
    return sizeof(int16_t);
  case F32LE:
  case F32BE:
    return sizeof(float);
#ifdef HAS_FLOAT16
  case F16LE:
  case F16BE:
    return sizeof(float16_t);
#endif
  default:
    return 0;
  }
}

// Convert one packet's I/Q payload to complex floats; integers are scaled to +/-1
static int convert_iq(float complex *out,uint8_t const *in,int frames,enum encoding encoding){
  float * const fp = (float *)out; // a float complex is two floats, real part first
  size_t const count = 2 * (size_t)frames;  // I and Q
  switch(encoding){
  case S16BE:
    import_s16_be(fp,in,count);
    break;
  case S16LE:
    import_s16_le(fp,in,count);
    break;
  case F32LE:
    import_f32_le(fp,in,count);
    break;
  case F32BE:
    import_f32_be(fp,in,count);
    break;
#ifdef HAS_FLOAT16
  case F16LE:
    import_f16_le(fp,in,count);
    break;
  case F16BE:
    import_f16_be(fp,in,count);
    break;
#endif
  default:
    return -1;
  }
  return frames;
}

// Replace each NaN or infinite I or Q value with zero, and say how many there were. One such
// value reaching the receivers would make every loop it feeds (the gain control, the carrier
// frequency estimate, the symbol timing) NaN for good, and nothing after it on that channel would
// ever decode again: one NaN a tenth of the way into a 60 s control channel recording cut the
// trunking blocks p25d logged from 2,456 to 212, all from before it. A zero costs next to
// nothing: from that recording with a NaN and an infinity fed as zeros, p25d logged 2,457. Only the
// floating point encodings can carry such values, but checking every encoding keeps this simple.
static int zero_nonfinite(float complex *samples,int frames){
  float * const fp = (float *)samples; // real part first, as in convert_iq()
  int bad = 0;
  for(int i=0; i < 2 * frames; i++){
    if(!isfinite(fp[i])){
      fp[i] = 0;
      bad++;
    }
  }
  return bad;
}

static int calculate_deadline(struct timespec *deadline,int64_t timeout){
  assert(deadline != NULL);
  if(deadline == NULL)
    return -1;
  clock_gettime(CLOCK_REALTIME,deadline);
  if(timeout > 0){
    deadline->tv_nsec += timeout % BILLION;
    deadline->tv_sec += timeout / BILLION;
    if(deadline->tv_nsec >= BILLION){
      deadline->tv_nsec -= BILLION;
      deadline->tv_sec++;
    }
  }
  return 0;
}

// Logging. Every event is one line on standard output:
//   Sat 21 Nov 2026 23:51:02.123456 UTC ssrc 851012 851.012500 MHz <event text>
// The time format is format_gpstime()'s, as packetd and aprsfeed use. 'when' is in ns since the
// GPS epoch like every time in ka9q-radio; 0 means now. Lines from different threads don't mix
void log_event(uint32_t ssrc,double frequency,int64_t when,char const *fmt,va_list ap){
  char timestring[100];
  format_gpstime(timestring,sizeof(timestring),when != 0 ? when : gps_time_ns());
  pthread_mutex_lock(&Output_mutex);
  fprintf(stdout,"%s ssrc %u %.6lf MHz ",timestring,ssrc,frequency * 1e-6);
  vfprintf(stdout,fmt,ap);
  fputc('\n',stdout);
  pthread_mutex_unlock(&Output_mutex);
}

// Event for a channel, from the input thread
void session_event(struct session const *sp,int64_t when,char const *fmt,...){
  va_list ap;
  va_start(ap,fmt);
  log_event(sp->ssrc,sp->status.radio_frequency,when,fmt,ap);
  va_end(ap);
}
