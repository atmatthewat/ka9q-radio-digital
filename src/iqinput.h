// I/Q input shared by the digital voice decoders (p25d and its companions): the RTP and status streams
// of any number of radiod channels, each delivered in order to a decode thread of its own
// See iqinput.c for how it works
// Copyright 2026, Matthew Kaufman, KA6SQG

#ifndef _IQINPUT_H
#define _IQINPUT_H 1

#include <complex.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <sys/socket.h>

#include "multicast.h"
#include "rtp.h"
#include "radio.h"

#define IQ_MAX_MCAST 20   // Maximum number of input groups
#define IQ_RESEQ 32       // Resequencing queue, packets. radiod sends one to three packets per 20 ms block

struct site; // the program's own, if it has any: see struct session

// One block of complex samples on its way from the input thread to a decode thread
// Also the resequencing queue entry for the packet it came from
struct block {
  struct block *next;
  uint32_t timestamp;      // RTP timestamp of the first sample
  bool marker;             // RTP marker: don't fill the gap before this packet
  double samprate;         // Hz; a change restarts the decoder
  double frequency;        // Hz, channel frequency from the status stream
  float bb_power,n0;       // radiod's signal power and noise density for the channel, power ratios
  float low,high;          // and its filter edges, Hz: passed on in the speech stream's status
  int64_t time;            // Sender's time of the first sample, ns since GPS epoch; 0 if not yet known
  int count;               // complex samples
  float complex samples[]; // I in the real part, Q in the imaginary, as radiod sends them
};

// One for each channel (SSRC) being decoded
struct session {
  struct session *prev;
  struct session *next;
  struct sockaddr_storage sender; // radiod's address and port, the same for status and data
  uint32_t ssrc;
  uint32_t receiver;              // unique among sessions, where the SSRC may not be: two radiods may send one

  // From the status stream. Written and read only by the input thread
  chan_t chan;
  struct frontend frontend;
  struct pt_table pt_table[128]; // This sender's payload types, learned from its status
  int samprate;                  // of the stream being fed to the decoder
  bool warned;                   // Unusable stream already reported
  int64_t last_status;           // gps_time_ns() of last status packet
  int64_t last_data;             // and data packet

  // RTP reception, input thread only
  struct rtp_state rtp;          // seq and timestamp are the next ones expected
  struct block *reseq[IQ_RESEQ]; // Packets waiting for an earlier one, indexed by sequence number
  int pending;                   // Entries in use in reseq[]

  // Queue to the decode thread
  pthread_t thread;
  bool running;                  // Decode thread started
  pthread_mutex_t qmutex;
  pthread_cond_t qcond;
  struct block *queue;
  struct block *qtail;
  int64_t qsamples;
  atomic_bool terminate;

  // Statistics; written by the input thread, read by the decode thread for the status line
  atomic_uint_fast64_t packets;
  atomic_uint_fast64_t drops;      // Packets never received
  atomic_uint_fast64_t dupes;      // Duplicate or too late
  atomic_uint_fast64_t filled;     // Zero samples fed in place of missing ones
  atomic_uint_fast64_t resyncs;    // Timestamp discontinuities not filled
  atomic_uint_fast64_t overruns;   // Blocks dropped because the decoder fell behind
  atomic_uint_fast64_t unusable;   // Packets of unknown or unsupported format
  atomic_uint_fast64_t nonfinite;  // NaN or infinite I or Q values, fed as zero

  // The program's own; nothing in iqinput.c looks at these
  struct sockaddr_storage radio;   // radiod's command address, from the status
  _Atomic(struct site *) site;     // the trunked site the channel belongs to
};

// What the program wants. Set before iq_open(), and left alone from then on
struct iq_input {
  char const *input[IQ_MAX_MCAST]; // Input group names: iq_add_input()
  int ninputs;
  char const *source;              // Source specific multicast, if used
  uint32_t ssrc;                   // Decode only this SSRC; 0 for all
  int64_t timeout;                 // Seconds without data before a channel is closed
  int64_t scan_interval;           // ns between looks through the sessions, at most a second

  // One channel's decode thread, started with its struct session at its first usable data packet. It
  // takes blocks with iq_next_block() until there are no more, frees each, and returns
  void *(*decode)(void *);
  // The rest are called on the input thread, and may be NULL
  void (*status)(struct session *sp);  // a status packet has been read into sp->chan and sp->frontend
  void (*scan)(int64_t now);           // before each look through the sessions
  char const *(*expired)(struct session const *sp,int64_t now); // why to close a session early, or NULL
  void (*started)(struct session *sp); // its decode thread has been started
  void (*stopped)(struct session *sp); // and has ended
};

extern struct iq_input Iq_input;
extern struct session *Sessions;              // input thread only
extern pthread_mutex_t Output_mutex;          // One line at a time on stdout
extern volatile sig_atomic_t Terminate;       // set by a signal: iq_input_loop() returns within a second
extern volatile sig_atomic_t Signal;          // and which it was

int iq_add_input(char const *name);           // -1 (and says so) if there are too many
void iq_open(void);                           // join the groups; exits if it can't
void iq_catch_signals(void);                  // SIGINT, SIGQUIT, SIGTERM: Terminate; SIGUSR1, SIGUSR2: Verbose
void iq_input_loop(void);                     // read everything until Terminate
void iq_close_sessions(char const *reason);   // let every decode thread finish, and forget the channels

struct block *iq_next_block(struct session *sp); // decode thread: the next, waiting for it; NULL: no more
int iq_sample_size(enum encoding encoding);   // bytes for one of I or Q; 0 if it can't be decoded
bool same_socket(struct sockaddr_storage const *a,struct sockaddr_storage const *b); // address and port

// Logging: one line per event on standard output. 'when' is in ns since the GPS epoch; 0 means now
void log_event(uint32_t ssrc,double frequency,int64_t when,char const *fmt,va_list ap);
void session_event(struct session const *sp,int64_t when,char const *fmt,...) __attribute__((format(printf,3,4)));

#endif
