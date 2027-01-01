// YSF receiver for one carrier: complex baseband in, frames out. The C4FM front end (level control,
// frequency correction, receive lowpass, FM discriminator, receive filter) joined to the framer
// (ysfframe.h), which reads each frame's timing, level and carrier from its own symbols. The
// receiver of nxdnrx.c at YSF's one rate; ysfrx.c has what differs
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (YSF)
// Adapted from nxdnrx.h (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later)
#ifndef _YSFRX_H
#define _YSFRX_H 1

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

#include "ysfframe.h"

enum {
  YSF_RX_SAMPRATE = 19200,      // four samples a symbol
  YSF_SYMBOL_RATE = 4800,
};
#define YSF_OUTER_DEVIATION 2700.0f // Hz, the outer symbols' (the spec's Table 3-1; a DM32UV reads 2670)
#define YSF_RX_AFC_HOLD_SECONDS 30.0 // the frequency estimate held after the frame lock is lost

struct ysf_rx_config {
  float rxfilter_cutoff;    // Hz, the receive lowpass ahead of the discriminator
  int rxfilter_taps;        // odd
  float rxfilter_rolloff;
  double matched_span;      // symbols each side of the receive filter's centre
  float sync_threshold;     // 0: YSF_SYNC_THRESHOLD
  double afc_hold_seconds;  // 0: none, the frequency loop widens as soon as the lock is lost
};
void ysf_rx_config_defaults(struct ysf_rx_config *config);

struct ysf_rx_status {
  bool frame_locked;
  bool afc_held;            // the frequency estimate is frozen after a loss of lock
  bool decision_directed;   // in frame, the correction moves by the frames' readings alone
  float afc_offset;         // Hz: the carrier's offset from the stream's centre as the receiver has it
  uint64_t samples;         // taken
  uint64_t nonfinite;       // input samples that were NaN or infinite, taken as 0
  struct ysf_framer_counters framer;
};

typedef void (*ysf_rx_lock_handler)(void *arg,bool locked);
typedef void (*ysf_rx_frame_handler)(void *arg,struct ysf_received const *r);

struct ysf_rx;
struct ysf_rx *create_ysf_rx(struct ysf_rx_config const *config); // NULL: bad config, or no memory
void delete_ysf_rx(struct ysf_rx *rx);
// Set before the first sample; both run on the thread that feeds the samples
void ysf_rx_set_frame_handler(struct ysf_rx *rx,ysf_rx_frame_handler handler,void *arg);
void ysf_rx_set_lock_handler(struct ysf_rx *rx,ysf_rx_lock_handler handler,void *arg);
// 'count' samples at YSF_RX_SAMPRATE, any block size; frames come out of this call
void ysf_rx_samples(struct ysf_rx *rx,float complex const *iq,int count);
// Samples were lost between the last block and the next: the frame lock is dropped and found anew,
// and a lock handler is told now
void ysf_rx_restart(struct ysf_rx *rx);
bool ysf_rx_locked(struct ysf_rx const *rx);
double ysf_rx_signal_time(struct ysf_rx const *rx);     // seconds of signal taken
void ysf_rx_get_status(struct ysf_rx const *rx,struct ysf_rx_status *status);

#endif
