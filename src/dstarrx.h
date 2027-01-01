// D-STAR receiver for one carrier: complex baseband in, what the air carries out. The GMSK front end
// (level control, frequency correction, receive lowpass, FM discriminator, receive filter, symbol
// timing) joined to the framer (dstarframe.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (D-STAR)
// Adapted from nxdnrx.h (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later)
#ifndef _DSTARRX_H
#define _DSTARRX_H 1

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

#include "dstarframe.h"

enum {
  DSTAR_RX_SAMPRATE = 19200,      // four samples a symbol
};
#define DSTAR_DEVIATION 1200.0f   // Hz: GMSK at 4800 bit/s, modulation index 0.5
#define DSTAR_RX_AFC_HOLD_SECONDS 30.0 // the frequency estimate held after the frame lock is lost

struct dstar_rx_config {
  float rxfilter_cutoff;    // Hz, the receive lowpass ahead of the discriminator
  int rxfilter_taps;        // odd
  float rxfilter_rolloff;
  float matched_alpha;      // the receive filter after the discriminator: a root raised cosine
  double matched_span;      // symbols each side of its centre
  float acquire_bandwidth;  // the timing loop's natural frequency, radians a symbol, without a lock
  float track_bandwidth;    // ... in one
  float timing_input_gain;  // on the receive filter's output into the timing loop, > 0
  double afc_hold_seconds;  // 0: none, the frequency loop widens as soon as the lock is lost
};
void dstar_rx_config_defaults(struct dstar_rx_config *config);

struct dstar_rx_status {
  bool frame_locked;
  bool afc_held;            // the frequency estimate is frozen after a loss of lock
  float afc_offset;         // Hz: the carrier's offset from the stream's centre as the receiver has it
  uint64_t samples;         // taken
  uint64_t nonfinite;       // input samples that were NaN or infinite, taken as 0
  struct dstar_framer_counters framer;
};

typedef void (*dstar_rx_lock_handler)(void *arg,bool locked);
typedef void (*dstar_rx_frame_handler)(void *arg,struct dstar_received const *r);

struct dstar_rx;
struct dstar_rx *create_dstar_rx(struct dstar_rx_config const *config); // NULL: bad config, or no memory
void delete_dstar_rx(struct dstar_rx *rx);
// Set before the first sample; both run on the thread that feeds the samples
void dstar_rx_set_frame_handler(struct dstar_rx *rx,dstar_rx_frame_handler handler,void *arg);
void dstar_rx_set_lock_handler(struct dstar_rx *rx,dstar_rx_lock_handler handler,void *arg);
// 'count' samples at DSTAR_RX_SAMPRATE, any block size; frames come out of this call
void dstar_rx_samples(struct dstar_rx *rx,float complex const *iq,int count);
// Samples were lost between the last block and the next: the frame lock is dropped and found anew,
// and a lock handler is told now
void dstar_rx_restart(struct dstar_rx *rx);
bool dstar_rx_locked(struct dstar_rx const *rx);
double dstar_rx_signal_time(struct dstar_rx const *rx);     // seconds of signal taken
void dstar_rx_get_status(struct dstar_rx const *rx,struct dstar_rx_status *status);

#endif
