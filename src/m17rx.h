// M17 receiver for one carrier: complex baseband in, frames out. The 4FSK front end (level control,
// frequency correction, receive lowpass, FM discriminator, root raised cosine receive filter) joined to
// the framer (m17frame.h), which reads each frame's timing, level and carrier from its own symbols.
// m17rx.c has the theory of operation
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (M17)
// Adapted from nxdnrx.h (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later)
#ifndef _M17RX_H
#define _M17RX_H 1

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

#include "m17frame.h"

// The input is at four samples a symbol
#define M17_RX_SAMPRATE 19200
#define M17_SYMBOL_RATE 4800.0
#define M17_OUTER_DEVIATION 2400.0f   // Hz, of the +3 and -3 symbols
#define M17_RX_AFC_HOLD_SECONDS 30.0  // the frequency estimate held after the frame lock is lost

struct m17_rx_config {
  float rxfilter_cutoff;    // Hz, the receive lowpass ahead of the discriminator
  int rxfilter_taps;        // odd
  float rxfilter_rolloff;
  double matched_span;      // symbols each side of the receive filter's centre
  float sync_threshold;     // 0: M17_SYNC_THRESHOLD
  double afc_hold_seconds;  // 0: none, the frequency loop widens as soon as the lock is lost
};
void m17_rx_config_defaults(struct m17_rx_config *config);

struct m17_rx_status {
  bool frame_locked;
  bool afc_held;            // the frequency estimate is frozen after a loss of lock
  bool decision_directed;   // in frame, the correction moves by the frames' readings alone
  float afc_offset;         // Hz: the carrier's offset from the stream's centre as the receiver has it
  uint64_t samples;         // taken
  uint64_t nonfinite;       // input samples that were NaN or infinite, taken as 0
  struct m17_framer_counters framer;
};

// Frame sync acquired (true) or lost (false), as it changes: in order with the frames, before a lock's
// first frame and after its last
typedef void (*m17_rx_lock_handler)(void *arg,bool locked);
// Each frame as the framer read it, as it is read
typedef void (*m17_rx_frame_handler)(void *arg,struct m17_received const *r);

struct m17_rx;
struct m17_rx *create_m17_rx(struct m17_rx_config const *config); // NULL: bad config, or no memory
void delete_m17_rx(struct m17_rx *rx);
// Set before the first sample; both run on the thread that feeds the samples
void m17_rx_set_frame_handler(struct m17_rx *rx,m17_rx_frame_handler handler,void *arg);
void m17_rx_set_lock_handler(struct m17_rx *rx,m17_rx_lock_handler handler,void *arg);
// 'count' samples at M17_RX_SAMPRATE, any block size; frames come out of this call
void m17_rx_samples(struct m17_rx *rx,float complex const *iq,int count);
// Samples were lost between the last block and the next (a gap in the stream): the frame lock is
// dropped and found anew (m17_framer_restart()), and a lock handler is told now. The frequency
// estimate is held as after any loss of lock
void m17_rx_restart(struct m17_rx *rx);
bool m17_rx_locked(struct m17_rx const *rx);            // any thread
float m17_rx_frequency_offset(struct m17_rx const *rx); // Hz, after the last block; any thread
double m17_rx_signal_time(struct m17_rx const *rx);     // seconds of signal taken
void m17_rx_get_status(struct m17_rx const *rx,struct m17_rx_status *status);

#endif
