// NXDN (TS 1-A) receiver for one carrier: complex baseband in, frames out, at 4800 or 9600 bps.
// The 4FSK front end (level control, frequency correction, receive lowpass, FM discriminator, the
// specified receive filter) joined to the framer (nxdnframe.h), which reads each frame's timing,
// level and carrier from its own symbols. nxdnrx.c has the theory of operation
// Copyright 2026, Matthew Kaufman, KA6SQG
#ifndef _NXDNRX_H
#define _NXDNRX_H 1

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

#include "nxdnframe.h"

// The input is at four samples a symbol: 19,200 Hz at 9600 bps, 9,600 Hz at 4800 bps
static inline double nxdn_rx_samprate(int rate){ return rate == 4800 ? 9600.0 : 19200.0; }
static inline double nxdn_symbol_rate(int rate){ return rate == 4800 ? 2400.0 : 4800.0; }
// The outer symbols' deviation, Hz (1-A 3.3)
static inline float nxdn_outer_deviation(int rate){ return rate == 4800 ? 1050.0f : 2400.0f; }

#define NXDN_RX_AFC_HOLD_SECONDS 30.0 // the frequency estimate held after the frame lock is lost

struct nxdn_rx_config {
  int rate;                 // 4800 or 9600 bps
  float rxfilter_cutoff;    // Hz, the receive lowpass ahead of the discriminator
  int rxfilter_taps;        // odd
  float rxfilter_rolloff;
  double matched_span;      // symbols each side of the receive filter's centre
  float sync_threshold;     // 0: NXDN_SYNC_THRESHOLD
  double afc_hold_seconds;  // 0: none, the frequency loop widens as soon as the lock is lost
};
// Every field to its default for the rate
void nxdn_rx_config_defaults(struct nxdn_rx_config *config,int rate);

struct nxdn_rx_status {
  bool frame_locked;
  bool afc_held;            // the frequency estimate is frozen after a loss of lock
  bool decision_directed;   // in frame, the correction moves by the frames' readings alone
  float afc_offset;         // Hz: the carrier's offset from the stream's centre as the receiver has it
  uint64_t samples;         // taken
  uint64_t nonfinite;       // input samples that were NaN or infinite, taken as 0
  struct nxdn_framer_counters framer;
};

// Frame sync acquired (true) or lost (false), after the block in which it changed
typedef void (*nxdn_rx_lock_handler)(void *arg,bool locked);
// Each frame as the framer read it, as it is read
typedef void (*nxdn_rx_frame_handler)(void *arg,struct nxdn_received const *r);
// The frequency correction (Hz) for the next block, when something upstream applies it
typedef void (*nxdn_rx_correction_handler)(void *arg,float offset);

struct nxdn_rx;
struct nxdn_rx *create_nxdn_rx(struct nxdn_rx_config const *config); // NULL: bad config, or no memory
void delete_nxdn_rx(struct nxdn_rx *rx);

// Set before the first sample; all run on the thread that feeds the samples
void nxdn_rx_set_frame_handler(struct nxdn_rx *rx,nxdn_rx_frame_handler handler,void *arg);
void nxdn_rx_set_lock_handler(struct nxdn_rx *rx,nxdn_rx_lock_handler handler,void *arg);
// Unset (the default), the receiver shifts each block by its frequency correction itself. Set, it
// calls the handler after each block with the correction for the next block and expects the samples
// to arrive already shifted by it; either way a correction applies from the block after the one it
// was decided on
void nxdn_rx_set_correction_handler(struct nxdn_rx *rx,nxdn_rx_correction_handler handler,void *arg);

// 'count' samples at nxdn_rx_samprate(), any block size; frames come out of this call
void nxdn_rx_samples(struct nxdn_rx *rx,float complex const *iq,int count);
// Samples were lost between the last block and the next (a gap in the stream): the frame lock is
// dropped and found anew (nxdn_framer_restart()), and a lock handler is told now. The frequency
// estimate is held as after any loss of lock. On the thread that feeds the samples
void nxdn_rx_restart(struct nxdn_rx *rx);
// A known carrier offset (Hz), e.g. a control channel's; taken at the next block. Any thread
void nxdn_rx_seed_frequency(struct nxdn_rx *rx,float offset);

int nxdn_rx_rate(struct nxdn_rx const *rx);
bool nxdn_rx_locked(struct nxdn_rx const *rx);            // any thread
float nxdn_rx_frequency_offset(struct nxdn_rx const *rx); // Hz, after the last block; any thread
double nxdn_rx_signal_time(struct nxdn_rx const *rx);     // seconds of signal taken
void nxdn_rx_get_status(struct nxdn_rx const *rx,struct nxdn_rx_status *status);

#endif
