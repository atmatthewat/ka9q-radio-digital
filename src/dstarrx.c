// D-STAR receiver for one carrier: the GMSK front end and the framer (see dstarrx.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (D-STAR)
// The chain is dmrrx.c's and nxdnrx.c's (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later),
// with D-STAR's numbers and a slicer of two levels
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "digital.h"
#include "dstarrx.h"

// Theory of operation
//
// The chain, per block of samples:
//   level control (unity RMS) -> frequency correction -> receive lowpass
//   -> FM discriminator, arg(x[n] conj(x[n-1])), radians per sample
//   -> the receive filter on the frequency (a root raised cosine)
//   -> x the timing input gain -> symbol timing (Gardner detector, 32-arm interpolator, PI loop)
//   -> / the timing input gain, x units per radian -> the framer, one symbol at a time
// The level control, frequency loop, receive filters and symbol timing are dsync.c's.
//
// The detector. D-STAR is GMSK, BT 0.5, at 4800 bit/s with a modulation index of 0.5: the frequency
// swings +-1200 Hz, the framer's unit, shaped by a Gaussian. A root raised cosine after the
// discriminator (alpha 0.2, about 2.9 kHz) passes the bits and leaves out the noise above them; it
// was the best of those tried on a live capture with noise added, when this decoder was first written
// in C++ by the same author (Chris Hanson) for the digital branch of ka9q-radio
// (contrib/digital-voice/dstar_rx.cpp, GPL-3.0-or-later). The Gaussian's intersymbol interference stays: a
// lone bit between two of the other sign reads short of the full deviation, which the framer's slicer
// at zero does not mind. The receive lowpass ahead of the discriminator is dmrrx.c's, at 4500 Hz.
//
// Levels. Gardner's error is a product of two samples, clipped by the loop, so the loop's gain goes
// with the square of the level: the timing input gain (1.1) puts D-STAR's +-0.39 radians a sample
// near DMR's outer symbols times its own gain, where the loop's constants were set.
//
// The frequency loop and the lock. Without a frame lock the block estimate (the spectrum's centroid)
// moves with a 10 Hz corner; in one, 1 Hz. What is left after the discriminator is a constant, which
// the framer's slicer takes off as DC. After a loss of lock the estimate is held for
// DSTAR_RX_AFC_HOLD_SECONDS, and the timing loop widens to its acquiring bandwidth.

static float const Level_time_constant = 1.0f / (0.0005f * 19200.0f); // seconds: alpha 0.0005 at 19,200 Hz
static float const Afc_acquire_corner = 10.0f; // Hz
static float const Afc_track_corner = 1.0f;    // Hz
static int const Interpolator_arms = 32;
static int const Interpolator_digits = 6;
static float const Loop_damping = 1.0f;
static float const Loop_error_gain = 0.42f;
static float const Rate_limit = 0.0003f;       // the symbol rate within +-300 ppm

struct dstar_rx {
  struct dstar_rx_config config;
  float units_per_radian;
  struct level level;
  struct freqtrack ft;
  struct rotator rotator;
  struct rxfilter rxfilter;
  struct realfilter matched;
  struct symsync sync;
  float complex discriminator_previous;
  struct dstar_framer *framer;
  bool frame_locked;
  bool was_locked;
  bool afc_held;
  uint64_t afc_hold_start;     // samples at the loss
  uint64_t afc_hold_samples;
  uint64_t blocks,samples,nonfinite;
  double chain_delay;          // seconds from a sample in to its symbol out
  double block_start;          // seconds of signal at this block's first sample
  int block_symbols;           // symbols out of this block so far
  float *frequency;
  float complex *block;
  int capacity;

  dstar_rx_frame_handler frame_handler;
  void *frame_arg;
  dstar_rx_lock_handler lock_handler;
  void *lock_arg;
};

void dstar_rx_config_defaults(struct dstar_rx_config *c){
  assert(c != NULL);
  memset(c,0,sizeof *c);
  c->rxfilter_cutoff = 4500.0f;
  c->rxfilter_taps = 31;
  c->rxfilter_rolloff = 0.4f;
  c->matched_alpha = 0.2f;
  c->matched_span = 8;
  c->acquire_bandwidth = 0.5f;
  c->track_bandwidth = 0.016f;
  c->timing_input_gain = 1.1f;
  c->afc_hold_seconds = DSTAR_RX_AFC_HOLD_SECONDS;
}

static void update_afc_corner(struct dstar_rx *rx){
  float corner = Afc_acquire_corner;
  if(rx->frame_locked)
    corner = Afc_track_corner;
  else if(rx->afc_held)
    corner = 0.0f;
  set_freqtrack_corner(&rx->ft,corner);
}
static void update_lock_state(struct dstar_rx *rx){
  if(rx->frame_locked == rx->was_locked)
    return;
  rx->was_locked = rx->frame_locked;
  if(rx->lock_handler != NULL)
    rx->lock_handler(rx->lock_arg,rx->frame_locked);
}

// ---------------- the framer's view of the receiver ----------------

static void on_frame(void *arg,struct dstar_received const *r){
  struct dstar_rx *rx = arg;
  if(rx->frame_handler == NULL)
    return;
  struct dstar_received c = *r;
  c.carrier = rx->ft.estimate + r->carrier * DSTAR_DEVIATION; // the receiver's and the slicer's
  rx->frame_handler(rx->frame_arg,&c);
}
static void on_lock(void *arg,bool locked){
  struct dstar_rx *rx = arg;
  rx->frame_locked = locked;
  if(locked)
    rx->afc_held = false;
  else {
    rx->afc_held = rx->afc_hold_samples > 0;
    rx->afc_hold_start = rx->samples;
  }
  lock_symsync(&rx->sync,locked);
  update_afc_corner(rx);
  update_lock_state(rx); // now, in order with the frames: a lock found and lost in one block is both
}

// ---------------- the front end ----------------

struct dstar_rx *create_dstar_rx(struct dstar_rx_config const *config){
  assert(config != NULL);
  if(config->rxfilter_taps < 1 || !(config->matched_span > 0) || !(config->matched_alpha > 0)
     || !(config->timing_input_gain > 0) || config->afc_hold_seconds < 0)
    return NULL;
  struct dstar_rx *rx = calloc(1,sizeof *rx);
  if(rx == NULL)
    return NULL;
  rx->config = *config;
  double const samprate = DSTAR_RX_SAMPRATE;
  rx->units_per_radian = (float)(samprate / (2.0 * M_PI)) / DSTAR_DEVIATION;
  rx->afc_hold_samples = (uint64_t)llrint(config->afc_hold_seconds * samprate);
  rx->discriminator_previous = 1;
  // The receive lowpass's and filter's delays, the discriminator's half sample and the interpolator's
  rx->chain_delay = (config->rxfilter_taps / 2 + config->matched_span * samprate / DSTAR_SYMBOL_RATE + 0.5
                     + SYMSYNC_TAPS / 2) / samprate;

  init_level(&rx->level,samprate,Level_time_constant);
  init_freqtrack(&rx->ft,samprate,Afc_acquire_corner); // wide until frame sync
  init_rotator(&rx->rotator);
  bool ok = init_rxfilter(&rx->rxfilter,samprate,config->rxfilter_cutoff,config->rxfilter_taps,config->rxfilter_rolloff) == 0;
  ok = ok && init_rrc_realfilter(&rx->matched,samprate,DSTAR_SYMBOL_RATE,config->matched_alpha,config->matched_span) == 0;
  ok = ok && init_symsync(&rx->sync,samprate,DSTAR_SYMBOL_RATE,Interpolator_arms,config->acquire_bandwidth,
                          config->track_bandwidth,Loop_damping,Loop_error_gain,Rate_limit) == 0;
  ok = ok && set_symsync_digits(&rx->sync,Interpolator_digits) == 0;
  rx->framer = ok ? create_dstar_framer(on_frame,on_lock,rx) : NULL;
  if(rx->framer == NULL){
    delete_dstar_rx(rx);
    return NULL;
  }
  return rx;
}
void delete_dstar_rx(struct dstar_rx *rx){
  if(rx == NULL)
    return;
  delete_dstar_framer(rx->framer);
  free_rxfilter(&rx->rxfilter);
  free_realfilter(&rx->matched);
  free_symsync(&rx->sync);
  free(rx->frequency);
  free(rx->block);
  free(rx);
}

void dstar_rx_set_frame_handler(struct dstar_rx *rx,dstar_rx_frame_handler handler,void *arg){
  rx->frame_handler = handler;
  rx->frame_arg = arg;
}
void dstar_rx_set_lock_handler(struct dstar_rx *rx,dstar_rx_lock_handler handler,void *arg){
  rx->lock_handler = handler;
  rx->lock_arg = arg;
}
void dstar_rx_restart(struct dstar_rx *rx){
  dstar_framer_restart(rx->framer);
  update_lock_state(rx);
}
bool dstar_rx_locked(struct dstar_rx const *rx){
  return rx->frame_locked;
}
double dstar_rx_signal_time(struct dstar_rx const *rx){
  return (double)rx->samples / DSTAR_RX_SAMPRATE;
}
void dstar_rx_get_status(struct dstar_rx const *rx,struct dstar_rx_status *st){
  memset(st,0,sizeof *st);
  st->frame_locked = rx->frame_locked;
  st->afc_held = rx->afc_held;
  st->afc_offset = rx->ft.estimate + dstar_framer_carrier(rx->framer) * DSTAR_DEVIATION;
  st->samples = rx->samples;
  st->nonfinite = rx->nonfinite;
  st->framer = dstar_framer_counters(rx->framer);
}

// The FM discriminator: the phase advance from the previous sample, radians
static float discriminate(struct dstar_rx *rx,float complex x){
  float complex const product = x * conjf(rx->discriminator_previous);
  rx->discriminator_previous = x;
  return atan2f(cimagf(product),crealf(product));
}

static void on_output(void *arg,float complex y,bool is_symbol){
  struct dstar_rx *rx = arg;
  if(!is_symbol)
    return;
  double const time = rx->block_start + (double)rx->block_symbols++ / DSTAR_SYMBOL_RATE - rx->chain_delay;
  dstar_framer_symbol(rx->framer,crealf(y) / rx->config.timing_input_gain * rx->units_per_radian,time);
}

void dstar_rx_samples(struct dstar_rx *rx,float complex const *iq,int n){
  if(n <= 0)
    return;
  if(n > rx->capacity){
    float complex *block = realloc(rx->block,(size_t)n * sizeof *block);
    if(block == NULL)
      return; // no memory: the block is lost
    rx->block = block;
    float *frequency = realloc(rx->frequency,(size_t)n * sizeof *frequency);
    if(frequency == NULL)
      return;
    rx->frequency = frequency;
    rx->capacity = n;
  }
  float complex * const block = rx->block;
  for(int i=0; i < n; i++){
    if(isfinite(crealf(iq[i])) && isfinite(cimagf(iq[i])))
      block[i] = iq[i];
    else {
      block[i] = 0;
      rx->nonfinite++;
    }
  }
  if(rx->blocks++ == 0)
    prime_level(&rx->level,block,n); // from 1 it takes a while to reach a weak signal's level
  rx->block_start = (double)rx->samples / DSTAR_RX_SAMPRATE;
  rx->block_symbols = 0;
  rx->samples += (uint64_t)n;
  run_level(&rx->level,block,n);

  set_rotator(&rx->rotator,DSTAR_RX_SAMPRATE,-(double)rx->ft.applied);
  run_rotator(&rx->rotator,block,n);
  measure_freqtrack(&rx->ft,block,n);
  run_rxfilter_parts(&rx->rxfilter,block,n);
  update_freqtrack_block(&rx->ft,block,n);

  for(int i=0; i < n; i++)
    rx->frequency[i] = rx->config.timing_input_gain * realfilter_sample(&rx->matched,discriminate(rx,block[i]));
  run_symsync_real(&rx->sync,rx->frequency,n,on_output,rx);
  if(rx->afc_held && rx->samples - rx->afc_hold_start >= rx->afc_hold_samples){
    rx->afc_held = false;
    update_afc_corner(rx);
  }
  update_lock_state(rx);
}
