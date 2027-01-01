// YSF receiver for one carrier: the C4FM front end and the framer (see ysfrx.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (YSF)
// The chain and its frequency loop are nxdnrx.c's (Matthew Kaufman, KA6SQG, this project,
// GPL-3.0-or-later), at YSF's rate and with its receive filter
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "digital.h"
#include "ysfrx.h"

// Theory of operation
//
// As nxdnrx.c, whose theory holds here but for the numbers and the receive filter:
//   level control (unity RMS) -> frequency correction -> receive lowpass
//   -> FM discriminator, arg(x[n] conj(x[n-1])), radians per sample
//   -> the receive filter on the frequency
//   -> x units per radian, + the correction the sample was made with -> the framer, one sample at a time
//
// The receive filter. YSF's C4FM is shaped by the root of a raised cosine, alpha 0.2, at each end
// (as MMDVM's modem filters it), so the receive filter is that root (init_rrc_realfilter()); NXDN's
// inverse sinc is not wanted. The receive lowpass is dmrrx.c's and nxdnrx.c's at 4800 symbols a
// second: 4500 Hz, rolloff 0.4. Swept with noise (ysf-rx noise), 4000 to 5500 Hz differ by a few
// per cent of frames at 6 to 8 dB Es/N0, 4000 the best and 5500 the worst, and not at all from 10 dB up.
//
// Units. The outer symbols are taken to deviate 2700 Hz (the spec's Table 3-1), so an inner one's
// 900 Hz is the framer's unit. A generated signal reads about 4 % low (the receive lowpass trims the
// widest swings, as in nxdnrx.c); a DM32UV's reads 2670 Hz. The framer fits each frame's level, a
// third to one and a half times this (narrow deviation is half), so it costs nothing in decoding.
//
// The frequency loop and the lock, as nxdnrx.c: a 10 Hz corner without a frame lock, 1 Hz in one
// until the framer reports the carrier a frame was read at; from then the correction moves by the
// framer's reports alone. After a loss of lock the estimate is held for YSF_RX_AFC_HOLD_SECONDS.

static float const Level_time_constant = 1.0f / (0.0005f * 19200.0f); // seconds: alpha 0.0005 at 19,200 Hz
static float const Afc_acquire_corner = 10.0f; // Hz
static float const Afc_track_corner = 1.0f;    // Hz
static float const Rrc_alpha = 0.2f;

struct ysf_rx {
  struct ysf_rx_config config;
  float hz_per_unit;
  float units_per_radian;
  int chain_delay;
  struct level level;
  struct freqtrack ft;
  struct rotator rotator;
  struct rxfilter rxfilter;
  struct realfilter matched;
  float complex discriminator_previous;
  struct ysf_framer *framer;
  bool frame_locked;
  bool was_locked;
  float block_correction,previous_block_correction;
  bool decision_directed;
  float pending_step;          // the framer's frequency steps, applied after the block
  bool afc_held;
  uint64_t afc_hold_start;     // framer samples at the loss
  uint64_t afc_hold_samples;
  uint64_t blocks,samples,nonfinite;
  float complex *block;
  int capacity;

  ysf_rx_frame_handler frame_handler;
  void *frame_arg;
  ysf_rx_lock_handler lock_handler;
  void *lock_arg;
};

void ysf_rx_config_defaults(struct ysf_rx_config *c){
  assert(c != NULL);
  memset(c,0,sizeof *c);
  c->rxfilter_cutoff = 4500.0f;
  c->rxfilter_taps = 31;
  c->rxfilter_rolloff = 0.4f;
  c->matched_span = 8;
  c->afc_hold_seconds = YSF_RX_AFC_HOLD_SECONDS;
}

static void update_afc_corner(struct ysf_rx *rx){
  float corner = Afc_acquire_corner;
  if(rx->frame_locked)
    corner = rx->decision_directed ? 0.0f : Afc_track_corner;
  else if(rx->afc_held)
    corner = 0.0f;
  set_freqtrack_corner(&rx->ft,corner);
}
static void update_lock_state(struct ysf_rx *rx){
  if(rx->frame_locked == rx->was_locked)
    return;
  rx->was_locked = rx->frame_locked;
  if(rx->lock_handler != NULL)
    rx->lock_handler(rx->lock_arg,rx->frame_locked);
}
static void release_afc_hold_if_due(struct ysf_rx *rx){
  if(!rx->afc_held || ysf_framer_samples(rx->framer) - rx->afc_hold_start < rx->afc_hold_samples)
    return;
  rx->afc_held = false;
  update_afc_corner(rx);
}
static void apply_pending_frequency_step(struct ysf_rx *rx){
  if(rx->pending_step == 0.0f)
    return;
  seed_freqtrack(&rx->ft,rx->ft.estimate + rx->pending_step);
  rx->pending_step = 0.0f;
  float complex const one = 0;
  update_freqtrack_block(&rx->ft,&one,1);
}

// ---------------- the framer's view of the receiver ----------------

static void on_frame(void *arg,struct ysf_received const *r){
  struct ysf_rx *rx = arg;
  if(rx->frame_handler != NULL)
    rx->frame_handler(rx->frame_arg,r);
}
static void on_lock(void *arg,bool locked){
  struct ysf_rx *rx = arg;
  rx->frame_locked = locked;
  rx->decision_directed = false;
  if(locked)
    rx->afc_held = false;
  else {
    rx->afc_held = rx->afc_hold_samples > 0;
    rx->afc_hold_start = ysf_framer_samples(rx->framer);
  }
  update_afc_corner(rx);
  update_lock_state(rx); // now, in order with the frames: a lock found and lost in one block is both
}
static void on_carrier(void *arg,float hz,float gain){
  struct ysf_rx *rx = arg;
  rx->pending_step += gain * (hz - (rx->ft.estimate + rx->pending_step));
  if(!rx->decision_directed){
    rx->decision_directed = true;
    update_afc_corner(rx);
  }
}

// ---------------- the front end ----------------

struct ysf_rx *create_ysf_rx(struct ysf_rx_config const *config){
  assert(config != NULL);
  if(config->rxfilter_taps < 1 || !(config->matched_span > 0) || config->afc_hold_seconds < 0)
    return NULL;
  struct ysf_rx *rx = calloc(1,sizeof *rx);
  if(rx == NULL)
    return NULL;
  rx->config = *config;
  double const samprate = YSF_RX_SAMPRATE;
  rx->hz_per_unit = YSF_OUTER_DEVIATION / 3.0f;
  rx->units_per_radian = (float)(samprate / (2.0 * M_PI)) / rx->hz_per_unit;
  rx->chain_delay = config->rxfilter_taps / 2 + (int)lrint(config->matched_span * YSF_SAMPLES_PER_SYMBOL);
  rx->afc_hold_samples = (uint64_t)llrint(config->afc_hold_seconds * samprate);
  rx->discriminator_previous = 1;

  init_level(&rx->level,samprate,Level_time_constant);
  init_freqtrack(&rx->ft,samprate,Afc_acquire_corner); // wide until frame sync
  init_rotator(&rx->rotator);
  bool ok = init_rxfilter(&rx->rxfilter,samprate,config->rxfilter_cutoff,config->rxfilter_taps,config->rxfilter_rolloff) == 0;
  ok = ok && init_rrc_realfilter(&rx->matched,samprate,YSF_SYMBOL_RATE,Rrc_alpha,config->matched_span) == 0;
  struct ysf_framer_config const fc = {
    .samprate = samprate,
    .hz_per_unit = rx->hz_per_unit,
    .delay = rx->chain_delay + 0.5, // and the discriminator's half sample: it reads between two samples
    .sync_threshold = config->sync_threshold,
  };
  struct ysf_framer_handlers const handlers = {
    .arg = rx,
    .frame = on_frame,
    .lock = on_lock,
    .carrier = on_carrier,
  };
  rx->framer = ok ? create_ysf_framer(&fc,&handlers) : NULL;
  if(rx->framer == NULL){
    delete_ysf_rx(rx);
    return NULL;
  }
  return rx;
}
void delete_ysf_rx(struct ysf_rx *rx){
  if(rx == NULL)
    return;
  delete_ysf_framer(rx->framer);
  free_rxfilter(&rx->rxfilter);
  free_realfilter(&rx->matched);
  free(rx->block);
  free(rx);
}

void ysf_rx_set_frame_handler(struct ysf_rx *rx,ysf_rx_frame_handler handler,void *arg){
  rx->frame_handler = handler;
  rx->frame_arg = arg;
}
void ysf_rx_set_lock_handler(struct ysf_rx *rx,ysf_rx_lock_handler handler,void *arg){
  rx->lock_handler = handler;
  rx->lock_arg = arg;
}
void ysf_rx_restart(struct ysf_rx *rx){
  ysf_framer_restart(rx->framer);
  update_lock_state(rx);
}
bool ysf_rx_locked(struct ysf_rx const *rx){
  return rx->frame_locked;
}
double ysf_rx_signal_time(struct ysf_rx const *rx){
  return (double)rx->samples / YSF_RX_SAMPRATE;
}
void ysf_rx_get_status(struct ysf_rx const *rx,struct ysf_rx_status *st){
  memset(st,0,sizeof *st);
  st->frame_locked = rx->frame_locked;
  st->afc_held = rx->afc_held;
  st->decision_directed = rx->decision_directed;
  st->afc_offset = rx->ft.estimate;
  st->samples = rx->samples;
  st->nonfinite = rx->nonfinite;
  st->framer = ysf_framer_counters(rx->framer);
}

// The FM discriminator: the phase advance from the previous sample, radians
static float discriminate(struct ysf_rx *rx,float complex x){
  float complex const product = x * conjf(rx->discriminator_previous);
  rx->discriminator_previous = x;
  return atan2f(cimagf(product),crealf(product));
}

void ysf_rx_samples(struct ysf_rx *rx,float complex const *iq,int n){
  if(n <= 0)
    return;
  if(n > rx->capacity){
    float complex *block = realloc(rx->block,(size_t)n * sizeof *block);
    if(block == NULL)
      return; // no memory: the block is lost
    rx->block = block;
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
  rx->samples += (uint64_t)n;
  run_level(&rx->level,block,n);

  rx->previous_block_correction = rx->block_correction;
  rx->block_correction = rx->ft.applied;
  set_rotator(&rx->rotator,YSF_RX_SAMPRATE,-(double)rx->ft.applied);
  run_rotator(&rx->rotator,block,n);
  measure_freqtrack(&rx->ft,block,n);
  run_rxfilter_parts(&rx->rxfilter,block,n);
  update_freqtrack_block(&rx->ft,block,n);

  for(int i=0; i < n; i++){
    float const frequency = realfilter_sample(&rx->matched,discriminate(rx,block[i]));
    float const correction = i < rx->chain_delay ? rx->previous_block_correction : rx->block_correction;
    ysf_framer_sample(rx->framer,frequency * rx->units_per_radian + correction / rx->hz_per_unit);
  }
  release_afc_hold_if_due(rx);
  apply_pending_frequency_step(rx);
  update_lock_state(rx);
}
