// NXDN receiver for one carrier: the 4FSK front end and the framer (see nxdnrx.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <assert.h>
#include <math.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#include "digital.h"
#include "nxdnrx.h"
#include "ka9q-math.h"

// Theory of operation
//
// The chain, per block of samples at four samples a symbol:
//   level control (unity RMS) -> frequency correction -> receive lowpass
//   -> FM discriminator, arg(x[n] conj(x[n-1])), radians per sample
//   -> the specified receive filter on the frequency (1-A 3.5)
//   -> x units per radian, + the correction the sample was made with -> the framer, one sample at a time
// The level control, frequency loop and filters are dsync.c's, put together as dmrrx.c puts them; the
// framer (nxdnframe.c) reads each frame's timing, level and carrier from its own symbols, so unlike
// dmrrx.c there is no symbol timing loop and no slicer here.
//
// The detector. NXDN shapes the frequency of its 4FSK (1-A 3.4: the root of a raised cosine, alpha 0.2,
// times a sinc), so the receive filter belongs after an FM discriminator, on the frequency itself.
// 1-A 3.5 specifies it: the root raised cosine times an inverse sinc, so that the two together are a
// raised cosine with no intersymbol interference at the symbol instants. init_rrc_isinc_realfilter()
// makes it from that spectrum. Its taps sum to one, so a held frequency passes as itself.
//
// The receive lowpass ahead of the discriminator matters more than the receive filter: noise beyond
// the signal's band turns into clicks in the discriminator. At 9600 bps it is dmrrx.c's 4500 Hz, at
// 4800 bps 2000 Hz, both rolloff 0.4. Swept with noise (nxdn-test): 2000 Hz at 4800 bps passes
// about 13% more control channel frames than 2400 Hz at 8 dB Es/N0 and 2% more at 10 dB, and still
// acquires a carrier 2500 Hz off; at 9600 bps 4000 Hz would gain a little at 8 dB only, so the
// cutoff stays where it matches the DMR receiver.
//
// Units. The discriminator gives radians per sample; times samprate / 2 pi that is Hz, and over an
// inner symbol's nominal deviation (800 Hz at 9600 bps, 350 at 4800) the four symbols are +-1 and +-3.
// The frequency correction applied ahead of the discriminator is added back, so the framer sees the
// carrier on the stream's own scale and the correction's steps do not show in it. The correction a
// sample had is its block's, or the block before's for the first chain-delay samples of a block (the
// receive lowpass's half and the receive filter's half lie between the correction and the framer). The
// discriminator adds half a sample more to the delay a frame's time is reckoned with: its phase step
// is the frequency between two samples.
//
// The outer deviation a frame reports reads about 5 % low on generated signals (4.6 % at 9600 bps,
// 5.6 % at 4800 with its narrower lowpass): the receive lowpass
// trims the widest swings (dmrrx.c's Level_correction is the same effect). The framer fits each
// frame's level, so this costs nothing in decoding.
//
// The frequency loop and the lock, as dmrrx.c. Without a frame lock the block estimate (freqtrack)
// at a 10 Hz corner; in a frame at 1 Hz, until the framer reports the carrier it read from a frame:
// from then the block estimate is frozen and the correction moves by the framer's reports alone (all
// of the way at a lock, 0.3 of it at each frame after). The block estimate reads the centroid of the
// spectrum, and a frame's mean symbol is not zero. After a loss of lock the estimate is held for
// NXDN_RX_AFC_HOLD_SECONDS, then the corner widens again: a repeater comes back on the frequency it
// left, and a sync word correlates through an offset of a few hundred Hz. The receiver never declares
// lock itself and never gates on signal level.
//
// Input that is not finite (NaN, infinity: a corrupt file) would latch the level control and through
// it everything after; such samples are taken as 0 and counted.

static float const Level_time_constant = 1.0f / (0.0005f * 19200.0f); // seconds: alpha 0.0005 at 19,200 Hz
static float const Afc_acquire_corner = 10.0f; // Hz
static float const Afc_track_corner = 1.0f;    // Hz
static float const Rrc_alpha = 0.2f;

struct nxdn_rx {
  struct nxdn_rx_config config;
  double samprate;
  float hz_per_unit;
  float units_per_radian;
  int chain_delay;
  struct level level;
  struct freqtrack ft;
  struct rotator rotator;
  struct rxfilter rxfilter;
  struct realfilter matched;
  float complex discriminator_previous;
  struct nxdn_framer *framer;
  atomic_bool frame_locked;
  bool was_locked;
  float block_correction,previous_block_correction;
  bool decision_directed;
  float pending_step;          // the framer's frequency steps, applied after the block
  bool afc_held;
  uint64_t afc_hold_start;     // framer samples at the loss
  uint64_t afc_hold_samples;
  _Atomic float pending_seed;  // NAN: none
  _Atomic float afc_offset;
  uint64_t blocks,samples,nonfinite;
  float complex *block;
  int capacity;

  nxdn_rx_frame_handler frame_handler;
  void *frame_arg;
  nxdn_rx_lock_handler lock_handler;
  void *lock_arg;
  nxdn_rx_correction_handler correction_handler;
  void *correction_arg;
};

void nxdn_rx_config_defaults(struct nxdn_rx_config *c,int rate){
  assert(c != NULL);
  memset(c,0,sizeof *c);
  c->rate = rate == 4800 ? 4800 : 9600;
  c->rxfilter_cutoff = c->rate == 4800 ? 2000.0f : 4500.0f;
  c->rxfilter_taps = c->rate == 4800 ? 23 : 31;
  c->rxfilter_rolloff = 0.4f;
  c->matched_span = 8;
  c->afc_hold_seconds = NXDN_RX_AFC_HOLD_SECONDS;
}

// The frequency loop's corner: 0 (the estimate does not move) while the correction is the framer's
// and during the hold after a loss of lock
static void update_afc_corner(struct nxdn_rx *rx){
  float corner = Afc_acquire_corner;
  if(atomic_load_explicit(&rx->frame_locked,memory_order_relaxed))
    corner = rx->decision_directed ? 0.0f : Afc_track_corner;
  else if(rx->afc_held)
    corner = 0.0f;
  set_freqtrack_corner(&rx->ft,corner);
}
static void update_lock_state(struct nxdn_rx *rx){
  bool const now = atomic_load_explicit(&rx->frame_locked,memory_order_relaxed);
  if(now == rx->was_locked)
    return;
  rx->was_locked = now;
  if(rx->lock_handler != NULL)
    rx->lock_handler(rx->lock_arg,now);
}
static void release_afc_hold_if_due(struct nxdn_rx *rx){
  if(!rx->afc_held || nxdn_framer_samples(rx->framer) - rx->afc_hold_start < rx->afc_hold_samples)
    return;
  rx->afc_held = false;
  update_afc_corner(rx);
}
// After the block the framer's frequency steps become the estimate, the correction from the next
// block on (a seeded estimate is taken as the correction at the next update; a block of one sample
// carries no measurement)
static void apply_pending_frequency_step(struct nxdn_rx *rx){
  if(rx->pending_step == 0.0f)
    return;
  seed_freqtrack(&rx->ft,rx->ft.estimate + rx->pending_step);
  rx->pending_step = 0.0f;
  float complex const one = 0;
  update_freqtrack_block(&rx->ft,&one,1);
}

// ---------------- the framer's view of the receiver ----------------

static void on_frame(void *arg,struct nxdn_received const *r){
  struct nxdn_rx *rx = arg;
  if(rx->frame_handler != NULL)
    rx->frame_handler(rx->frame_arg,r);
}
static void on_lock(void *arg,bool locked){
  struct nxdn_rx *rx = arg;
  atomic_store_explicit(&rx->frame_locked,locked,memory_order_relaxed);
  rx->decision_directed = false;
  if(locked)
    rx->afc_held = false;
  else {
    rx->afc_held = rx->afc_hold_samples > 0;
    rx->afc_hold_start = nxdn_framer_samples(rx->framer);
  }
  update_afc_corner(rx);
}
static void on_carrier(void *arg,float hz,float gain){
  struct nxdn_rx *rx = arg;
  rx->pending_step += gain * (hz - (rx->ft.estimate + rx->pending_step));
  if(!rx->decision_directed){
    rx->decision_directed = true;
    update_afc_corner(rx);
  }
}

// ---------------- the front end ----------------

struct nxdn_rx *create_nxdn_rx(struct nxdn_rx_config const *config){
  assert(config != NULL);
  if((config->rate != 4800 && config->rate != 9600) || config->rxfilter_taps < 1 || !(config->matched_span > 0)
     || config->afc_hold_seconds < 0)
    return NULL;
  struct nxdn_rx *rx = calloc(1,sizeof *rx);
  if(rx == NULL)
    return NULL;
  rx->config = *config;
  rx->samprate = nxdn_rx_samprate(config->rate);
  double const symrate = nxdn_symbol_rate(config->rate);
  rx->hz_per_unit = nxdn_outer_deviation(config->rate) / 3.0f;
  rx->units_per_radian = (float)(rx->samprate / (2.0 * M_PI)) / rx->hz_per_unit;
  rx->chain_delay = config->rxfilter_taps / 2 + (int)lrint(config->matched_span * NXDN_SAMPLES_PER_SYMBOL);
  rx->afc_hold_samples = (uint64_t)llrint(config->afc_hold_seconds * rx->samprate);
  rx->discriminator_previous = 1;
  atomic_init(&rx->frame_locked,false);
  atomic_init(&rx->pending_seed,NAN);
  atomic_init(&rx->afc_offset,0.0f);

  init_level(&rx->level,rx->samprate,Level_time_constant);
  init_freqtrack(&rx->ft,rx->samprate,Afc_acquire_corner); // wide until frame sync
  init_rotator(&rx->rotator);
  bool ok = init_rxfilter(&rx->rxfilter,rx->samprate,config->rxfilter_cutoff,config->rxfilter_taps,config->rxfilter_rolloff) == 0;
  ok = ok && init_rrc_isinc_realfilter(&rx->matched,rx->samprate,symrate,Rrc_alpha,config->matched_span) == 0;
  struct nxdn_framer_config const fc = {
    .samprate = rx->samprate,
    .hz_per_unit = rx->hz_per_unit,
    .delay = rx->chain_delay + 0.5, // and the discriminator's half sample: it reads between two samples
    .sync_threshold = config->sync_threshold,
  };
  struct nxdn_framer_handlers const handlers = {
    .arg = rx,
    .frame = on_frame,
    .lock = on_lock,
    .carrier = on_carrier,
  };
  rx->framer = ok ? create_nxdn_framer(&fc,&handlers) : NULL;
  if(rx->framer == NULL){
    delete_nxdn_rx(rx);
    return NULL;
  }
  return rx;
}
void delete_nxdn_rx(struct nxdn_rx *rx){
  if(rx == NULL)
    return;
  delete_nxdn_framer(rx->framer);
  free_rxfilter(&rx->rxfilter);
  free_realfilter(&rx->matched);
  free(rx->block);
  free(rx);
}

void nxdn_rx_set_frame_handler(struct nxdn_rx *rx,nxdn_rx_frame_handler handler,void *arg){
  rx->frame_handler = handler;
  rx->frame_arg = arg;
}
void nxdn_rx_restart(struct nxdn_rx *rx){
  nxdn_framer_restart(rx->framer);
  update_lock_state(rx);
}
void nxdn_rx_set_lock_handler(struct nxdn_rx *rx,nxdn_rx_lock_handler handler,void *arg){
  rx->lock_handler = handler;
  rx->lock_arg = arg;
}
void nxdn_rx_set_correction_handler(struct nxdn_rx *rx,nxdn_rx_correction_handler handler,void *arg){
  rx->correction_handler = handler;
  rx->correction_arg = arg;
}
void nxdn_rx_seed_frequency(struct nxdn_rx *rx,float offset){
  atomic_store_explicit(&rx->pending_seed,offset,memory_order_relaxed);
}
int nxdn_rx_rate(struct nxdn_rx const *rx){
  return rx->config.rate;
}
bool nxdn_rx_locked(struct nxdn_rx const *rx){
  return atomic_load_explicit(&rx->frame_locked,memory_order_relaxed);
}
float nxdn_rx_frequency_offset(struct nxdn_rx const *rx){
  return atomic_load_explicit(&rx->afc_offset,memory_order_relaxed);
}
double nxdn_rx_signal_time(struct nxdn_rx const *rx){
  return (double)rx->samples / rx->samprate;
}
void nxdn_rx_get_status(struct nxdn_rx const *rx,struct nxdn_rx_status *st){
  memset(st,0,sizeof *st);
  st->frame_locked = nxdn_rx_locked(rx);
  st->afc_held = rx->afc_held;
  st->decision_directed = rx->decision_directed;
  st->afc_offset = rx->ft.estimate;
  st->samples = rx->samples;
  st->nonfinite = rx->nonfinite;
  st->framer = nxdn_framer_counters(rx->framer);
}

// The FM discriminator: the phase advance from the previous sample, radians
static float discriminate(struct nxdn_rx *rx,float complex x){
  float complex const product = x * conjf(rx->discriminator_previous);
  rx->discriminator_previous = x;
  return atan2f(cimagf(product),crealf(product));
}

void nxdn_rx_samples(struct nxdn_rx *rx,float complex const *iq,int n){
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
  if(rx->blocks++ == 0){
    // Start the level control at the input's level: from 1 it takes a while to reach a weak one
    double power = 0.0;
    for(int i=0; i < n; i++)
      power += cnrmf(block[i]);
    if(power > 0.0){
      float const rms = (float)sqrt(power / (double)n);
      rx->level.power = rms * rms;
    }
  }
  rx->samples += (uint64_t)n;
  float const seed = atomic_exchange_explicit(&rx->pending_seed,NAN,memory_order_relaxed);
  if(!isnan(seed))
    seed_freqtrack(&rx->ft,seed);
  run_level(&rx->level,block,n);

  // Block-rate frequency loop: correct (here, or already upstream), receive lowpass, then estimate
  // the residual and set the next block's correction
  rx->previous_block_correction = rx->block_correction;
  rx->block_correction = rx->ft.applied;
  if(rx->correction_handler == NULL){
    set_rotator(&rx->rotator,rx->samprate,-(double)rx->ft.applied);
    run_rotator(&rx->rotator,block,n);
  }
  measure_freqtrack(&rx->ft,block,n);
  run_rxfilter_parts(&rx->rxfilter,block,n);
  update_freqtrack_block(&rx->ft,block,n);

  // Discriminator and receive filter, then the framer, a sample at a time
  for(int i=0; i < n; i++){
    float const frequency = realfilter_sample(&rx->matched,discriminate(rx,block[i]));
    float const correction = i < rx->chain_delay ? rx->previous_block_correction : rx->block_correction;
    nxdn_framer_sample(rx->framer,frequency * rx->units_per_radian + correction / rx->hz_per_unit);
  }
  release_afc_hold_if_due(rx);
  // What the framer read in this block is the correction from the next one
  apply_pending_frequency_step(rx);
  if(rx->correction_handler != NULL)
    rx->correction_handler(rx->correction_arg,rx->ft.applied);
  update_lock_state(rx);
  atomic_store_explicit(&rx->afc_offset,rx->ft.estimate,memory_order_relaxed);
}
