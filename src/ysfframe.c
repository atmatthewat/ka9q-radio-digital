// YSF framer (see ysfframe.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (YSF)
// The framer is nxdnframe.c's (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later) with YSF's
// frame, sync word and FICH in place of NXDN's
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "ysfframe.h"

// Theory of operation
//
// As nxdnframe.c's framer, whose theory applies here word for word but for what a frame is. The
// input is the receiver's matched-filtered frequency, four samples a symbol, in units of an inner
// symbol's nominal deviation. There is no symbol timing loop: a carrier's frames follow each other
// without a gap and each begins with the sync word, so each frame's timing, level and carrier are
// read from the frame itself, first from its sync word, then by least squares over all of its 480
// symbols against their decisions. Two clocks 10 ppm apart slip 0.005 symbols in a frame.
//
//   input -> sample ring (eight frames) -> sync search, or the flywheel
//         -> per frame: timing, level and carrier fitted to its symbols -> FICH -> handler
//
// The sync word is 20 symbols, and the FICH's 16-bit CRC proves a frame: noise passes it once in
// 65,536 tries. Searching: where 20 symbols, at the samples' own four timings, correlate with the
// sync word at YSF_SYNC_THRESHOLD or better, the peak is refined to a quarter sample and the 480
// symbols from there are read as a frame. One whose FICH fails is dropped; one whose FICH passes
// locks at once if its symbols are on their levels (YSF_MAX_LEVEL_ERROR), else when the next sync
// word, exactly a frame on, is there too. In frame: a flywheel. A frame is good if its FICH passes,
// its sync word is where it is expected, or its symbols are on their levels; a good frame is
// delivered and moves the flywheel's timing, level and carrier 0.3 of the way to what it read.
// After YSF_LOSS_FRAMES bad frames in a row the lock is lost, and so it is after as many with
// neither a FICH nor a sync word: an unmodulated carrier sits on one level, and would hold it. While frames are bad the search runs
// beside the flywheel, for a transmitter that keyed up with another timing. The carrier read at a
// lock, and then 0.3 of each good frame's, goes to the receiver as its frequency correction.

static inline float clampf(float v,float lo,float hi){ return v < lo ? lo : hi < v ? hi : v; }
static inline double clamp(double v,double lo,double hi){ return v < lo ? lo : hi < v ? hi : v; }

enum {
  Ring = 16384,         // a power of two: eight frames
  Origin = 4096,        // the first sample's number: positions before it are in the ring, as 0
  Frame_samples = YSF_FRAME_SYMBOLS * YSF_SAMPLES_PER_SYMBOL,
  Sync_span = (YSF_SYNC_SYMBOLS - 1) * YSF_SAMPLES_PER_SYMBOL,
};
// Levels a sync word is believed at, relative to nominal: down to a third, for a radio set to narrow
// deviation (half of nominal) and a little under that
static float const Min_level = 0.33f;
static float const Max_level = 1.5f;
static double const Slope_span = 0.5;     // samples each side, for the slope in the timing fit
static double const Timing_gain = 0.3;
static float const Level_gain = 0.3f;
static float const Afc_gain = 0.3f;

struct candidate {
  double start;         // the sync word's first symbol, in samples
  float gain,offset;
  bool has_first;       // read, waiting for the next sync word
  uint64_t due;
};
struct sync_fit {
  float quality,gain,offset;
};

struct ysf_framer {
  struct ysf_framer_config config;
  struct ysf_framer_handlers handlers;
  float sync_energy;    // of the sync word about its mean
  float sync_mean;
  float ring[Ring];
  uint64_t count;
  float peak_quality;
  uint64_t peak;
  struct candidate candidates[YSF_MAX_CANDIDATES];
  int ncandidates;
  // The flywheel: the next frame's start, and the carrier's level and offset
  bool locked;
  double start;
  uint64_t due;
  uint64_t number;
  float gain,offset;
  int bad;
  int unproven;         // good frames in a row with neither a FICH nor the sync word: on their levels alone
  struct ysf_framer_counters counters;
  struct ysf_received scratch;
  struct ysf_received first;  // a candidate's frame while its second sync word is awaited
};

struct ysf_framer *create_ysf_framer(struct ysf_framer_config const *config,struct ysf_framer_handlers const *handlers){
  assert(config != NULL);
  if(!(config->samprate > 0) || !(config->hz_per_unit > 0) || !(config->delay >= 0))
    return NULL;
  struct ysf_framer *fr = calloc(1,sizeof *fr);
  if(fr == NULL)
    return NULL;
  fr->config = *config;
  if(!(fr->config.sync_threshold > 0))
    fr->config.sync_threshold = YSF_SYNC_THRESHOLD;
  if(handlers != NULL)
    fr->handlers = *handlers;
  float sum = 0.0f, square = 0.0f;
  for(int i=0; i < YSF_SYNC_SYMBOLS; i++){
    sum += Ysf_frame_sync[i];
    square += (float)(Ysf_frame_sync[i] * Ysf_frame_sync[i]);
  }
  fr->sync_mean = sum / YSF_SYNC_SYMBOLS;
  fr->sync_energy = square - sum * fr->sync_mean;
  fr->count = Origin;
  fr->peak_quality = -1.0f;
  fr->gain = 1.0f;
  return fr;
}
void delete_ysf_framer(struct ysf_framer *fr){
  free(fr);
}
bool ysf_framer_locked(struct ysf_framer const *fr){
  return fr->locked;
}
uint64_t ysf_framer_samples(struct ysf_framer const *fr){
  return fr->count - Origin;
}
struct ysf_framer_counters ysf_framer_counters(struct ysf_framer const *fr){
  return fr->counters;
}

// The input at a position between samples (cubic)
static float at(struct ysf_framer const *fr,double position){
  double const whole = floor(position);
  uint64_t const i = (uint64_t)whole;
  float const u = (float)(position - whole);
  float const a = fr->ring[(i - 1) & (Ring - 1)], b = fr->ring[i & (Ring - 1)];
  float const c = fr->ring[(i + 1) & (Ring - 1)], d = fr->ring[(i + 2) & (Ring - 1)];
  return -u * (u - 1.0f) * (u - 2.0f) / 6.0f * a + (u + 1.0f) * (u - 1.0f) * (u - 2.0f) / 2.0f * b -
    (u + 1.0f) * u * (u - 2.0f) / 2.0f * c + (u + 1.0f) * u * (u - 1.0f) / 6.0f * d;
}

// 20 symbols against the sync word: the correlation coefficient (quality, -1 when the level is not
// believable), and the level and offset by least squares
static struct sync_fit fit_sync(struct ysf_framer const *fr,float const v[YSF_SYNC_SYMBOLS]){
  float mean = 0.0f, product = 0.0f, square = 0.0f;
  for(int i=0; i < YSF_SYNC_SYMBOLS; i++){
    mean += v[i];
    product += v[i] * ((float)Ysf_frame_sync[i] - fr->sync_mean);
    square += v[i] * v[i];
  }
  mean /= (float)YSF_SYNC_SYMBOLS;
  float const energy = square - (float)YSF_SYNC_SYMBOLS * mean * mean;
  float const gain = product / fr->sync_energy;
  struct sync_fit fit = { -1.0f, gain, mean - gain * fr->sync_mean };
  if(energy > 0.0f && fit.gain >= Min_level && fit.gain <= Max_level)
    fit.quality = product / sqrtf(fr->sync_energy * energy);
  return fit;
}
static struct sync_fit sync_at(struct ysf_framer const *fr,double start){
  float v[YSF_SYNC_SYMBOLS];
  for(int i=0; i < YSF_SYNC_SYMBOLS; i++)
    v[i] = at(fr,start + i * YSF_SAMPLES_PER_SYMBOL);
  return fit_sync(fr,v);
}
// The best of the positions within 'reach' samples of *start, in quarter samples; moves *start there
static struct sync_fit refine_sync(struct ysf_framer const *fr,double *start,double reach){
  double const center = *start;
  struct sync_fit best = { -1.0f, 0.0f, 0.0f };
  for(double d = -reach; d <= reach + 1e-9; d += 0.25){
    struct sync_fit const fit = sync_at(fr,center + d);
    if(fit.quality <= best.quality)
      continue;
    best = fit;
    *start = center + d;
  }
  return best;
}

static float decide(float level){
  if(level >= 0.0f)
    return level > 2.0f ? 3.0f : 1.0f;
  return level < -2.0f ? -3.0f : -1.0f;
}

// Reads the 480 symbols from *start: their level, carrier and timing by least squares on their
// decisions, two passes. *start moves by the timing found, by no more than 'reach' samples
static void read_frame(struct ysf_framer const *fr,struct ysf_received *r,double *start,float *gain,float *offset,double reach){
  memset(r,0,sizeof *r);
  double const first = *start;
  float x[YSF_FRAME_SYMBOLS],d[YSF_FRAME_SYMBOLS];
  for(int pass=0; pass < 2; pass++){
    double sd = 0.0, sx = 0.0, sdd = 0.0, sdx = 0.0;
    for(int i=0; i < YSF_FRAME_SYMBOLS; i++){
      // (a click of the discriminator counts for no more than an outer symbol)
      x[i] = clampf(at(fr,*start + i * YSF_SAMPLES_PER_SYMBOL),*offset - 4.0f * *gain,*offset + 4.0f * *gain);
      d[i] = i < YSF_SYNC_SYMBOLS ? (float)Ysf_frame_sync[i] : decide((x[i] - *offset) / *gain);
      sd += d[i];
      sx += x[i];
      sdd += d[i] * d[i];
      sdx += d[i] * x[i];
    }
    double const variance = sdd - sd * sd / YSF_FRAME_SYMBOLS;
    if(variance > YSF_FRAME_SYMBOLS){ // (a fifth of what a frame has)
      double const g = (sdx - sd * sx / YSF_FRAME_SYMBOLS) / variance;
      if(g >= Min_level && g <= Max_level){
        *gain = (float)g;
        *offset = (float)((sx - g * sd) / YSF_FRAME_SYMBOLS);
      }
    }
    double slopes = 0.0, errors = 0.0;
    for(int i=0; i < YSF_FRAME_SYMBOLS; i++){
      double const position = *start + i * YSF_SAMPLES_PER_SYMBOL;
      double const slope = (at(fr,position + Slope_span) - at(fr,position - Slope_span)) / (2.0 * Slope_span);
      slopes += slope * slope;
      errors += slope * (x[i] - (*gain * d[i] + *offset));
    }
    if(slopes > 0.0)
      *start = clamp(*start - errors / slopes,first - reach,first + reach);
  }
  double error = 0.0;
  for(int i=0; i < YSF_FRAME_SYMBOLS; i++){
    r->symbols[i] = (at(fr,*start + i * YSF_SAMPLES_PER_SYMBOL) - *offset) / *gain;
    float const e = clampf(r->symbols[i],-4.0f,4.0f) -
      (i < YSF_SYNC_SYMBOLS ? (float)Ysf_frame_sync[i] : decide(r->symbols[i]));
    error += e * e;
  }
  r->level_error = (float)sqrt(error / YSF_FRAME_SYMBOLS);
  r->carrier = *offset * fr->config.hz_per_unit;
  r->deviation = 3.0f * *gain * fr->config.hz_per_unit;
  r->time = (*start - (double)Origin - fr->config.delay) / fr->config.samprate;
  ysf_soft_bits(r->soft,r->symbols,YSF_FRAME_SYMBOLS);
  ysf_hard_bits(r->bits,r->soft,2 * YSF_FRAME_SYMBOLS);
  ysf_fich_decode(&r->fich,r->soft);
}

static uint64_t due_after(double start,int symbols){
  return (uint64_t)ceil(start) + (uint64_t)(symbols * YSF_SAMPLES_PER_SYMBOL) + 4;
}

static void deliver(struct ysf_framer *fr,struct ysf_received *r){
  r->number = fr->number;
  fr->counters.frames++;
  if(fr->handlers.frame != NULL)
    fr->handlers.frame(fr->handlers.arg,r);
}
static void advance(struct ysf_framer *fr){
  fr->start += Frame_samples;
  fr->number++;
  fr->due = due_after(fr->start,YSF_FRAME_SYMBOLS - 1);
}
static void set_locked(struct ysf_framer *fr,bool locked){
  if(locked == fr->locked)
    return;
  fr->locked = locked;
  if(fr->handlers.lock != NULL)
    fr->handlers.lock(fr->handlers.arg,locked);
}
void ysf_framer_restart(struct ysf_framer *fr){
  fr->ncandidates = 0;
  fr->peak_quality = -1.0f;
  fr->bad = 0;
  fr->unproven = 0;
  set_locked(fr,false);
}
static void report_carrier(struct ysf_framer *fr,float offset,float gain){
  if(fr->handlers.carrier != NULL)
    fr->handlers.carrier(fr->handlers.arg,offset * fr->config.hz_per_unit,gain);
}

static void lock(struct ysf_framer *fr,double start,float gain,float offset,struct ysf_received *first){
  fr->ncandidates = 0;
  fr->peak_quality = -1.0f;
  fr->start = start;
  fr->gain = gain;
  fr->offset = offset;
  fr->bad = 0;
  fr->unproven = 0;
  fr->number += 2; // not the frame after the last one
  fr->counters.locks++;
  set_locked(fr,true);
  report_carrier(fr,offset,1.0f);
  deliver(fr,first);
  advance(fr);
}

// The last 20 symbols ending at sample n, at the samples' own four timings
static void search(struct ysf_framer *fr,uint64_t n){
  float v[YSF_SYNC_SYMBOLS];
  for(int i=0; i < YSF_SYNC_SYMBOLS; i++)
    v[i] = fr->ring[(n - (uint64_t)(Sync_span - i * YSF_SAMPLES_PER_SYMBOL)) & (Ring - 1)];
  float const quality = fit_sync(fr,v).quality;
  if(quality >= fr->config.sync_threshold && quality > fr->peak_quality){
    fr->peak_quality = quality;
    fr->peak = n;
  }
  if(fr->peak_quality < 0.0f || n < fr->peak + 3)
    return;
  fr->peak_quality = -1.0f;
  struct candidate c;
  c.start = (double)fr->peak - Sync_span;
  struct sync_fit const fit = refine_sync(fr,&c.start,0.75);
  c.gain = fit.gain;
  c.offset = fit.offset;
  c.has_first = false;
  c.due = due_after(c.start,YSF_FRAME_SYMBOLS - 1);
  fr->counters.candidates++;
  for(int i=0; i < fr->ncandidates; i++){
    // (the second sync word of one that is open: that one waits for it)
    struct candidate const *other = &fr->candidates[i];
    double const frames = (c.start - other->start) / Frame_samples;
    if(other->has_first && fabs(frames - 1.0) * Frame_samples < YSF_SAMPLES_PER_SYMBOL / 2.0)
      return;
  }
  if(fr->ncandidates >= YSF_MAX_CANDIDATES){
    memmove(&fr->candidates[0],&fr->candidates[1],(size_t)(fr->ncandidates - 1) * sizeof fr->candidates[0]);
    fr->ncandidates--;
  }
  fr->candidates[fr->ncandidates++] = c;
}

// A candidate's frame is in, or the sync word after it. False: it is not one (or the lock has it now)
static bool follow_candidate(struct ysf_framer *fr,int index){
  struct candidate *c = &fr->candidates[index];
  if(!c->has_first){
    struct ysf_received *r = &fr->scratch;
    read_frame(fr,r,&c->start,&c->gain,&c->offset,1.0);
    r->sync_found = true;
    if(!r->fich.valid)
      return false;
    if(r->level_error > YSF_MAX_LEVEL_ERROR){
      // (one candidate waits at a time: its frame is kept here)
      for(int i=0; i < fr->ncandidates; i++)
        if(i != index && fr->candidates[i].has_first)
          return false;
      fr->first = *r;
      c->has_first = true;
      c->due = due_after(c->start + Frame_samples,YSF_SYNC_SYMBOLS - 1);
      return true;
    }
    lock(fr,c->start,c->gain,c->offset,r);
    return true;
  }
  double start = c->start + Frame_samples;
  struct sync_fit const second = refine_sync(fr,&start,1.0);
  if(second.quality < YSF_SECOND_SYNC_THRESHOLD || fabsf(second.gain / c->gain - 1.0f) > 0.3f)
    return false;
  lock(fr,c->start,c->gain,c->offset,&fr->first);
  return true;
}

// The flywheel's next frame is in
static void next_frame(struct ysf_framer *fr){
  double start = fr->start;
  float gain = fr->gain, offset = fr->offset;
  double sync_start = fr->start;
  struct sync_fit const sync = refine_sync(fr,&sync_start,1.0);
  struct ysf_received *r = &fr->scratch;
  read_frame(fr,r,&start,&gain,&offset,1.0);
  r->sync_found = sync.quality >= YSF_TRACKING_SYNC_THRESHOLD;
  // Symbols on their levels carry a frame through noise, but an unmodulated carrier is on a level too:
  // so many frames in a row with neither a FICH nor the sync word end the lock however they look
  bool const proven = r->fich.valid || r->sync_found;
  fr->unproven = proven ? 0 : fr->unproven + 1;
  if(fr->unproven >= YSF_LOSS_FRAMES){
    fr->counters.bad_frames++;
    advance(fr);
    fr->bad = fr->unproven = 0;
    set_locked(fr,false);
    return;
  }
  bool const good = proven || r->level_error <= YSF_MAX_LEVEL_ERROR;
  if(good){
    fr->bad = 0;
    fr->ncandidates = 0;
    fr->start += Timing_gain * (start - fr->start);
    fr->gain += Level_gain * (gain - fr->gain);
    fr->offset += Level_gain * (offset - fr->offset);
    report_carrier(fr,offset,Afc_gain);
    deliver(fr,r);
    advance(fr);
    return;
  }
  fr->counters.bad_frames++;
  advance(fr);
  if(++fr->bad < YSF_LOSS_FRAMES)
    return;
  fr->bad = 0;
  set_locked(fr,false);
}

void ysf_framer_sample(struct ysf_framer *fr,float units){
  assert(fr != NULL);
  uint64_t const n = fr->count++;
  fr->ring[n & (Ring - 1)] = units;
  if(!fr->locked || fr->bad > 0)
    search(fr,n);
  for(int i=0; i < fr->ncandidates;){
    if(n < fr->candidates[i].due)
      i++;
    else if(!follow_candidate(fr,i)){
      memmove(&fr->candidates[i],&fr->candidates[i+1],(size_t)(fr->ncandidates - i - 1) * sizeof fr->candidates[0]);
      fr->ncandidates--;
    } else if(fr->ncandidates == 0)
      break; // it locked
    else
      i++;
  }
  if(fr->locked && n >= fr->due)
    next_frame(fr);
}
