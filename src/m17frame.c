// M17 frames: framer and frame split (see m17frame.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (M17)
// The framer is nxdnframe.c's (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later), its sync
// search and proofs made M17's
#include <assert.h>
#include <math.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

#include "m17frame.h"

// Theory of operation
//
// The framer takes the receiver's matched-filtered frequency, four samples a symbol, in units of an
// inner symbol's nominal deviation, and finds the frames in it. M17 frames, like NXDN's at 4800 bps,
// are 192 symbols (40 ms) that follow each other without a gap within a transmission, each starting
// with a sync burst, so nxdnframe.c's framer serves: no symbol timing loop, each frame's timing,
// level and carrier read from the frame itself, first from its sync burst, then by least squares over
// all of its symbols against their decisions.
//
//   input -> sample ring (five frames) -> sync search, or the flywheel
//         -> per frame: timing, level and carrier fitted to its symbols -> frame split -> handler
//
// The sync bursts (M17 2.2, section 3.4) are 8 outer symbols. The stream burst is the link setup
// burst negated, and BERT the packet burst negated: the correlation coefficient, with the means
// removed as theirs are not zero, tells them apart by its sign. A transmission is a preamble, a link
// setup frame (LSF), stream or packet frames, and the end of transmission marker (EoT): 192 symbols of
// a repeating 8-symbol pattern, whose first 8 are where the next frame's sync burst would be.
//
// Eight symbols match noise often, so a burst alone proves nothing.
//   Searching: where 8 symbols correlate with the LSF, stream or packet burst at M17_SYNC_THRESHOLD or
// better, the best position of the peak is refined to a quarter sample and the 192 symbols from there
// are read and decoded as that kind of frame. An LSF whose CRC passes and whose symbols are on their
// levels (M17_MAX_LEVEL_ERROR) locks at once. A stream frame whose link information channel decodes
// with no more than M17_MAX_LICH_CORRECTED bits corrected, a packet frame on its levels, and an LSF
// whose CRC passed off its levels, wait for the next frame's burst, exactly 192 symbols on: a stream
// burst after a stream frame, a packet burst or the EoT after a packet frame, either after an LSF.
// Up to M17_MAX_CANDIDATES are open at a time, so a false one does not hide the real one. A receiver
// that tunes in during a stream so locks on its second stream frame: 80 ms.
//   In frame: a flywheel. Where the next frame is due, a burst of the kind of frame the transmission
// carries (the LSF's TYPE says stream or packet) at M17_TRACKING_SYNC_THRESHOLD makes it one; else the
// LSF's, the EoT's or the other kind's (packet in a stream, stream in a packet transmission) burst,
// the best, if one is there, the other kind's only with its own check too; else it is taken as the
// transmission's kind.
// (BERT's burst is the stream's with two symbols changed, and noise can make a stream burst look more
// like it: it is not looked for.) A frame is good if two of three
// things are so: its burst was found, its own check passes (an LSF's CRC, a LICH, a packet frame's
// coded bits within M17_MAX_STREAM_ERRORS), its symbols are on their levels (a preamble after a missed
// EoT is on its levels, and is no frame); a good frame is delivered and moves the flywheel's timing,
// level and carrier 0.3 of the way to what it read. A frame whose symbols are the EoT's pattern (at
// least M17_EOT_MATCH of them), its burst found or not, is the EoT: it is delivered and ends the lock.
// An LSF burst as sure as one that opens a candidate (M17_SYNC_THRESHOLD) marks a new transmission
// even when the LSF's body is lost: it is delivered, a bad frame that failed its CRC. After
// M17_LOSS_FRAMES bad frames in a row (240 ms, the time the specification gives a stream without
// frames) the lock is lost.
// While frames are bad the search runs beside the flywheel, for a transmitter that keyed up with
// another timing.
//   The carrier read at a lock, and then 0.3 of each good frame's, goes to the receiver as the
// frequency correction (the carrier handler), as in nxdnframe.c.

static inline float clampf(float v,float lo,float hi){ return v < lo ? lo : hi < v ? hi : v; }
static inline double clamp(double v,double lo,double hi){ return v < lo ? lo : hi < v ? hi : v; }

// ---------------- the frame split ----------------

void m17_split_frame(struct m17_frame *f,enum m17_kind kind,float const symbols[M17_FRAME_SYMBOLS]){
  assert(f != NULL && symbols != NULL);
  memset(f,0,sizeof *f);
  f->kind = kind;
  float soft[M17_PAYLOAD_BITS];
  switch(kind){
  case M17_KIND_LSF:
    m17_payload_soft(soft,symbols + M17_SYNC_SYMBOLS);
    f->lsf_valid = m17_decode_lsf(f->lsf,soft,&f->errors);
    break;
  case M17_KIND_STREAM:
    {
      m17_payload_soft(soft,symbols + M17_SYNC_SYMBOLS);
      m17_decode_lich(&f->lich,soft);
      uint8_t out[M17_STREAM_BYTES];
      m17_decode_stream(out,soft,&f->errors);
      f->fn = (uint16_t)(out[0] << 8 | out[1]);
      memcpy(f->payload,out + 2,M17_PAYLOAD_BYTES);
    }
    break;
  case M17_KIND_PACKET:
    m17_payload_soft(soft,symbols + M17_SYNC_SYMBOLS);
    m17_decode_packet(f->packet,soft,&f->errors);
    break;
  case M17_KIND_BERT:
  case M17_KIND_EOT:
  case M17_KINDS:
    break;
  }
}

// ---------------- the framer ----------------

enum {
  Ring = 4096,          // a power of two: five frames
  Origin = 1024,        // the first sample's number: positions before it are in the ring, as 0
  Frame_samples = M17_FRAME_SYMBOLS * M17_SAMPLES_PER_SYMBOL,
  Sync_span = (M17_SYNC_SYMBOLS - 1) * M17_SAMPLES_PER_SYMBOL,
};
static float const Min_level = 0.5f;      // levels a sync burst is believed at, relative to nominal
static float const Max_level = 1.5f;
static double const Slope_span = 0.5;     // samples each side, for the slope in the timing fit
static double const Timing_gain = 0.3;
static float const Level_gain = 0.3f;
static float const Afc_gain = 0.3f;
// The kinds a search looks for
static enum m17_kind const Searched[] = { M17_KIND_LSF, M17_KIND_STREAM, M17_KIND_PACKET };
enum { Nsearched = sizeof Searched / sizeof Searched[0] };

struct candidate {
  enum m17_kind kind;
  double start;         // the sync burst's first symbol, in samples
  float gain,offset;
  bool has_first;       // read, waiting for the next sync burst
  struct m17_received first;
  uint64_t due;
};
struct sync_fit {
  float quality,gain,offset;
};

struct m17_framer {
  struct m17_framer_config config;
  struct m17_framer_handlers handlers;
  float ring[Ring];
  uint64_t count;
  float peak_quality;
  uint64_t peak;
  enum m17_kind peak_kind;
  struct candidate candidates[M17_MAX_CANDIDATES];
  int ncandidates;
  // The flywheel: the next frame's start, and the carrier's level and offset
  bool locked;
  double start;
  uint64_t due;
  uint64_t number;
  float gain,offset;
  int bad;
  enum m17_kind mode;   // stream or packet: what a frame without a burst is taken as
  struct m17_framer_counters counters;
  struct m17_received scratch;
};

// Each burst's mean and its deviations from it, and their energy
static float Sync_mean[M17_KINDS],Sync_centred[M17_KINDS][M17_SYNC_SYMBOLS],Sync_energy[M17_KINDS];
static pthread_once_t Once = PTHREAD_ONCE_INIT;
static void sync_init(void){
  for(int k=0; k < M17_KINDS; k++){
    float mean = 0.0f, energy = 0.0f;
    for(int i=0; i < M17_SYNC_SYMBOLS; i++)
      mean += (float)M17_sync[k][i];
    mean /= (float)M17_SYNC_SYMBOLS;
    for(int i=0; i < M17_SYNC_SYMBOLS; i++){
      float const c = (float)M17_sync[k][i] - mean;
      Sync_centred[k][i] = c;
      energy += c * c;
    }
    Sync_mean[k] = mean;
    Sync_energy[k] = energy;
  }
}

struct m17_framer *create_m17_framer(struct m17_framer_config const *config,struct m17_framer_handlers const *handlers){
  assert(config != NULL);
  if(!(config->samprate > 0) || !(config->hz_per_unit > 0) || !(config->delay >= 0))
    return NULL;
  struct m17_framer *fr = calloc(1,sizeof *fr);
  if(fr == NULL)
    return NULL;
  pthread_once(&Once,sync_init);
  fr->config = *config;
  if(!(fr->config.sync_threshold > 0))
    fr->config.sync_threshold = M17_SYNC_THRESHOLD;
  if(handlers != NULL)
    fr->handlers = *handlers;
  fr->count = Origin;
  fr->peak_quality = -1.0f;
  fr->gain = 1.0f;
  fr->mode = M17_KIND_STREAM;
  return fr;
}
void delete_m17_framer(struct m17_framer *fr){
  free(fr);
}
bool m17_framer_locked(struct m17_framer const *fr){
  return fr->locked;
}
uint64_t m17_framer_samples(struct m17_framer const *fr){
  return fr->count - Origin;
}
struct m17_framer_counters m17_framer_counters(struct m17_framer const *fr){
  return fr->counters;
}

// The input at a position between samples (cubic)
static float at(struct m17_framer const *fr,double position){
  double const whole = floor(position);
  uint64_t const i = (uint64_t)whole;
  float const u = (float)(position - whole);
  float const a = fr->ring[(i - 1) & (Ring - 1)], b = fr->ring[i & (Ring - 1)];
  float const c = fr->ring[(i + 1) & (Ring - 1)], d = fr->ring[(i + 2) & (Ring - 1)];
  return -u * (u - 1.0f) * (u - 2.0f) / 6.0f * a + (u + 1.0f) * (u - 1.0f) * (u - 2.0f) / 2.0f * b -
    (u + 1.0f) * u * (u - 2.0f) / 2.0f * c + (u + 1.0f) * u * (u - 1.0f) / 6.0f * d;
}

// 8 symbols against a sync burst: the correlation coefficient (quality, -1 when the level is not
// believable), and the level and offset by least squares
static struct sync_fit fit_sync(float const v[M17_SYNC_SYMBOLS],enum m17_kind kind){
  float mean = 0.0f, product = 0.0f, square = 0.0f;
  for(int i=0; i < M17_SYNC_SYMBOLS; i++){
    mean += v[i];
    product += v[i] * Sync_centred[kind][i];
    square += v[i] * v[i];
  }
  mean /= (float)M17_SYNC_SYMBOLS;
  float const energy = square - (float)M17_SYNC_SYMBOLS * mean * mean;
  float const gain = product / Sync_energy[kind];
  struct sync_fit fit = { -1.0f, gain, mean - gain * Sync_mean[kind] };
  if(energy > 0.0f && fit.gain >= Min_level && fit.gain <= Max_level)
    fit.quality = product / sqrtf(Sync_energy[kind] * energy);
  return fit;
}
static struct sync_fit sync_at(struct m17_framer const *fr,double start,enum m17_kind kind){
  float v[M17_SYNC_SYMBOLS];
  for(int i=0; i < M17_SYNC_SYMBOLS; i++)
    v[i] = at(fr,start + i * M17_SAMPLES_PER_SYMBOL);
  return fit_sync(v,kind);
}
// The best of the positions within 'reach' samples of *start, in quarter samples; moves *start there
static struct sync_fit refine_sync(struct m17_framer const *fr,double *start,double reach,enum m17_kind kind){
  double const center = *start;
  struct sync_fit best = { -1.0f, 0.0f, 0.0f };
  for(double d = -reach; d <= reach + 1e-9; d += 0.25){
    struct sync_fit const fit = sync_at(fr,center + d,kind);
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
// The symbol a frame of this kind has at i, if it is known (the burst; an EoT's every symbol); else 0
static float known(enum m17_kind kind,int i){
  if(kind == M17_KIND_EOT)
    return (float)M17_sync[kind][i % M17_SYNC_SYMBOLS];
  return i < M17_SYNC_SYMBOLS ? (float)M17_sync[kind][i] : 0.0f;
}

// Reads the 192 symbols from *start as a frame of this kind: their level, carrier and timing by least
// squares on their decisions, two passes. *start moves by the timing found, by no more than 'reach' samples
static void read_frame(struct m17_framer const *fr,struct m17_received *r,enum m17_kind kind,double *start,
		       float *gain,float *offset,double reach){
  memset(r,0,sizeof *r);
  double const first = *start;
  float x[M17_FRAME_SYMBOLS],d[M17_FRAME_SYMBOLS];
  for(int pass=0; pass < 2; pass++){
    double sd = 0.0, sx = 0.0, sdd = 0.0, sdx = 0.0;
    for(int i=0; i < M17_FRAME_SYMBOLS; i++){
      // (a click of the discriminator counts for no more than an outer symbol)
      x[i] = clampf(at(fr,*start + i * M17_SAMPLES_PER_SYMBOL),*offset - 4.0f * *gain,*offset + 4.0f * *gain);
      float const k = known(kind,i);
      d[i] = k != 0.0f ? k : decide((x[i] - *offset) / *gain);
      sd += d[i];
      sx += x[i];
      sdd += d[i] * d[i];
      sdx += d[i] * x[i];
    }
    double const variance = sdd - sd * sd / M17_FRAME_SYMBOLS;
    if(variance > M17_FRAME_SYMBOLS){ // (half of what a frame has)
      double const g = (sdx - sd * sx / M17_FRAME_SYMBOLS) / variance;
      if(g >= Min_level && g <= Max_level){
	*gain = (float)g;
	*offset = (float)((sx - g * sd) / M17_FRAME_SYMBOLS);
      }
    }
    double slopes = 0.0, errors = 0.0;
    for(int i=0; i < M17_FRAME_SYMBOLS; i++){
      double const position = *start + i * M17_SAMPLES_PER_SYMBOL;
      double const slope = (at(fr,position + Slope_span) - at(fr,position - Slope_span)) / (2.0 * Slope_span);
      slopes += slope * slope;
      errors += slope * (x[i] - (*gain * d[i] + *offset));
    }
    if(slopes > 0.0)
      *start = clamp(*start - errors / slopes,first - reach,first + reach);
  }
  double error = 0.0;
  for(int i=0; i < M17_FRAME_SYMBOLS; i++){
    r->symbols[i] = (at(fr,*start + i * M17_SAMPLES_PER_SYMBOL) - *offset) / *gain;
    float const k = known(kind,i);
    float const e = clampf(r->symbols[i],-4.0f,4.0f) - (k != 0.0f ? k : decide(r->symbols[i]));
    error += e * e;
  }
  r->level_error = (float)sqrt(error / M17_FRAME_SYMBOLS);
  r->carrier = *offset * fr->config.hz_per_unit;
  r->deviation = 3.0f * *gain * fr->config.hz_per_unit;
  r->time = (*start - (double)Origin - fr->config.delay) / fr->config.samprate;
  m17_split_frame(&r->frame,kind,r->symbols);
}

// The frame's own check
static bool checked(struct m17_frame const *f){
  switch(f->kind){
  case M17_KIND_LSF:
    return f->lsf_valid;
  case M17_KIND_STREAM:
    return f->lich.valid && f->lich.corrected <= M17_MAX_LICH_CORRECTED;
  case M17_KIND_PACKET:
    return f->errors <= M17_MAX_STREAM_ERRORS;
  default:
    return false;
  }
}

static uint64_t due_after(double start,int symbols){
  return (uint64_t)ceil(start) + (uint64_t)(symbols * M17_SAMPLES_PER_SYMBOL) + 4;
}

// What follows an LSF, by its TYPE
static void take_mode(struct m17_framer *fr,struct m17_frame const *f){
  if(f->kind == M17_KIND_LSF && f->lsf_valid)
    fr->mode = m17_type_of(f->lsf).stream ? M17_KIND_STREAM : M17_KIND_PACKET;
  else if(f->kind == M17_KIND_STREAM || f->kind == M17_KIND_PACKET)
    fr->mode = f->kind;
}
static void deliver(struct m17_framer *fr,struct m17_received *r){
  r->number = fr->number;
  fr->counters.frames++;
  take_mode(fr,&r->frame);
  if(fr->handlers.frame != NULL)
    fr->handlers.frame(fr->handlers.arg,r);
}
static void advance(struct m17_framer *fr){
  fr->start += Frame_samples;
  fr->number++;
  fr->due = due_after(fr->start,M17_FRAME_SYMBOLS - 1);
}
static void set_locked(struct m17_framer *fr,bool locked){
  if(locked == fr->locked)
    return;
  fr->locked = locked;
  if(fr->handlers.lock != NULL)
    fr->handlers.lock(fr->handlers.arg,locked);
}
void m17_framer_restart(struct m17_framer *fr){
  fr->ncandidates = 0;
  fr->peak_quality = -1.0f;
  fr->bad = 0;
  set_locked(fr,false);
}
static void report_carrier(struct m17_framer *fr,float offset,float gain){
  if(fr->handlers.carrier != NULL)
    fr->handlers.carrier(fr->handlers.arg,offset * fr->config.hz_per_unit,gain);
}

// 'first' may be a candidate's, which this clears: it is copied first
static void lock(struct m17_framer *fr,double start,float gain,float offset,struct m17_received const *first){
  if(first != &fr->scratch)
    fr->scratch = *first;
  fr->ncandidates = 0;
  fr->peak_quality = -1.0f;
  fr->start = start;
  fr->gain = gain;
  fr->offset = offset;
  fr->bad = 0;
  fr->mode = M17_KIND_STREAM;
  fr->number += 2; // not the frame after the last one
  fr->counters.locks++;
  set_locked(fr,true);
  report_carrier(fr,offset,1.0f);
  deliver(fr,&fr->scratch);
  advance(fr);
}

// The last 8 symbols ending at sample n, at the samples' own four timings
static void search(struct m17_framer *fr,uint64_t n){
  float v[M17_SYNC_SYMBOLS];
  for(int i=0; i < M17_SYNC_SYMBOLS; i++)
    v[i] = fr->ring[(n - (uint64_t)(Sync_span - i * M17_SAMPLES_PER_SYMBOL)) & (Ring - 1)];
  for(int k=0; k < Nsearched; k++){
    float const quality = fit_sync(v,Searched[k]).quality;
    if(quality >= fr->config.sync_threshold && quality > fr->peak_quality){
      fr->peak_quality = quality;
      fr->peak = n;
      fr->peak_kind = Searched[k];
    }
  }
  if(fr->peak_quality < 0.0f || n < fr->peak + 3)
    return;
  fr->peak_quality = -1.0f;
  struct candidate c;
  c.kind = fr->peak_kind;
  c.start = (double)fr->peak - Sync_span;
  struct sync_fit const fit = refine_sync(fr,&c.start,0.75,c.kind);
  fr->counters.candidates++;
  for(int i=0; i < fr->ncandidates; i++){
    // (the next sync burst of one that is open: that one waits for it)
    struct candidate const *other = &fr->candidates[i];
    double const frames = (c.start - other->start) / Frame_samples;
    if(other->has_first && fabs(frames - 1.0) * Frame_samples < M17_SAMPLES_PER_SYMBOL / 2.0)
      return;
  }
  if(fr->ncandidates >= M17_MAX_CANDIDATES){
    memmove(&fr->candidates[0],&fr->candidates[1],(size_t)(fr->ncandidates - 1) * sizeof fr->candidates[0]);
    fr->ncandidates--;
  }
  struct candidate *slot = &fr->candidates[fr->ncandidates++];
  slot->kind = c.kind;
  slot->start = c.start;
  slot->gain = fit.gain;
  slot->offset = fit.offset;
  slot->has_first = false;
  slot->due = due_after(c.start,M17_FRAME_SYMBOLS - 1);
}

// Whether a burst of 'next' may follow a frame of 'kind'
static bool may_follow(enum m17_kind kind,enum m17_kind next){
  switch(kind){
  case M17_KIND_LSF:
    return next == M17_KIND_STREAM || next == M17_KIND_PACKET;
  case M17_KIND_STREAM:
    return next == M17_KIND_STREAM;
  case M17_KIND_PACKET:
    return next == M17_KIND_PACKET || next == M17_KIND_EOT;
  default:
    return false;
  }
}

// A candidate's frame is in, or the sync burst after it. False: it is not one (or the lock has it now)
static bool follow_candidate(struct m17_framer *fr,int index){
  struct candidate *c = &fr->candidates[index];
  if(!c->has_first){
    struct m17_received *r = &fr->scratch;
    read_frame(fr,r,c->kind,&c->start,&c->gain,&c->offset,1.0);
    r->sync_found = true;
    bool const on_levels = r->level_error <= M17_MAX_LEVEL_ERROR;
    if(!checked(&r->frame) || (c->kind == M17_KIND_PACKET && !on_levels))
      return false;
    if(c->kind == M17_KIND_LSF && on_levels){
      lock(fr,c->start,c->gain,c->offset,r);
      return true;
    }
    c->first = *r;
    c->has_first = true;
    c->due = due_after(c->start + Frame_samples,M17_SYNC_SYMBOLS - 1);
    return true;
  }
  // The next burst: the best of those that may follow
  struct sync_fit second = { -1.0f, 0.0f, 0.0f };
  for(int k=0; k < M17_KINDS; k++){
    if(!may_follow(c->kind,(enum m17_kind)k))
      continue;
    double start = c->start + Frame_samples;
    struct sync_fit const fit = refine_sync(fr,&start,1.0,(enum m17_kind)k);
    if(fit.quality > second.quality)
      second = fit;
  }
  if(second.quality < M17_SECOND_SYNC_THRESHOLD || fabsf(second.gain / c->gain - 1.0f) > 0.3f)
    return false;
  lock(fr,c->start,c->gain,c->offset,&c->first);
  return true;
}

// Whether a frame's symbols are the EoT's pattern: M17_EOT_MATCH of them decided as its (noise matches
// a quarter)
static bool is_eot(float const symbols[M17_FRAME_SYMBOLS]){
  int match = 0;
  for(int i=0; i < M17_FRAME_SYMBOLS; i++)
    match += decide(symbols[i]) == known(M17_KIND_EOT,i);
  return match >= M17_EOT_MATCH * M17_FRAME_SYMBOLS;
}

// The flywheel's next frame is in
static void next_frame(struct m17_framer *fr){
  // What it is: the transmission's own kind where its burst is there, else the best of the others that
  // may come in it (an LSF, the EoT; BERT never does, and its burst is two symbols from the stream's),
  // or the other kind of transmission after one whose end and the next one's LSF were missed
  enum m17_kind kind = fr->mode;
  enum m17_kind const other = fr->mode == M17_KIND_STREAM ? M17_KIND_PACKET : M17_KIND_STREAM;
  double sync_start = fr->start;
  struct sync_fit best = refine_sync(fr,&sync_start,1.0,fr->mode);
  if(best.quality < M17_TRACKING_SYNC_THRESHOLD){
    enum m17_kind const Others[] = { M17_KIND_LSF, M17_KIND_EOT, other };
    for(size_t k=0; k < sizeof Others / sizeof Others[0]; k++){
      sync_start = fr->start;
      struct sync_fit const fit = refine_sync(fr,&sync_start,1.0,Others[k]);
      if(fit.quality > best.quality){
        best = fit;
        if(fit.quality >= M17_TRACKING_SYNC_THRESHOLD)
          kind = Others[k];
      }
    }
  }
  double start = fr->start;
  float gain = fr->gain, offset = fr->offset;
  struct m17_received *r = &fr->scratch;
  read_frame(fr,r,kind,&start,&gain,&offset,1.0);
  r->sync_found = best.quality >= M17_TRACKING_SYNC_THRESHOLD;
  if(kind != M17_KIND_EOT && is_eot(r->symbols)){
    // The EoT, its burst missed: its whole pattern is there
    kind = M17_KIND_EOT;
    start = fr->start;
    gain = fr->gain;
    offset = fr->offset;
    read_frame(fr,r,kind,&start,&gain,&offset,1.0);
  }
  bool const on_levels = r->level_error <= M17_MAX_LEVEL_ERROR;
  if(kind == M17_KIND_EOT && is_eot(r->symbols)){
    // The end: delivered, and the lock let go
    fr->counters.eots++;
    deliver(fr,r);
    advance(fr);
    fr->bad = 0;
    fr->ncandidates = 0;
    set_locked(fr,false);
    return;
  }
  // Two of the three: the burst, the frame's own check, its symbols on their levels (a preamble after a
  // missed EoT is on its levels, and nothing else)
  // The other kind of transmission takes its burst and its check both
  bool const good = kind != M17_KIND_EOT && (kind == other ? r->sync_found && checked(&r->frame)
                                             : (int)r->sync_found + (int)checked(&r->frame) + (int)on_levels >= 2);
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
  if(kind == M17_KIND_LSF && best.quality >= fr->config.sync_threshold){
    // An LSF's burst, as sure as one that opens a candidate, its body lost (a fade): still a new
    // transmission's start, delivered as an LSF that failed (lsf_valid false), so that what came before
    // ends here. The flywheel does not move on it
    deliver(fr,r);
  }
  advance(fr);
  if(++fr->bad < M17_LOSS_FRAMES)
    return;
  fr->bad = 0;
  set_locked(fr,false);
}

void m17_framer_sample(struct m17_framer *fr,float units){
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
