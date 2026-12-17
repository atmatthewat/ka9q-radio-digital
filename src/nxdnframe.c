// NXDN frames: framer, frame split, SACCH assembly (see nxdnframe.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "nxdnframe.h"

// Theory of operation
//
// The framer takes the receiver's matched-filtered frequency, four samples a symbol, in units of an
// inner symbol's nominal deviation, and finds the frames in it. There is no symbol timing loop. Every
// NXDN frame begins with a sync word and a carrier's frames follow each other without a gap, so each
// frame's timing is read from the frame itself: first from its sync word, then by least squares over
// all of its 192 symbols against their decisions. Two clocks 10 ppm apart slip 0.002 symbols in a
// frame. So a key-up costs no acquisition: the first frame is read as well as the hundredth.
//
//   input -> sample ring (five frames) -> sync search, or the flywheel
//         -> per frame: timing, level and carrier fitted to its symbols -> frame split -> handler
//
// The level is read from each frame too, and not assumed: a transmitter's deviation may be well off
// the specification's (1-A 3.3), and the fit takes anything from half to one and a half times it.
// The carrier is the fit's offset: what the frame's symbols are centred on, read against their
// decisions, so a frame whose symbols do not average to zero does not pull it.
//
// The sync word (1-A 4.4.4) is 10 symbols and noise resembles it often, so one alone proves nothing.
//   Searching: where 10 symbols, at the samples' own four timings, correlate with the sync word at
// NXDN_SYNC_THRESHOLD or better (the correlation coefficient: 1 for a perfect copy at any level and
// carrier offset), the best position of the peak is refined to a quarter sample and the 192 symbols
// from there are read as a frame. A link header (1-A 4.5.3) whose parity fails or whose value is not
// defined ends it, and so does a frame in which no CRC passes. A CRC of 12 bits or more (the CAC's,
// UDCH's or a FACCH1's) confirms it at once; if only the SACCH's 6 bits pass (a voice frame without a
// FACCH1 has no more) the next frame's sync word, exactly 192 symbols on, has to as well. Noise
// passes a FACCH1's CRC about twice an hour, so a frame whose symbols are off their levels is taken on
// the longer CRCs alone. Up to NXDN_MAX_CANDIDATES are open at a time, so a false one does not hide
// the real one.
//   In frame: a flywheel. A frame is good if its sync word is where it is expected and its link
// header is valid, if its symbols are on their levels (NXDN_MAX_LEVEL_ERROR), or if a CRC of 12 bits
// or more passes; a good frame is delivered and moves the flywheel's timing, level and carrier 0.3 of
// the way to what it read. After NXDN_LOSS_FRAMES bad frames in a row the lock is lost (1-A 5.3:
// sync is lost after missing syncs). While frames are bad the search runs beside the flywheel, for a
// transmitter that keyed up with another timing.
//   The carrier read at a lock, and then 0.3 of each good frame's, goes to the receiver as the
// frequency correction (the carrier handler), so the receiver's own block estimate, which reads the
// centroid of the spectrum, is not needed in frame.
//
// The numbers: the thresholds and the level error were set on generated signals and on recordings
// (the level error of noise is about 1.06, of a frame at 6 dB Es/N0 about 0.65, of a clean one 0.13).

// std::min and std::clamp's comparisons, NaN included
static inline float minf(float a,float b){ return b < a ? b : a; }
static inline float clampf(float v,float lo,float hi){ return v < lo ? lo : hi < v ? hi : v; }
static inline double clamp(double v,double lo,double hi){ return v < lo ? lo : hi < v ? hi : v; }

// ---------------- the link header ----------------

// 1-A table 5.2-1. The control channel's outbound CAC is functional type 0 with any option but 3;
// inbound, type 1 is the long CAC and 3 the short one. Elsewhere the functional type is the USC: 0 the
// non-superframe SACCH (option 0 only: both halves FACCH1), 1 the UDCH (option 3) or FACCH2 (0), 2 the
// superframe SACCH (the option says which halves are voice), 3 the superframe SACCH with idle halves
enum nxdn_kind nxdn_lich_kind(struct nxdn_lich l){
  int const functional = nxdn_lich_functional(l), option = nxdn_lich_option(l);
  if(nxdn_lich_rf(l) == NXDN_RF_CONTROL){
    if(nxdn_lich_outbound(l))
      return functional == 0 && option != 3 ? NXDN_KIND_CAC : NXDN_KIND_RESERVED;
    if(functional == 1)
      return NXDN_KIND_LONG_CAC;
    return functional == 3 ? NXDN_KIND_SHORT_CAC : NXDN_KIND_RESERVED;
  }
  switch(functional){
  case 0:
    return option == 0 ? NXDN_KIND_SACCH_SINGLE : NXDN_KIND_RESERVED;
  case 1:
    return option == 3 ? NXDN_KIND_UDCH : option == 0 ? NXDN_KIND_FACCH2 : NXDN_KIND_RESERVED;
  case 2:
    return NXDN_KIND_SACCH_SUPERFRAME;
  default:
    return option == 0 ? NXDN_KIND_SACCH_IDLE : NXDN_KIND_RESERVED;
  }
}
bool nxdn_lich_idle(struct nxdn_lich l){
  return nxdn_lich_rf(l) == NXDN_RF_CONTROL && nxdn_lich_outbound(l) && nxdn_lich_option(l) == 1;
}
// Steal flag (table 5.2-1): 11 both halves voice, 10 the second half FACCH1, 01 the first, 00 both
bool nxdn_lich_half_is_voice(struct nxdn_lich l,int half){
  return nxdn_lich_kind(l) == NXDN_KIND_SACCH_SUPERFRAME && ((nxdn_lich_option(l) >> (half == 0 ? 1 : 0)) & 1) != 0;
}
bool nxdn_lich_valid(struct nxdn_lich l){
  return l.parity_valid && nxdn_lich_kind(l) != NXDN_KIND_RESERVED;
}
char const *nxdn_kind_name(enum nxdn_kind kind){
  switch(kind){
  case NXDN_KIND_CAC: return "CAC";
  case NXDN_KIND_LONG_CAC: return "long CAC";
  case NXDN_KIND_SHORT_CAC: return "short CAC";
  case NXDN_KIND_SACCH_SINGLE: return "SACCH";
  case NXDN_KIND_SACCH_SUPERFRAME: return "SACCH superframe";
  case NXDN_KIND_SACCH_IDLE: return "SACCH idle";
  case NXDN_KIND_UDCH: return "UDCH";
  case NXDN_KIND_FACCH2: return "FACCH2";
  case NXDN_KIND_RESERVED: break;
  }
  return "reserved";
}
char const *nxdn_rf_name(enum nxdn_rf rf){
  switch(rf){
  case NXDN_RF_CONTROL: return "RCCH";
  case NXDN_RF_TRAFFIC: return "RTCH";
  case NXDN_RF_CONVENTIONAL: return "RDCH";
  case NXDN_RF_COMPOSITE: return "RTCH_C";
  }
  return "?";
}

struct nxdn_sr nxdn_sr_of(struct nxdn_block const *b){
  struct nxdn_sr const s = { (uint8_t)nxdn_block_field(b,0,2), (uint8_t)nxdn_block_field(b,2,6) };
  return s;
}

// ---------------- the frame split ----------------

// The LICH and payload symbols are descrambled here. A symbol's first bit is its sign (0 for +1 and
// +3) and its second says outer (1 for +3 and -3), so the soft values are the level itself, clamped at
// +-2 so one wild symbol cannot outweigh a whole path, and 2 - |level|, clamped at +-1
void nxdn_frame_soft(float soft[NXDN_PAYLOAD_BITS],float const symbols[NXDN_FRAME_SYMBOLS]){
  uint8_t scramble[NXDN_SCRAMBLED_SYMBOLS];
  nxdn_scrambler(scramble);
  for(int i=0; i < NXDN_PAYLOAD_BITS / 2; i++){
    int const k = NXDN_LICH_SYMBOLS + i;
    float const v = scramble[k] ? -symbols[NXDN_SYNC_SYMBOLS + k] : symbols[NXDN_SYNC_SYMBOLS + k];
    soft[2*i] = clampf(v,-2.0f,2.0f);
    soft[2*i+1] = clampf(2.0f - fabsf(v),-1.0f,1.0f);
  }
}

void nxdn_split_frame(struct nxdn_frame *f,float const symbols[NXDN_FRAME_SYMBOLS]){
  assert(f != NULL && symbols != NULL);
  memset(f,0,sizeof *f);
  uint8_t scramble[NXDN_SCRAMBLED_SYMBOLS];
  nxdn_scrambler(scramble);
  // The LICH: one bit a symbol, its sign (1-A figure 4.5-7)
  uint8_t lich = 0;
  for(int i=0; i < NXDN_LICH_SYMBOLS; i++){
    float const v = scramble[i] ? -symbols[NXDN_SYNC_SYMBOLS + i] : symbols[NXDN_SYNC_SYMBOLS + i];
    lich = (uint8_t)((lich << 1) | (v < 0 ? 1 : 0));
  }
  f->lich.value = lich >> 1;
  f->lich.parity_valid = nxdn_lich_parity(f->lich.value) == (lich & 1);
  f->kind = nxdn_lich_kind(f->lich);

  float soft[NXDN_PAYLOAD_BITS];
  nxdn_frame_soft(soft,symbols);
  switch(f->kind){
  case NXDN_KIND_CAC:
    nxdn_decode_block(&f->block,&Nxdn_cac,soft);
    f->has_block = true;
    break;
  case NXDN_KIND_LONG_CAC:
    nxdn_decode_block(&f->block,&Nxdn_long_cac,soft);
    f->has_block = true;
    break;
  case NXDN_KIND_SHORT_CAC:
    nxdn_decode_block(&f->block,&Nxdn_short_cac,soft);
    f->has_block = true;
    break;
  case NXDN_KIND_UDCH:
  case NXDN_KIND_FACCH2:
    nxdn_decode_block(&f->block,&Nxdn_udch,soft);
    f->has_block = true;
    break;
  case NXDN_KIND_SACCH_SINGLE:
  case NXDN_KIND_SACCH_SUPERFRAME:
  case NXDN_KIND_SACCH_IDLE:
    nxdn_decode_block(&f->block,&Nxdn_sacch,soft);
    f->has_block = true;
    if(f->kind == NXDN_KIND_SACCH_IDLE)
      break;
    for(int half=0; half < 2; half++){
      float const *bits = soft + Nxdn_sacch.coded_bits + half * NXDN_VOICE_HALF_BITS;
      if(!nxdn_lich_half_is_voice(f->lich,half)){
	nxdn_decode_block(&f->facch1[half],&Nxdn_facch1,bits);
	f->has_facch1[half] = true;
	continue;
      }
      float confidence = 0;
      for(int i=0; i < NXDN_VOICE_HALF_BITS; i++){
	f->voice[half][i] = bits[i] < 0 ? 1 : 0;
	confidence += minf(fabsf(bits[i]),1.0f);
      }
      f->has_voice[half] = true;
      f->voice_confidence[half] = confidence / NXDN_VOICE_HALF_BITS;
    }
    break;
  case NXDN_KIND_RESERVED:
    break;
  }
}

// ---------------- SACCH superframes ----------------

void nxdn_sacch_reset(struct nxdn_sacch_assembler *a){
  assert(a != NULL);
  memset(a,0,sizeof *a);
  a->next = -1;
}

bool nxdn_sacch_add(struct nxdn_sacch_assembler *a,struct nxdn_block const *sacch,uint64_t number,
                    uint8_t out[NXDN_SACCH_MESSAGE_OCTETS]){
  assert(a != NULL && sacch != NULL);
  if(!sacch->crc_valid){
    a->next = -1;
    return false;
  }
  struct nxdn_sr const sr = nxdn_sr_of(sacch);
  int const quarter = nxdn_sr_quarter(sr);
  if(quarter == 0){
    a->next = 0;
    memset(a->octets,0,sizeof a->octets);
  } else if(quarter != a->next || number != a->frame + 1 || sr.ran != a->ran){
    a->next = -1;
    return false;
  }
  for(int i=0; i < 18; i++){
    if(sacch->bits[8 + i] == 0)
      continue;
    int const bit = 18 * quarter + i;
    a->octets[bit / 8] |= (uint8_t)(0x80 >> (bit % 8));
  }
  a->next = quarter + 1;
  a->frame = number;
  a->ran = sr.ran;
  if(a->next < 4)
    return false;
  a->next = -1;
  if(out != NULL)
    memcpy(out,a->octets,sizeof a->octets);
  return true;
}

// ---------------- the framer ----------------

enum {
  Ring = 4096,          // a power of two: five frames
  Origin = 1024,        // the first sample's number: positions before it are in the ring, as 0
  Frame_samples = NXDN_FRAME_SYMBOLS * NXDN_SAMPLES_PER_SYMBOL,
  Sync_span = (NXDN_SYNC_SYMBOLS - 1) * NXDN_SAMPLES_PER_SYMBOL,
};
static float const Sync_energy = 74.0f;   // of the sync word, whose mean is 0
static float const Min_level = 0.5f;      // levels a sync word is believed at, relative to nominal
static float const Max_level = 1.5f;
static double const Slope_span = 0.5;     // samples each side, for the slope in the timing fit
static double const Timing_gain = 0.3;
static float const Level_gain = 0.3f;
static float const Afc_gain = 0.3f;

struct candidate {
  double start;         // the sync word's first symbol, in samples
  float gain,offset;
  bool has_first;       // read, waiting for the next sync word
  struct nxdn_received first;
  uint64_t due;
};
struct sync_fit {
  float quality,gain,offset;
};

struct nxdn_framer {
  struct nxdn_framer_config config;
  struct nxdn_framer_handlers handlers;
  float ring[Ring];
  uint64_t count;
  float peak_quality;
  uint64_t peak;
  struct candidate candidates[NXDN_MAX_CANDIDATES];
  int ncandidates;
  // The flywheel: the next frame's start, and the carrier's level and offset
  bool locked;
  double start;
  uint64_t due;
  uint64_t number;
  float gain,offset;
  int bad;
  struct nxdn_framer_counters counters;
  struct nxdn_received scratch;
};

struct nxdn_framer *create_nxdn_framer(struct nxdn_framer_config const *config,struct nxdn_framer_handlers const *handlers){
  assert(config != NULL);
  if(!(config->samprate > 0) || !(config->hz_per_unit > 0) || !(config->delay >= 0))
    return NULL;
  struct nxdn_framer *fr = calloc(1,sizeof *fr);
  if(fr == NULL)
    return NULL;
  fr->config = *config;
  if(!(fr->config.sync_threshold > 0))
    fr->config.sync_threshold = NXDN_SYNC_THRESHOLD;
  if(handlers != NULL)
    fr->handlers = *handlers;
  fr->count = Origin;
  fr->peak_quality = -1.0f;
  fr->gain = 1.0f;
  return fr;
}
void delete_nxdn_framer(struct nxdn_framer *fr){
  free(fr);
}
bool nxdn_framer_locked(struct nxdn_framer const *fr){
  return fr->locked;
}
uint64_t nxdn_framer_samples(struct nxdn_framer const *fr){
  return fr->count - Origin;
}
struct nxdn_framer_counters nxdn_framer_counters(struct nxdn_framer const *fr){
  return fr->counters;
}

// The input at a position between samples (cubic)
static float at(struct nxdn_framer const *fr,double position){
  double const whole = floor(position);
  uint64_t const i = (uint64_t)whole;
  float const u = (float)(position - whole);
  float const a = fr->ring[(i - 1) & (Ring - 1)], b = fr->ring[i & (Ring - 1)];
  float const c = fr->ring[(i + 1) & (Ring - 1)], d = fr->ring[(i + 2) & (Ring - 1)];
  return -u * (u - 1.0f) * (u - 2.0f) / 6.0f * a + (u + 1.0f) * (u - 1.0f) * (u - 2.0f) / 2.0f * b -
    (u + 1.0f) * u * (u - 2.0f) / 2.0f * c + (u + 1.0f) * u * (u - 1.0f) / 6.0f * d;
}

// 10 symbols against the sync word: the correlation coefficient (quality, -1 when the level is not
// believable), and the level and offset by least squares
static struct sync_fit fit_sync(float const v[NXDN_SYNC_SYMBOLS]){
  float mean = 0.0f, product = 0.0f, square = 0.0f;
  for(int i=0; i < NXDN_SYNC_SYMBOLS; i++){
    mean += v[i];
    product += v[i] * (float)Nxdn_frame_sync[i];
    square += v[i] * v[i];
  }
  mean /= (float)NXDN_SYNC_SYMBOLS;
  float const energy = square - (float)NXDN_SYNC_SYMBOLS * mean * mean;
  struct sync_fit fit = { -1.0f, product / Sync_energy, mean };
  if(energy > 0.0f && fit.gain >= Min_level && fit.gain <= Max_level)
    fit.quality = product / sqrtf(Sync_energy * energy);
  return fit;
}
static struct sync_fit sync_at(struct nxdn_framer const *fr,double start){
  float v[NXDN_SYNC_SYMBOLS];
  for(int i=0; i < NXDN_SYNC_SYMBOLS; i++)
    v[i] = at(fr,start + i * NXDN_SAMPLES_PER_SYMBOL);
  return fit_sync(v);
}
// The best of the positions within 'reach' samples of *start, in quarter samples; moves *start there
static struct sync_fit refine_sync(struct nxdn_framer const *fr,double *start,double reach){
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

// Reads the 192 symbols from *start: their level, carrier and timing by least squares on their
// decisions, two passes. *start moves by the timing found, by no more than 'reach' samples
static void read_frame(struct nxdn_framer const *fr,struct nxdn_received *r,double *start,float *gain,float *offset,double reach){
  memset(r,0,sizeof *r);
  double const first = *start;
  float x[NXDN_FRAME_SYMBOLS],d[NXDN_FRAME_SYMBOLS];
  for(int pass=0; pass < 2; pass++){
    double sd = 0.0, sx = 0.0, sdd = 0.0, sdx = 0.0;
    for(int i=0; i < NXDN_FRAME_SYMBOLS; i++){
      // (a click of the discriminator counts for no more than an outer symbol)
      x[i] = clampf(at(fr,*start + i * NXDN_SAMPLES_PER_SYMBOL),*offset - 4.0f * *gain,*offset + 4.0f * *gain);
      d[i] = i < NXDN_SYNC_SYMBOLS ? (float)Nxdn_frame_sync[i] : decide((x[i] - *offset) / *gain);
      sd += d[i];
      sx += x[i];
      sdd += d[i] * d[i];
      sdx += d[i] * x[i];
    }
    double const variance = sdd - sd * sd / NXDN_FRAME_SYMBOLS;
    if(variance > NXDN_FRAME_SYMBOLS){ // (half of what a frame has)
      double const g = (sdx - sd * sx / NXDN_FRAME_SYMBOLS) / variance;
      if(g >= Min_level && g <= Max_level){
	*gain = (float)g;
	*offset = (float)((sx - g * sd) / NXDN_FRAME_SYMBOLS);
      }
    }
    double slopes = 0.0, errors = 0.0;
    for(int i=0; i < NXDN_FRAME_SYMBOLS; i++){
      double const position = *start + i * NXDN_SAMPLES_PER_SYMBOL;
      double const slope = (at(fr,position + Slope_span) - at(fr,position - Slope_span)) / (2.0 * Slope_span);
      slopes += slope * slope;
      errors += slope * (x[i] - (*gain * d[i] + *offset));
    }
    if(slopes > 0.0)
      *start = clamp(*start - errors / slopes,first - reach,first + reach);
  }
  double error = 0.0;
  for(int i=0; i < NXDN_FRAME_SYMBOLS; i++){
    r->symbols[i] = (at(fr,*start + i * NXDN_SAMPLES_PER_SYMBOL) - *offset) / *gain;
    float const e = clampf(r->symbols[i],-4.0f,4.0f) -
      (i < NXDN_SYNC_SYMBOLS ? (float)Nxdn_frame_sync[i] : decide(r->symbols[i]));
    error += e * e;
  }
  r->level_error = (float)sqrt(error / NXDN_FRAME_SYMBOLS);
  r->carrier = *offset * fr->config.hz_per_unit;
  r->deviation = 3.0f * *gain * fr->config.hz_per_unit;
  r->time = (*start - (double)Origin - fr->config.delay) / fr->config.samprate;
  nxdn_split_frame(&r->frame,r->symbols);
}

static bool has_sacch(struct nxdn_frame const *f){
  return f->kind == NXDN_KIND_SACCH_SINGLE || f->kind == NXDN_KIND_SACCH_SUPERFRAME || f->kind == NXDN_KIND_SACCH_IDLE;
}
static bool block_crc_valid(struct nxdn_frame const *f){
  return f->has_block && f->block.crc_valid;
}
// A valid link header, and a CRC of 12 bits or more that passed
static bool proven(struct nxdn_frame const *f){
  if(!nxdn_lich_valid(f->lich))
    return false;
  for(int half=0; half < 2; half++)
    if(f->has_facch1[half] && f->facch1[half].crc_valid)
      return true;
  return !has_sacch(f) && block_crc_valid(f);
}

static uint64_t due_after(double start,int symbols){
  return (uint64_t)ceil(start) + (uint64_t)(symbols * NXDN_SAMPLES_PER_SYMBOL) + 4;
}

static void deliver(struct nxdn_framer *fr,struct nxdn_received *r){
  r->number = fr->number;
  fr->counters.frames++;
  if(fr->handlers.frame != NULL)
    fr->handlers.frame(fr->handlers.arg,r);
}
static void advance(struct nxdn_framer *fr){
  fr->start += Frame_samples;
  fr->number++;
  fr->due = due_after(fr->start,NXDN_FRAME_SYMBOLS - 1);
}
static void set_locked(struct nxdn_framer *fr,bool locked){
  if(locked == fr->locked)
    return;
  fr->locked = locked;
  if(fr->handlers.lock != NULL)
    fr->handlers.lock(fr->handlers.arg,locked);
}
void nxdn_framer_restart(struct nxdn_framer *fr){
  fr->ncandidates = 0;
  fr->peak_quality = -1.0f;
  fr->bad = 0;
  set_locked(fr,false);
}
static void report_carrier(struct nxdn_framer *fr,float offset,float gain){
  if(fr->handlers.carrier != NULL)
    fr->handlers.carrier(fr->handlers.arg,offset * fr->config.hz_per_unit,gain);
}

// 'first' may be a candidate's, which this clears: it is copied first
static void lock(struct nxdn_framer *fr,double start,float gain,float offset,struct nxdn_received const *first){
  if(first != &fr->scratch)
    fr->scratch = *first;
  fr->ncandidates = 0;
  fr->peak_quality = -1.0f;
  fr->start = start;
  fr->gain = gain;
  fr->offset = offset;
  fr->bad = 0;
  fr->number += 2; // not the frame after the last one
  fr->counters.locks++;
  set_locked(fr,true);
  report_carrier(fr,offset,1.0f);
  deliver(fr,&fr->scratch);
  advance(fr);
}

// The last 10 symbols ending at sample n, at the samples' own four timings
static void search(struct nxdn_framer *fr,uint64_t n){
  float v[NXDN_SYNC_SYMBOLS];
  for(int i=0; i < NXDN_SYNC_SYMBOLS; i++)
    v[i] = fr->ring[(n - (uint64_t)(Sync_span - i * NXDN_SAMPLES_PER_SYMBOL)) & (Ring - 1)];
  float const quality = fit_sync(v).quality;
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
  c.due = due_after(c.start,NXDN_FRAME_SYMBOLS - 1);
  fr->counters.candidates++;
  for(int i=0; i < fr->ncandidates; i++){
    // (the second sync word of one that is open: that one waits for it)
    struct candidate const *other = &fr->candidates[i];
    double const frames = (c.start - other->start) / Frame_samples;
    if(other->has_first && fabs(frames - 1.0) * Frame_samples < NXDN_SAMPLES_PER_SYMBOL / 2.0)
      return;
  }
  if(fr->ncandidates >= NXDN_MAX_CANDIDATES){
    memmove(&fr->candidates[0],&fr->candidates[1],(size_t)(fr->ncandidates - 1) * sizeof fr->candidates[0]);
    fr->ncandidates--;
  }
  struct candidate *slot = &fr->candidates[fr->ncandidates++];
  slot->start = c.start;
  slot->gain = c.gain;
  slot->offset = c.offset;
  slot->has_first = false;
  slot->due = c.due;
}

// A candidate's frame is in, or the sync word after it. False: it is not one (or the lock has it now)
static bool follow_candidate(struct nxdn_framer *fr,int index){
  struct candidate *c = &fr->candidates[index];
  if(!c->has_first){
    struct nxdn_received *r = &fr->scratch;
    read_frame(fr,r,&c->start,&c->gain,&c->offset,1.0);
    r->sync_found = true;
    if(!nxdn_lich_valid(r->frame.lich))
      return false;
    // (noise passes a FACCH1's 12 bits about twice an hour, so only the longer CRCs stand without the level)
    if(r->level_error > NXDN_MAX_LEVEL_ERROR && (has_sacch(&r->frame) || !block_crc_valid(&r->frame)))
      return false;
    if(!proven(&r->frame)){
      if(!block_crc_valid(&r->frame))
	return false;
      c->first = *r;
      c->has_first = true;
      c->due = due_after(c->start + Frame_samples,NXDN_SYNC_SYMBOLS - 1);
      return true;
    }
    lock(fr,c->start,c->gain,c->offset,r);
    return true;
  }
  double start = c->start + Frame_samples;
  struct sync_fit const second = refine_sync(fr,&start,1.0);
  if(second.quality < NXDN_SECOND_SYNC_THRESHOLD || fabsf(second.gain / c->gain - 1.0f) > 0.3f)
    return false;
  lock(fr,c->start,c->gain,c->offset,&c->first);
  return true;
}

// The flywheel's next frame is in
static void next_frame(struct nxdn_framer *fr){
  double start = fr->start;
  float gain = fr->gain, offset = fr->offset;
  double sync_start = fr->start;
  struct sync_fit const sync = refine_sync(fr,&sync_start,1.0);
  struct nxdn_received *r = &fr->scratch;
  read_frame(fr,r,&start,&gain,&offset,1.0);
  r->sync_found = sync.quality >= NXDN_TRACKING_SYNC_THRESHOLD;
  bool const good = (r->sync_found && nxdn_lich_valid(r->frame.lich)) || r->level_error <= NXDN_MAX_LEVEL_ERROR
    || proven(&r->frame);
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
  if(++fr->bad < NXDN_LOSS_FRAMES)
    return;
  fr->bad = 0;
  set_locked(fr,false);
}

void nxdn_framer_sample(struct nxdn_framer *fr,float units){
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
