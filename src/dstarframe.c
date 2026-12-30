// D-STAR framer (see dstarframe.h)
// Copyright 2026, Chris Hanson
//
// Theory of operation
//
// A transmission is a preamble (1010...), the header sync (15 bits), the radio header (660 bits),
// then voice frames of 96 bits, 20 ms each, until the end pattern (48 bits) in place of a frame. The
// first voice frame, and every 21st after it, carries the frame sync (24 bits) in its slow data; the
// others carry slow data, scrambled. Nothing else marks a frame, so a frame is found by counting
// bits from a sync.
//
// The slicer. Each symbol less the DC (what is left of the carrier offset after the receiver's
// frequency loop) is a 1 if positive. Without a lock the DC is the symbols' own average and the
// amplitude their average distance from it (a step of Acquire_gain a symbol, so about 16 symbols):
// the preamble's 1010 and the scrambled header average to nothing, whatever the noise before them
// left. In a lock both follow the decisions instead (a step of Track_gain): the decision's nominal
// value, +-amplitude, is what the symbol should have been, and the difference is taken as offset,
// which unscrambled voice bits do not bias. (Decisions alone cannot acquire: an offset larger than
// the amplitude slices every bit alike, and the error then averages to nothing.) Both are clamped.
//
// The header. A header sync with up to Header_sync_errors wrong, locked or not, starts a candidate, and the 660 bits
// after it are decoded when they have come, from a ring of the slicer's soft values: up to
// Candidates at a time, as a false sync in the noise or the preamble must not hide the real one just
// after it. A header is taken if it passes its CRC and its code is near enough what was received
// (Header_metric: random bits, which pass a CRC one time in 65,536, are far from any codeword).
//
// The lock. Found by a radio header (the first frame then ends 96 bits after the header; a header
// in a lock starts it again there, a new transmission after one whose end was lost), or, joining a transmission late, by two frame syncs 2016 bits apart (one, which a run
// of voice bits can match now and then, is not enough). Held by counting: each frame is delivered
// at its last bit, and at the place of a frame 0 the sync is looked for within Sync_window bits
// either side, the best match with up to Sync_errors wrong taken, and the count set from it; a
// frame 0 whose sync was not seen is delivered as counted. More than Max_missed missed in a row
// lose the lock. So do Max_noisy frames in a row that look like noise (the signal gone without its
// end pattern, to noise or a repeater's unmodulated carrier, which counting alone would take up to
// three superframes, 1.3 s, of noise as voice, to see): the AMBE's second Golay word needing 3 or
// more corrections, which noise nearly always does (Golay(23,12) is perfect: every word is within 3
// of a codeword, and most of them exactly 3) and a signal of any use nearly never. The second, as
// its mask, made from the first word's data, turns the runs of one bit that a carrier slices to
// (all zeros and all ones are both codewords) into a word as far from one as noise. But a
// transmitter may also slip: an IC-705 was seen to drop 5 bits mid-transmission, after which every
// frame counted is off and looks like noise. So the noisy frames start a hunt, not a loss: no frame
// is delivered until the next frame 0, whose sync is looked for Hunt_window bits either side with up
// to Hunt_errors wrong (fewer than Sync_errors, the window being wider); found, the count goes on
// from it (the frames between were lost), and not found, the lock is lost there, up to a superframe
// (0.42 s) after the signal went. Any frame 0 whose sync isn't within Sync_window is looked for so
// too, as a slip's frames need not look like noise (silence's repeated frames, misaligned, may
// not). And the end pattern (up to End_errors wrong where a frame should
// start, exact anywhere else) ends it. Either polarity is accepted: a header or a sync found inverted
// says the signal is inverted, and from then the bits are taken so.

#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "dstarframe.h"

static float const Acquire_gain = 1.0f / 16;
static float const Track_gain = 0.004f;
static float const Amp_min = 0.3f,Amp_max = 2.0f,Dc_max = 1.0f;
enum {
  Sync_window = 2,        // bits either side of where a frame 0 sync is due
  Sync_errors = 3,
  End_errors = 4,
  Max_missed = 2,         // frame syncs missed in a row, still locked
  Max_noisy = 3,          // frames that look like noise in a row: a hunt for the next sync from the last
  Hunt_window = 12,       // bits either side of where the frame 0 sync is due, hunting
  Hunt_errors = 2,
  Superframe_bits = DSTAR_SUPERFRAME * DSTAR_FRAME_BITS,
  Ring = 256,             // hard bits kept (a power of two, more than a frame and the window)
  Header_sync_errors = 1,
  Header_metric = 66,     // bits of the 660 the header's code may differ from what was received
  Candidates = 4,         // headers being taken at once
  Soft_ring = 1024,       // soft values kept (a power of two, more than a header)
};

struct dstar_framer {
  dstar_frame_handler frame;
  dstar_lock_handler lock;
  void *arg;
  float dc,amp;
  uint64_t count;               // symbols taken
  uint64_t reg;                 // the last 64 hard bits, the newest in bit 0
  uint8_t ring[Ring];           // hard bits by count
  double last_time;
  // Headers after header syncs: their last bit's count (0: none) and polarity
  float soft[Soft_ring];        // the slicer's soft values by count
  uint64_t candidate_end[Candidates];
  bool candidate_invert[Candidates];
  // Hunting: a frame sync seen, the next due at pending_at
  uint64_t pending_at;
  bool pending_invert;
  // Locked
  bool locked;
  bool invert;
  uint64_t number;              // frames delivered in this lock
  int index;                    // the next frame's place in the superframe
  uint64_t next_frame;          // count at the next frame's last bit (index != 0)
  uint64_t sync_due;            // count at frame 0's last bit, as counted
  int missed;
  int noisy;                    // frames in a row that looked like noise
  bool hunting;                 // since Max_noisy of them: no frame delivered until the next frame 0's sync
  uint32_t fs,fs_inv;
  uint64_t end,end_inv;
  uint16_t hs,hs_inv;
  struct dstar_framer_counters counters;
};

static uint64_t pattern(uint8_t const *bits,int n){
  uint64_t r = 0;
  for(int i=0; i < n; i++)
    r = r << 1 | bits[i];
  return r;
}

struct dstar_framer *create_dstar_framer(dstar_frame_handler frame,dstar_lock_handler lock,void *arg){
  struct dstar_framer *f = calloc(1,sizeof *f);
  if(f == NULL)
    return NULL;
  f->frame = frame;
  f->lock = lock;
  f->arg = arg;
  f->amp = 1;
  f->fs = (uint32_t)pattern(Dstar_frame_sync,DSTAR_FRAME_SYNC_BITS);
  f->fs_inv = ~f->fs & 0xffffff;
  f->end = pattern(Dstar_end,DSTAR_END_BITS);
  f->end_inv = ~f->end & 0xffffffffffffULL;
  f->hs = (uint16_t)pattern(Dstar_header_sync,DSTAR_HEADER_SYNC_BITS);
  f->hs_inv = (uint16_t)(~f->hs & 0x7fff);
  return f;
}
void delete_dstar_framer(struct dstar_framer *f){
  free(f);
}
bool dstar_framer_locked(struct dstar_framer const *f){
  return f->locked;
}
float dstar_framer_carrier(struct dstar_framer const *f){
  return f->dc;
}
struct dstar_framer_counters dstar_framer_counters(struct dstar_framer const *f){
  return f->counters;
}

static void set_lock(struct dstar_framer *f,bool locked){
  if(f->locked == locked)
    return;
  f->locked = locked;
  if(locked)
    f->counters.locks++;
  else
    f->counters.losses++;
  if(f->lock != NULL)
    f->lock(f->arg,locked);
}
static void drop_candidates(struct dstar_framer *f){
  memset(f->candidate_end,0,sizeof f->candidate_end);
}
void dstar_framer_restart(struct dstar_framer *f){
  drop_candidates(f);
  f->pending_at = 0;
  f->reg = 0;
  set_lock(f,false);
}

// The frame whose last bit came at count 'at'. False if it looked like noise once too often: not
// delivered, and a hunt for the next frame 0's sync started
static bool deliver(struct dstar_framer *f,uint64_t at,int index,bool sync_found,int sync_errors){
  struct dstar_received r;
  memset(&r,0,sizeof r);
  r.kind = DSTAR_VOICE;
  r.time = f->last_time - (double)(f->count - at) / DSTAR_SYMBOL_RATE;
  r.number = f->number++;
  r.index = index;
  r.sync_found = sync_found;
  r.sync_errors = sync_errors;
  for(int i=0; i < DSTAR_FRAME_BITS; i++)
    r.bits[i] = (uint8_t)(f->ring[(at - DSTAR_FRAME_BITS + (uint64_t)i) % Ring] ^ (f->invert ? 1 : 0));
  r.inverted = f->invert;
  r.level = f->amp;
  r.carrier = f->dc;
  struct dstar_ambe a;
  dstar_ambe_decode(&a,r.bits);
  if(a.errors[1] >= DSTAR_NOISY_ERRORS && !sync_found){
    if(++f->noisy >= Max_noisy){
      int const skipped = (index == 0 ? DSTAR_SUPERFRAME : DSTAR_SUPERFRAME - index) - 1; // to frame 0
      f->hunting = true;
      f->counters.hunts++;
      f->noisy = 0;
      f->index = 0;
      f->sync_due = at + (uint64_t)(skipped + 1) * DSTAR_FRAME_BITS;
      f->number += (uint64_t)skipped; // counted, though not delivered
      return false;
    }
  } else
    f->noisy = 0;
  f->counters.frames++;
  if(f->frame != NULL)
    f->frame(f->arg,&r);
  return true;
}

// Locked, by a header or a second frame sync
static void lock_at(struct dstar_framer *f,bool invert){
  f->invert = invert;
  f->number = 0;
  f->missed = 0;
  f->noisy = 0;
  f->hunting = false;
  f->pending_at = 0;
  drop_candidates(f);
  set_lock(f,true);
}

static int popcount64(uint64_t x){
  return __builtin_popcountll(x);
}

// The frame sync's errors in the 24 bits ending at count 'at' (still in the ring)
static int sync_errors_at(struct dstar_framer const *f,uint64_t at){
  uint32_t r = 0;
  for(int i=DSTAR_FRAME_SYNC_BITS; i > 0; i--)
    r = r << 1 | f->ring[(at - (uint64_t)i) % Ring];
  return popcount64(r ^ (f->invert ? f->fs_inv : f->fs));
}

// The best place for frame 0's sync within 'window' bits of where it is due: its errors, the place in
// *at (the nearest to where it was due, of equals)
static int best_sync(struct dstar_framer const *f,int window,uint64_t *at_out){
  int best = DSTAR_FRAME_SYNC_BITS + 1;
  uint64_t best_at = f->sync_due;
  for(uint64_t at = f->sync_due - (uint64_t)window; at <= f->sync_due + (uint64_t)window; at++){
    int const n = sync_errors_at(f,at);
    if(n < best || (n == best && llabs((long long)(at - f->sync_due)) < llabs((long long)(best_at - f->sync_due)))){
      best = n;
      best_at = at;
    }
  }
  *at_out = best_at;
  return best;
}

static void end_transmission(struct dstar_framer *f){
  f->counters.ends++;
  struct dstar_received r;
  memset(&r,0,sizeof r);
  r.kind = DSTAR_END;
  r.time = f->last_time;
  r.inverted = f->invert;
  r.level = f->amp;
  r.carrier = f->dc;
  if(f->frame != NULL)
    f->frame(f->arg,&r);
  set_lock(f,false);
}

void dstar_framer_symbol(struct dstar_framer *f,float x,double time){
  float const e = x - f->dc;
  uint8_t const bit = e > 0;
  if(f->locked){
    float const level = bit ? f->amp : -f->amp;
    f->dc += Track_gain * (e - level);
    f->amp += Track_gain * (fabsf(e) - f->amp);
  } else {
    f->dc += Acquire_gain * e;
    f->amp += Acquire_gain * (fabsf(e) - f->amp);
  }
  f->amp = f->amp < Amp_min ? Amp_min : f->amp > Amp_max ? Amp_max : f->amp;
  f->dc = f->dc < -Dc_max ? -Dc_max : f->dc > Dc_max ? Dc_max : f->dc;
  if(!isfinite(f->dc) || !isfinite(f->amp)){
    f->dc = 0;
    f->amp = 1;
  }
  f->ring[f->count % Ring] = bit;
  f->count++;
  f->counters.symbols++;
  f->reg = f->reg << 1 | bit;
  f->last_time = time;
  uint64_t const now = f->count; // the count at this bit

  f->soft[(now - 1) % Soft_ring] = e / f->amp;

  // Radio headers being taken: the first whose last bit this is
  for(int c=0; c < Candidates; c++){
    if(f->candidate_end[c] != now)
      continue;
    f->candidate_end[c] = 0;
    float in[DSTAR_HEADER_BITS];
    for(int i=0; i < DSTAR_HEADER_BITS; i++){
      float const x = f->soft[(now - DSTAR_HEADER_BITS + (uint64_t)i) % Soft_ring];
      in[i] = f->candidate_invert[c] ? -x : x;
    }
    struct dstar_received r;
    memset(&r,0,sizeof r);
    if(!dstar_header_decode(&r.header,in) || r.header.metric > Header_metric){
      f->counters.header_failures++;
      continue;
    }
    f->counters.headers++;
    r.kind = DSTAR_HEADER;
    r.time = time;
    r.inverted = f->candidate_invert[c];
    r.level = f->amp;
    r.carrier = f->dc;
    drop_candidates(f);
    lock_at(f,r.inverted);
    if(f->frame != NULL)
      f->frame(f->arg,&r);
    // The first voice frame (frame 0) follows
    f->index = 0;
    f->sync_due = now + DSTAR_FRAME_BITS;
    return;
  }

  // A header sync starts a header, if there is room for another; locked too, as a transmission may
  // follow one whose end was lost
  uint16_t const r15 = (uint16_t)(f->reg & 0x7fff);
  int const e_hs = popcount64(r15 ^ f->hs),e_inv = popcount64(r15 ^ f->hs_inv);
  if(e_hs <= Header_sync_errors || e_inv <= Header_sync_errors){
    for(int c=0; c < Candidates; c++){
      if(f->candidate_end[c] == 0){
        f->candidate_end[c] = now + DSTAR_HEADER_BITS;
        f->candidate_invert[c] = e_inv < e_hs;
        break;
      }
    }
  }

  if(f->locked){
    // The end: exact anywhere, or nearly where a frame would start
    uint64_t const r48 = f->reg & 0xffffffffffffULL;
    uint64_t const end = f->invert ? f->end_inv : f->end;
    uint64_t const frame_start = f->index == 0 ? f->sync_due - DSTAR_FRAME_BITS : f->next_frame - DSTAR_FRAME_BITS;
    if(r48 == end || (now == frame_start + DSTAR_END_BITS && popcount64(r48 ^ end) <= End_errors)){
      end_transmission(f);
      return;
    }
    if(f->index != 0){
      if(now == f->next_frame){
        if(!deliver(f,now,f->index,false,0))
          return;
        f->index = (f->index + 1) % DSTAR_SUPERFRAME;
        if(f->index == 0)
          f->sync_due = now + DSTAR_FRAME_BITS;
        else
          f->next_frame = now + DSTAR_FRAME_BITS;
      }
      return;
    }
    // Frame 0: decided once the wide window has passed, from the best place within Sync_window, or,
    // hunting or none there, within Hunt_window (a slip whose frames didn't look like noise, as
    // silence's repeated frames may not)
    if(now < f->sync_due + Hunt_window)
      return;
    int best = DSTAR_FRAME_SYNC_BITS + 1;
    uint64_t best_at = f->sync_due;
    if(!f->hunting)
      best = best_sync(f,Sync_window,&best_at);
    bool found = best <= Sync_errors;
    if(!found){
      best = best_sync(f,Hunt_window,&best_at);
      found = best <= Hunt_errors;
      if(found && best_at != f->sync_due)
        f->counters.slips++;
    }
    if(f->hunting){
      if(!found){
        f->counters.faded++;
        set_lock(f,false);
        return;
      }
      f->hunting = false;
    }
    if(found){
      f->counters.syncs++;
      f->missed = 0;
    } else {
      f->counters.missed_syncs++;
      if(++f->missed > Max_missed){
        set_lock(f,false);
        return;
      }
      best_at = f->sync_due;
    }
    if(!deliver(f,best_at,0,found,found ? best : 0))
      return;
    f->index = 1;
    f->next_frame = best_at + DSTAR_FRAME_BITS;
    if(f->next_frame <= now){ // (the window reached past it: deliver it now)
      if(!deliver(f,f->next_frame,1,false,0))
        return;
      f->index = 2;
      f->next_frame += DSTAR_FRAME_BITS;
    }
    return;
  }


  // A frame sync: the second, where it is due after the first, locks
  uint32_t const r24 = (uint32_t)(f->reg & 0xffffff);
  if(f->pending_at != 0){
    if(now >= f->pending_at - Sync_window && now <= f->pending_at + Sync_window
       && popcount64(r24 ^ (f->pending_invert ? f->fs_inv : f->fs)) <= Sync_errors){
      f->counters.syncs++;
      lock_at(f,f->pending_invert);
      deliver(f,now,0,true,popcount64(r24 ^ (f->invert ? f->fs_inv : f->fs)));
      f->index = 1;
      f->next_frame = now + DSTAR_FRAME_BITS;
      return;
    }
    if(now > f->pending_at + Sync_window)
      f->pending_at = 0;
  }
  if(f->pending_at == 0 && (r24 == f->fs || r24 == f->fs_inv)){
    f->counters.syncs++;
    f->pending_at = now + Superframe_bits;
    f->pending_invert = r24 != f->fs;
  }
}
