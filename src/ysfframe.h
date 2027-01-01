// YSF frames: the framer, which finds frames in the receiver's matched-filtered frequency and
// reads each one's timing, level and carrier from its own symbols, and checks its FICH. The
// framer of nxdnframe.c, for YSF's 480-symbol frames. ysfframe.c has the theory
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (YSF)
// Adapted from nxdnframe.h (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later)
#ifndef _YSFFRAME_H
#define _YSFFRAME_H 1

#include <stdbool.h>
#include <stdint.h>

#include "ysffec.h"

// Its input: the matched-filtered frequency at 4 samples a symbol, in units of an inner symbol's
// nominal deviation (+-1, +-3 for the four symbols on a carrier at the centre), on the stream's own
// scale: a frequency correction applied ahead of the discriminator is added back, so the carrier's
// offset shows in the input as itself
enum { YSF_SAMPLES_PER_SYMBOL = 4 };
#define YSF_SYNC_THRESHOLD 0.80f          // correlation with the sync word that opens a candidate
#define YSF_SECOND_SYNC_THRESHOLD 0.70f   // exactly a frame after one
#define YSF_TRACKING_SYNC_THRESHOLD 0.60f // where the flywheel expects it
#define YSF_MAX_LEVEL_ERROR 0.65f         // above this a frame's symbols are not on their levels
enum {
  YSF_LOSS_FRAMES = 5,                    // bad frames in a row that end the frame lock (half a second)
  YSF_MAX_CANDIDATES = 8,
};

// A frame as the framer read it
struct ysf_received {
  float symbols[YSF_FRAME_SYMBOLS];   // levels, +-1 and +-3 nominal, the sync word first
  float soft[2 * YSF_FRAME_SYMBOLS];  // ysf_soft_bits() of them
  uint8_t bits[2 * YSF_FRAME_SYMBOLS];// and their hard decisions
  struct ysf_fich fich;
  uint64_t number;    // counts the carrier's frames, lost ones too; jumps by 2 at each lock
  double time;        // seconds of signal from the framer's first sample to the frame's first symbol on the air
  bool sync_found;
  float carrier;      // Hz, the carrier's offset from the stream's centre
  float deviation;    // Hz, of the outer symbols
  float level_error;  // rms distance of the symbols from their levels; 1 is the distance to a threshold
};

struct ysf_framer_config {
  double samprate;    // Hz, 4 samples a symbol
  float hz_per_unit;  // an inner symbol's nominal deviation, Hz: the input's unit
  double delay;       // samples from a symbol on the air to its centre at the framer's input
  float sync_threshold; // 0: YSF_SYNC_THRESHOLD
};
// What the framer tells its owner. All are called from ysf_framer_sample()
struct ysf_framer_handlers {
  void *arg;
  void (*frame)(void *arg,struct ysf_received const *r);
  // Frame sync acquired (before its first frame) or lost (after its last)
  void (*lock)(void *arg,bool locked);
  // The carrier a frame was read at (Hz), and how much of the way to move the frequency correction
  // to it (1 at a lock, less in frame)
  void (*carrier)(void *arg,float hz,float gain);
};
struct ysf_framer_counters {
  uint64_t candidates;  // sync words the search saw
  uint64_t locks;
  uint64_t frames;      // delivered
  uint64_t bad_frames;  // in lock, not delivered
};
struct ysf_framer;
struct ysf_framer *create_ysf_framer(struct ysf_framer_config const *config,struct ysf_framer_handlers const *handlers);
void delete_ysf_framer(struct ysf_framer *fr);
void ysf_framer_sample(struct ysf_framer *fr,float units); // one sample of the input
bool ysf_framer_locked(struct ysf_framer const *fr);
// Samples were lost before the next one: the frame lock (the lock handler is told) and the open
// candidates are dropped, and the search starts again
void ysf_framer_restart(struct ysf_framer *fr);
uint64_t ysf_framer_samples(struct ysf_framer const *fr);  // taken so far
struct ysf_framer_counters ysf_framer_counters(struct ysf_framer const *fr);

#endif
