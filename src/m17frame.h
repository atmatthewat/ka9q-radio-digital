// M17 frames: the framer, which finds frames in the receiver's matched-filtered frequency and reads
// each one's timing, level and carrier from its own symbols, and the frame split, from 192 symbol
// levels to a decoded link setup, stream or packet frame. m17frame.c has the theory of operation
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (M17)
// Adapted from nxdnframe.h (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later)
#ifndef _M17FRAME_H
#define _M17FRAME_H 1

#include <stdbool.h>
#include <stdint.h>

#include "m17fec.h"

// One frame split and decoded
struct m17_frame {
  enum m17_kind kind;
  // M17_KIND_LSF
  uint8_t lsf[M17_LSF_BYTES];
  bool lsf_valid;               // its CRC passed
  // M17_KIND_STREAM
  struct m17_lich lich;
  uint16_t fn;                  // frame number: end of stream in bit 15
  uint8_t payload[M17_PAYLOAD_BYTES];
  // M17_KIND_PACKET: 25 bytes and the metadata byte
  uint8_t packet[M17_PACKET_CHUNK + 1];
  int errors;                   // coded bits the channel changed (LSF, stream payload, packet)
};
// 'symbols': the frame's 192 symbol levels, +-1 and +-3 nominal, the sync burst first. An EoT or BERT
// frame is not decoded
void m17_split_frame(struct m17_frame *f,enum m17_kind kind,float const symbols[M17_FRAME_SYMBOLS]);
// A stream frame's payload is not to be trusted beyond this many changed bits (of 272: about 12 %)
#define M17_MAX_STREAM_ERRORS 32

// ---------------- the framer ----------------

// Its input: the matched-filtered frequency at 4 samples a symbol, in units of an inner symbol's
// nominal deviation (+-1, +-3 for the four symbols on a carrier at the centre), on the stream's own
// scale: a frequency correction applied ahead of the discriminator is added back, so the carrier's
// offset shows in the input as itself
enum { M17_SAMPLES_PER_SYMBOL = 4 };

#define M17_SYNC_THRESHOLD 0.90f          // correlation with a sync burst that opens a candidate
#define M17_SECOND_SYNC_THRESHOLD 0.80f   // exactly a frame after one
#define M17_TRACKING_SYNC_THRESHOLD 0.70f // where the flywheel expects it
#define M17_MAX_LEVEL_ERROR 0.65f         // above this a frame's symbols are not on their levels
#define M17_MAX_LICH_CORRECTED 3          // a LICH that proves a stream frame corrected no more
#define M17_EOT_MATCH 0.85f               // of an EoT's symbols that must be its pattern's
enum {
  M17_LOSS_FRAMES = 6,                    // bad frames in a row that end the frame lock (240 ms)
  M17_MAX_CANDIDATES = 8,
};

// A frame as the framer read it
struct m17_received {
  struct m17_frame frame;
  float symbols[M17_FRAME_SYMBOLS]; // levels, +-1 and +-3 nominal, the sync burst first
  uint64_t number;    // counts the carrier's frames, lost ones too; jumps by 2 at each lock
  double time;        // seconds of signal from the framer's first sample to the frame's first symbol on the air
  bool sync_found;    // (an LSF whose burst alone was read is delivered too: a new transmission's start)
  float carrier;      // Hz, the carrier's offset from the stream's centre
  float deviation;    // Hz, of the outer symbols
  float level_error;  // rms distance of the symbols from their levels; 1 is the distance to a threshold
};

struct m17_framer_config {
  double samprate;    // Hz, 4 samples a symbol
  float hz_per_unit;  // an inner symbol's nominal deviation, Hz: the input's unit
  double delay;       // samples from a symbol on the air to its centre at the framer's input
  float sync_threshold; // 0: M17_SYNC_THRESHOLD
};

// What the framer tells its owner. All are called from m17_framer_sample()
struct m17_framer_handlers {
  void *arg;
  void (*frame)(void *arg,struct m17_received const *r);
  // Frame sync acquired (before its first frame) or lost (after its last, or after an EoT)
  void (*lock)(void *arg,bool locked);
  // The carrier a frame was read at (Hz), and how much of the way to move the frequency correction
  // to it (1 at a lock, less in frame)
  void (*carrier)(void *arg,float hz,float gain);
};

struct m17_framer_counters {
  uint64_t candidates;  // sync bursts the search saw
  uint64_t locks;
  uint64_t frames;      // delivered (EoTs included)
  uint64_t bad_frames;  // in lock, not delivered
  uint64_t eots;
};

struct m17_framer;
struct m17_framer *create_m17_framer(struct m17_framer_config const *config,struct m17_framer_handlers const *handlers);
void delete_m17_framer(struct m17_framer *fr);
void m17_framer_sample(struct m17_framer *fr,float units); // one sample of the input
bool m17_framer_locked(struct m17_framer const *fr);
// Samples were lost before the next one: the frame lock (the lock handler is told) and the open
// candidates are dropped, and the search starts again
void m17_framer_restart(struct m17_framer *fr);
uint64_t m17_framer_samples(struct m17_framer const *fr);  // taken so far
struct m17_framer_counters m17_framer_counters(struct m17_framer const *fr);

#endif
