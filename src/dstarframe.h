// D-STAR framer: symbols in (one soft value a bit, from the GMSK receiver), what the air carries out: the
// radio header, the voice frames counted from the slow data's sync, and the end of a transmission
// Copyright 2026, Chris Hanson
#ifndef _DSTARFRAME_H
#define _DSTARFRAME_H 1

#include <stdbool.h>
#include <stdint.h>

#include "dstarfec.h"

enum dstar_kind {
  DSTAR_HEADER = 0,   // a radio header that passed its CRC
  DSTAR_VOICE,        // a voice frame
  DSTAR_END,          // the end of a transmission
};

struct dstar_received {
  enum dstar_kind kind;
  double time;                     // seconds of signal at its last bit
  struct dstar_header header;      // DSTAR_HEADER
  // DSTAR_VOICE
  uint64_t number;                 // frames since the lock was found (the first is 0), those a hunt
                                   // skipped counted too
  int index;                       // its place from the last slow-data sync, 0-20 (0: the sync's own)
  bool sync_found;                 // index 0: its sync seen (else counted on from the last)
  int sync_errors;                 // index 0 with sync_found: bits of the sync that were wrong
  uint8_t bits[DSTAR_FRAME_BITS];  // the 72 AMBE bits, then the 24 slow-data bits, as sent
  bool inverted;                   // the signal's polarity was found inverted (bits[] are corrected)
  float level;                     // the symbols' amplitude, units of the nominal deviation
  float carrier;                   // Hz: the offset the slicer was removing (the receiver adds its own)
};

struct dstar_framer_counters {
  uint64_t symbols;
  uint64_t headers;           // that passed their CRC
  uint64_t header_failures;   // header syncs (up to one bit wrong) whose header failed: mostly chance
                              // matches, several a second in voice and noise
  uint64_t frames;
  uint64_t syncs;             // frame syncs seen where they were due (or found, hunting)
  uint64_t missed_syncs;
  uint64_t ends;
  uint64_t locks,losses;
  uint64_t hunts;             // runs of frames that looked like noise, after which the next sync was hunted for
  uint64_t faded;             // of the losses, those to frames that looked like noise (and no sync after)
  uint64_t slips;             // syncs the wider search found off their place (hunting, or none within
                              // Sync_window): the count moved
};

typedef void (*dstar_frame_handler)(void *arg,struct dstar_received const *r);
typedef void (*dstar_lock_handler)(void *arg,bool locked);

struct dstar_framer;
struct dstar_framer *create_dstar_framer(dstar_frame_handler frame,dstar_lock_handler lock,void *arg);
void delete_dstar_framer(struct dstar_framer *f);
// One symbol: x > 0 a 1, x < 0 a 0, nominally +-1 (the deviation); 'time' the seconds of signal at it
void dstar_framer_symbol(struct dstar_framer *f,float x,double time);
void dstar_framer_restart(struct dstar_framer *f); // samples were lost: the lock is dropped
bool dstar_framer_locked(struct dstar_framer const *f);
float dstar_framer_carrier(struct dstar_framer const *f); // units of the deviation
struct dstar_framer_counters dstar_framer_counters(struct dstar_framer const *f);

#endif
