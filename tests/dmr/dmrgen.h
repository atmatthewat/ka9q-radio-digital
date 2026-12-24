// A DMR transmitter for the receiver tests: bursts written from their fields, slot periods of a base
// station's or a mobile station's carrier, and the 4FSK carrier itself as I/Q (TS 102 361-1), with an
// offset, a level, the right way up or inverted. The channel codes are dmrfec.c's encoders
// Copyright 2026, Matthew Kaufman, KA6SQG
#ifndef _DMRGEN_H
#define _DMRGEN_H 1

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

#include "dmr.h"

#define DMRGEN_SAMPRATE 19200
enum { DMRGEN_SPS = DMRGEN_SAMPRATE / DMR_SYMBOL_RATE };

// Bursts, 264 bits
struct dmrgen_station {
  bool mobile;           // MS sourced syncs, no CACH and one timeslot; else a base station
  uint8_t cc;
  uint32_t group,source; // of its voice
};
void dmrgen_idle(struct dmrgen_station const *st,uint8_t bits[DMR_BURST_BITS]);
// A voice LC header or a terminator
void dmrgen_lc(struct dmrgen_station const *st,enum dmr_data_type type,uint8_t bits[DMR_BURST_BITS]);
// Voice burst 'position' of a superframe (0 = A), three AMBE+2 frames that need no correction
void dmrgen_voice(struct dmrgen_station const *st,int position,uint8_t bits[DMR_BURST_BITS]);

// A carrier's symbols, a slot period at a time
struct dmrgen {
  struct dmrgen_station station;
  int slot;              // of the next period: 0 = timeslot 1
  float *symbols;        // -3 .. +3; 0: the carrier is off
  int nsymbols,capacity;
};
void dmrgen_init(struct dmrgen *g,struct dmrgen_station const *st);
void dmrgen_free(struct dmrgen *g);
void dmrgen_period(struct dmrgen *g,uint8_t const *bits); // NULL: a mobile station's empty period
void dmrgen_idles(struct dmrgen *g,int periods);
// A transmission on timeslot 1: headers, 'superframes' of voice, a terminator; the other timeslot idles
void dmrgen_call(struct dmrgen *g,int headers,int superframes,int terminators);

// The carrier added to iq[0..n-1] from sample 'at' on: amplitude, Hz from the centre, inverted or not
void dmrgen_carrier(struct dmrgen const *g,float complex *iq,int n,int at,double amplitude,double offset,bool inverted);
// White noise of this total power added to iq; and random bits, all from one seeded generator
void dmrgen_noise(float complex *iq,int n,double power);
void dmrgen_seed(uint32_t seed);
uint32_t dmrgen_random(void);

#endif
