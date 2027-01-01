// YSF signal generator for the tests, written apart from ysffec.c: frame building (sync word, FICH
// with its Golay and convolutional codes and CRC, DN data channel, header CSD, DN and VW voice, each
// coded here from its definition by long division and shift registers) and a C4FM modulator (the
// root of a raised cosine, alpha 0.2, on the frequency; FM by the phase's integral; carrier offset,
// symbol clock error, white noise)
// Copyright 2026, Chris Hanson
#ifndef YSFGEN_H
#define YSFGEN_H 1

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

enum { GEN_FRAME = 480 };

struct gen_rng { uint64_t s; };
uint64_t gen_next(struct gen_rng *r);
double gen_uniform(struct gen_rng *r);  // (0,1)
double gen_gauss(struct gen_rng *r);

// The 32-bit FICH from its fields: FI, CM, FN, FT, DT, DG-ID (SC)
uint32_t gen_fich(int fi,int cm,int fn,int ft,int dt,int dgid);

// What a frame carries. fi: 0 header, 1 communication, 2 terminator; dt: 2 DN, 3 VW
struct gen_frame {
  uint32_t fich;
  uint8_t csd[2][20];        // header, terminator
  uint8_t dch[10];           // DN communication
  uint8_t dn[5][49];         // DN voice, information bits
  uint8_t vw[5][144];        // VW voice, as sent
};
// Its 480 symbols, +-1 and +-3
void gen_build(struct gen_frame const *f,int8_t symbols[GEN_FRAME]);

// The modulator
struct gen_mod_config {
  double samprate;    // Hz
  double deviation;   // the outer symbols', Hz
  double carrier;     // Hz, offset from the stream's centre
  double ppm;         // symbol clock error, positive fast
  double start;       // seconds of noise before the first symbol's centre
  double tail;        // and after the last
  double esn0_db;     // white noise for this Es/N0 over the stream's band; > 200: none
  uint64_t seed;
};
// The signal for 'nsymbols' symbols: malloc'd, *count samples
float complex *gen_modulate(struct gen_mod_config const *c,int8_t const *symbols,long nsymbols,long *count);

#endif
