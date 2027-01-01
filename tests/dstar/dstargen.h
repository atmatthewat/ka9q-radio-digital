// D-STAR signal generator for the tests, written apart from dstarfec.c: a transmission's bits (preamble,
// header sync, the radio header with its CRC, convolutional code, interleaving and scrambling, voice
// frames with the AMBE's Golay codes and mask and the slow data scrambled, the frame syncs, the end
// pattern), each made here from its definition by shift registers and long division, and a GMSK
// modulator (a Gaussian, BT 0.5, on the frequency; FM by the phase's integral; carrier offset, symbol
// clock error, white noise)
// Copyright 2026, Chris Hanson
#ifndef DSTARGEN_H
#define DSTARGEN_H 1

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

struct gen_rng { uint64_t s; };
uint64_t gen_next(struct gen_rng *r);
double gen_gauss(struct gen_rng *r);

// The 41 octets of a header from its fields (each padded with spaces), its CRC filled in
void gen_header_octets(uint8_t out[41],uint8_t const flags[3],char const *rpt2,char const *rpt1,char const *ur,
                       char const *my,char const *suffix);
// Its 660 bits as sent
void gen_header_bits(uint8_t out[660],uint8_t const octets[41]);
// One AMBE frame's 72 bits as sent from its 48 information bits (u0, u1, u2, msb first)
void gen_ambe_bits(uint8_t out[72],uint8_t const info[48]);
// One frame's 24 slow-data bits as sent from its three octets
void gen_slow_bits(uint8_t out[24],uint8_t const octets[3]);
// The slow data of frames 1-20 of a superframe from 10 blocks of 6 octets
void gen_slow_blocks(uint8_t out[20][3],uint8_t const blocks[10][6]);

// A transmission: the bits appended at out (room enough), their count returned
struct gen_transmission {
  int preamble;               // bits of 1010...
  bool header;                // send the header (and its sync)
  uint8_t header_octets[41];
  int frames;                 // voice frames
  int first;                  // the first frame's place in its superframe (late entry: not 0)
  uint8_t (*info)[48];        // each frame's AMBE information bits; NULL: a pattern of the frame number
  uint8_t (*slow)[3];         // each frame's slow data (not frame 0's: the sync), by frame; NULL: filler
  bool end;                   // send the end pattern
};
long gen_transmission(uint8_t *out,struct gen_transmission const *t);

// The modulator
struct gen_mod_config {
  double samprate;    // Hz
  double deviation;   // Hz, a long run of one bit's
  double carrier;     // Hz, offset from the stream's centre
  double ppm;         // symbol clock error, positive fast
  double start;       // seconds of noise before the first bit's centre
  double tail;        // and after the last
  double esn0_db;     // white noise for this Es/N0 over the stream's band; > 200: none
  bool invert;        // the frequency's sign reversed
  uint64_t seed;
};
// The signal for 'nbits' bits: malloc'd, *count samples
float complex *gen_modulate(struct gen_mod_config const *c,uint8_t const *bits,long nbits,long *count);

#endif
