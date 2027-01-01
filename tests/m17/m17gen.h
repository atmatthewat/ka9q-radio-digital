// M17 signal generator for the tests, written apart from m17fec.c and m17frame.c: a transmission's
// symbols (preamble, link setup frame, stream or packet frames, end of transmission marker), each
// frame made here from the specification's definitions: the CRC and the Golay check bits by long
// division, the convolutional code by its shift register, the puncturing, interleaving and
// randomizing by their tables; and a 4FSK modulator (a root raised cosine, alpha 0.5, on the
// frequency; FM by the phase's integral; carrier offset, symbol clock error, white noise)
// Copyright 2026, Chris Hanson
#ifndef M17GEN_H
#define M17GEN_H 1

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

struct gen_rng { uint64_t s; };
uint64_t gen_next(struct gen_rng *r);
double gen_gauss(struct gen_rng *r);

uint16_t gen_crc(uint8_t const *data,int n);
// An address from a callsign (up to 9 of " A-Z0-9-/."), "@ALL", or '#' and a callsign; 6 bytes
void gen_address(uint8_t out[6],char const *callsign);
// A link setup frame's 30 bytes, its CRC filled in; meta NULL: zeros
void gen_lsf(uint8_t out[30],char const *dst,char const *src,uint16_t type,uint8_t const meta[14]);

// One frame's 192 symbols (+-1, +-3)
void gen_lsf_frame(int8_t out[192],uint8_t const lsf[30]);
void gen_stream_frame(int8_t out[192],uint8_t const lsf[30],int counter,uint16_t fn,uint8_t const payload[16]);
// 25 bytes and the metadata (end of frame, then the counter or byte count: 6 bits)
void gen_packet_frame(int8_t out[192],uint8_t const chunk[25],int metadata);
void gen_preamble(int8_t out[192]);     // +3, -3, ...: before an LSF
void gen_eot(int8_t out[192]);

// A stream transmission: its symbols appended at out (room enough), their count returned
struct gen_stream {
  bool preamble;
  bool lsf;                 // send the LSF
  uint8_t lsf_bytes[30];    // the LSF (sent, and in the LICH)
  uint8_t (*lich)[30];      // nlich > 0: the LSF the LICH of superframe s carries, lich[s % nlich] (META changes)
  int nlich;
  int frames;
  int first;                // the first frame's number (late entry: not 0); its LICH counter is first % 6
  uint8_t (*payload)[16];   // each frame's payload; NULL: a pattern of the frame number
  bool eos;                 // the last frame's number with its end of stream bit
  bool eot;
};
long gen_stream(int8_t *out,struct gen_stream const *t);
// A packet transmission: preamble, LSF, the data in frames with its CRC appended, EoT
long gen_packet(int8_t *out,uint8_t const lsf[30],uint8_t const *data,int length);

struct gen_mod_config {
  double samprate;    // Hz
  double deviation;   // Hz, of the outer symbols
  double carrier;     // Hz, offset from the stream's centre
  double ppm;         // symbol clock error, positive fast
  double start;       // seconds of noise before the first symbol's centre
  double tail;        // and after the last
  double esn0_db;     // white noise for this Es/N0 over the stream's band; > 200: none
  uint64_t seed;
};
// The signal for n symbols: malloc'd, *count samples
float complex *gen_modulate(struct gen_mod_config const *c,int8_t const *symbols,long n,long *count);

#endif
