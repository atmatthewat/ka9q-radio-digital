// NXDN signal generator, written from NXDN TS 1-A v2.1 and nothing of the decoder's:
//   channel coding (4.5: CRC by long division, K = 5 code, puncturing, interleaving), the LICH (4.5.3,
//   table 5.2-1), the scrambler (4.6), frame layouts (figure 4.6-2), symbol mapping (table 3.3-1), the
//   transmit filter (3.4: the root of a raised cosine times a sinc, from its spectrum), FM by the exact
//   integral of the filtered frequency over each sample, carrier offset, symbol clock error, white noise
// Copyright 2026, Matthew Kaufman, KA6SQG
#ifndef NXDNGEN_H
#define NXDNGEN_H 1

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum gen_chan { GEN_CAC, GEN_LONG_CAC, GEN_SHORT_CAC, GEN_SACCH, GEN_FACCH1, GEN_UDCH, GEN_NCHAN };
int gen_info_bits(enum gen_chan c);
int gen_coded_bits(enum gen_chan c);
// info: gen_info_bits() bits, one a byte; coded: gen_coded_bits()
void gen_encode(enum gen_chan c,uint8_t const *info,uint8_t *coded);
void gen_scramble_sequence(uint8_t out[182]); // 1: invert

// LICH values (table 5.2-2)
enum {
  GEN_LICH_CAC_OUT = 0x01,          // RCCH, CAC outbound, normal data
  GEN_LICH_CAC_OUT_IDLE = 0x03,
  GEN_LICH_VOICE_OUT = 0x37,        // RTCH, superframe SACCH, VCH only, outbound
  GEN_LICH_VOICE_FACCH2ND_OUT = 0x35, // second half FACCH1
  GEN_LICH_VOICE_FACCH1ST_OUT = 0x33, // first half FACCH1
  GEN_LICH_VOICE_FACCH_OUT = 0x31,  // superframe SACCH, two FACCH1
  GEN_LICH_SINGLE_OUT = 0x21,       // non-superframe SACCH, two FACCH1
  GEN_LICH_UDCH_OUT = 0x2F,
  GEN_LICH_IDLE_OUT = 0x39,         // superframe SACCH, idle
};
#define GEN_RDCH(l) ((uint8_t)(((l) & 0x1F) | 0x40)) // the same on a conventional channel
#define GEN_RTCH_C(l) ((uint8_t)(((l) & 0x1F) | 0x60))

// A frame's 192 symbols (+-1, +-3) from its LICH (7 bits) and its 348 payload bits after the LICH
void gen_frame_symbols(uint8_t lich7,uint8_t const payload[348],int8_t symbols[192]);

// What a built frame carried, for comparison with what was received
struct gen_sent {
  uint8_t lich;
  int nblocks;                      // coded channels in it: 1 or 3 (SACCH and two FACCH1)
  enum gen_chan chan[3];
  int offset[3];                    // where each starts in the payload
  uint8_t info[3][184];
  bool voice[2];                    // halves that are voice
  uint8_t voice_bits[2][144];
};
// Simple random generator, so tests repeat
struct gen_rng { uint64_t s; };
uint64_t gen_next(struct gen_rng *r);
double gen_uniform(struct gen_rng *r);  // (0,1)
double gen_gauss(struct gen_rng *r);

// Frames with random content. CAC: SR and message bits random. Voice: SACCH random info, the halves by
// the LICH's steal flag, voice random
void gen_build(uint8_t lich7,struct gen_rng *rng,int8_t symbols[192],struct gen_sent *sent);
// As gen_build, with the info bits given (sent->info, sent->voice_bits filled in by the caller)
void gen_build_from(uint8_t lich7,struct gen_sent *sent,int8_t symbols[192]);

// The modulator
struct gen_mod_config {
  int rate;           // 4800 or 9600 bps
  double samprate;    // Hz
  double level;       // deviation relative to table 3.3-1's
  double carrier;     // Hz, offset from the stream's centre
  double ppm;         // symbol clock error, positive fast
  double start;       // the first symbol's centre is at this many symbols from the first sample
  double esn0_db;     // white noise for this Es/N0 over the stream's band; > 200: none
  double phase;       // radians, the carrier's at the first sample
  uint64_t seed;
  double amplitude;   // of the carrier; 0: 1
};
struct gen_mod;
struct gen_mod *gen_mod_create(struct gen_mod_config const *c);
void gen_mod_delete(struct gen_mod *m);
// Samples for the symbols given (symbols outside them are 0: no deviation); 'count' samples from
// sample number 'first'. 'present' false: noise only (no carrier) for these samples
void gen_mod_run(struct gen_mod *m,int8_t const *symbols,long nsymbols,long first,int count,bool present,
                 float complex *out);
// Samples covering nsymbols: the count to pass to gen_mod_run for the whole sequence and the tail of
// the filter
long gen_mod_samples(struct gen_mod const *m,long nsymbols);
// The transmit filter's response q(t) (t in symbols, unit area), for tests
double gen_tx_response(double t);

#ifdef __cplusplus
}
#endif
#endif
