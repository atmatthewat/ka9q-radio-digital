// NXDN channel coding (NXDN TS 1-A v2.1, 4.5 and 4.6): the scrambler, the interleavers, the K = 5
// convolutional code with its puncturing, the CRCs and the link header's parity. The same at 4800 and
// 9600 bps; only the symbol rate differs
// Copyright 2026, Matthew Kaufman, KA6SQG
#ifndef _NXDNFEC_H
#define _NXDNFEC_H 1

#include <stdbool.h>
#include <stdint.h>

enum {
  NXDN_FRAME_SYMBOLS = 192,     // 40 ms at 9600 bps, 80 ms at 4800 (1-A 4.4)
  NXDN_SYNC_SYMBOLS = 10,       // the frame sync word
  NXDN_LICH_SYMBOLS = 8,        // the link information channel: 7 bits and a parity bit
  NXDN_SCRAMBLED_SYMBOLS = 182, // everything after the sync word (1-A figure 4.6-2)
  NXDN_PAYLOAD_BITS = 348,      // after the LICH: 174 symbols, two bits each
  NXDN_MAX_INPUT_BITS = 203,    // the longest coded channel's input (UDCH): 184 + 15 + 4 tail bits
};

// The frame sync word (1-A 4.4.4) as symbol levels
extern int8_t const Nxdn_frame_sync[NXDN_SYNC_SYMBOLS];

// The scrambler (1-A 4.6): X^9 + X^4 + 1 loaded with S8..S0 = 0 1110 0100 at each frame's first
// scrambled symbol, the LICH's first. Bit i of the sequence (0 or 1) for i = 0..181: a 1 inverts that
// symbol's sign, the first bit of its dibit. Fills out[0..181]
void nxdn_scrambler(uint8_t out[NXDN_SCRAMBLED_SYMBOLS]);

// One coded functional channel (1-A 4.5.1, 4.5.2). Every one has the same shape:
//   [information bits, SR and null bits included] [CRC] [0000]
//     -> rate 1/2 convolutional code, G1 = 1 + D3 + D4, G2 = 1 + D + D2 + D4, sent G1 G2 G1 G2 ...
//     -> punctured: the outputs whose matrix entry is 0 are not sent
//     -> interleaved: written by rows of 'columns' bits, read out by columns
struct nxdn_code {
  char const *name;
  int info_bits;        // everything ahead of the CRC
  int crc_bits;
  uint32_t crc_poly;    // without its x^crc_bits term
  int coded_bits;       // sent, after puncturing
  int columns;          // the interleaver's row length; coded_bits / columns rows (the "depth")
  char const *g1,*g2;   // the puncturing matrix's two rows as the specification prints them
};
extern struct nxdn_code const Nxdn_cac;       // outbound control channel (4.5.1.1): SR 8, L3 144, 3 nulls
extern struct nxdn_code const Nxdn_long_cac;  // inbound (4.5.1.2): SR 8, L3 128
extern struct nxdn_code const Nxdn_short_cac; // inbound (4.5.1.3): SR 8, L3 96, 2 nulls
extern struct nxdn_code const Nxdn_sacch;     // traffic channel (4.5.2.1): SR 8, 18 bits of L3
extern struct nxdn_code const Nxdn_facch1;    // (4.5.2.2): L3 80, no SR
extern struct nxdn_code const Nxdn_udch;      // UDCH and FACCH2 (4.5.2.3): SR 8, L3 176
static inline int nxdn_code_input_bits(struct nxdn_code const *c){ return c->info_bits + c->crc_bits + 4; }

// CRC (1-A 4.5.5): a register of 'width' bits preset to ones, the highest order bit first, not inverted
uint32_t nxdn_crc(uint8_t const *bits,int n,int width,uint32_t poly);

// A decoded channel
struct nxdn_block {
  uint8_t bits[NXDN_MAX_INPUT_BITS]; // one bit per entry: information, CRC, tail
  int info_bits;
  bool crc_valid;
  int errors;           // sent bits whose hard decision the decoder changed
  float reliability;    // the decided path's metric over the best possible one: 1 = no doubt at all
};
// Soft values, one per sent bit in transmission order, descrambled: positive for a 0 bit, in units of
// the distance from a nominal level to its threshold (a symbol on its level gives +-1 for its second
// bit and +-1 or +-3 for its first); 0 is "not known". 'soft' holds code->coded_bits values
void nxdn_decode_block(struct nxdn_block *out,struct nxdn_code const *code,float const *soft);
// 'count' bits (up to 32) from 'offset', the first the most significant
uint32_t nxdn_block_field(struct nxdn_block const *b,int offset,int count);
// The sent bits (code->coded_bits, one per byte) for info[0..info_bits-1]: the CRC is computed here.
// For tests and signal generators
void nxdn_encode_block(uint8_t *out,struct nxdn_code const *code,uint8_t const *info);

// The LICH (1-A 4.5.3): even parity over its four most significant bits
static inline int nxdn_lich_parity(uint8_t lich7){
  return ((lich7 >> 6) ^ (lich7 >> 5) ^ (lich7 >> 4) ^ (lich7 >> 3)) & 1;
}

#endif
