// NXDN channel coding: scrambler, interleavers, K = 5 convolutional code, CRCs (see nxdnfec.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <assert.h>
#include <math.h>
#include <string.h>

#include "dfec.h"
#include "nxdnfec.h"

// Theory of operation
//
// Every coded channel of NXDN is one design with other sizes (1-A 4.5.1 and 4.5.2): a CRC on the
// information bits, four zero tail bits, a rate 1/2 code of constraint length 5, puncturing by a matrix
// of period 1 to 13, and a block interleaver written by rows and read by columns. So one table entry
// per channel (struct nxdn_code) and one encoder and one decoder serve all six. The tables are as the
// specification prints them: the puncturing rows are its strings, and the CRC polynomials its
// generators. Sizes: CAC 155 + 16 bits to 300 sent (25 rows of 12), long CAC 136 + 16 to 252 (21 of
// 12), short CAC 106 + 16 to 252 (unpunctured), SACCH 26 + 6 to 60 (5 of 12), FACCH1 80 + 12 to 144
// (9 of 16), UDCH and FACCH2 184 + 15 to 348 (29 of 12).
//
// The decoder is a soft Viterbi decoder over the code's 16 states, run over the whole block and ended
// in state 0 by the tail. Its branch metric is the correlation of the received soft values with the
// branch's outputs (+v for a 0, -v for a 1), so the path with the largest metric is the most likely
// one for Gaussian noise. A punctured output is given 0 and so adds nothing either way. Every
// decision is kept (203 x 16 bytes at most), as the blocks are short and come whole.
//
// What it reports beside the bits: the CRC, the number of sent bits whose hard decision the decided
// path contradicts, and the reliability, the path metric over the sum of the |soft values| (the metric
// a path that agreed with every hard decision would have). A clean block has 0 errors and reliability
// 1; random input lands near 0.3 to 0.5.
//
// The CRC register is crc_remainder() (dfec.c) preset to ones and not inverted (1-A 4.5.5).
//
// Arithmetic. The order of every floating point operation is that of the C++ implementation this was
// ported from, so the two give the same bits and the same counts on the same input when both are
// built without contraction or fast math (they are compared on random input that way).

int8_t const Nxdn_frame_sync[NXDN_SYNC_SYMBOLS] = { -3, 1, -3, 3, -3, -3, 3, 3, -1, 3 };

void nxdn_scrambler(uint8_t out[NXDN_SCRAMBLED_SYMBOLS]){
  uint32_t reg = 0x0E4; // S8..S0 = 0 1110 0100 (table 4.6-1); S0 is the output
  for(int i=0; i < NXDN_SCRAMBLED_SYMBOLS; i++){
    out[i] = (uint8_t)(reg & 1);
    uint32_t const feedback = (reg ^ (reg >> 4)) & 1; // S0 + S4 into S8
    reg = (reg >> 1) | (feedback << 8);
  }
}

// CRC generators (4.5.1.1, 4.5.2.1, 4.5.2.2, 4.5.2.3) without their highest term
enum {
  Crc16 = 0x1021,  // X16 + X12 + X5 + 1
  Crc15 = 0x4CC5,  // X15 + X14 + X11 + X10 + X7 + X6 + X2 + 1
  Crc12 = 0x80F,   // X12 + X11 + X3 + X2 + X + 1
  Crc6 = 0x27,     // X6 + X5 + X2 + X + 1
};

struct nxdn_code const Nxdn_cac = { "CAC", 155, 16, Crc16, 300, 12, "1111111", "1011101" };
struct nxdn_code const Nxdn_long_cac = { "long CAC", 136, 16, Crc16, 252, 12, "1111111111111", "0110001110111" };
struct nxdn_code const Nxdn_short_cac = { "short CAC", 106, 16, Crc16, 252, 12, "1", "1" };
struct nxdn_code const Nxdn_sacch = { "SACCH", 26, 6, Crc6, 60, 12, "111111", "110110" };
struct nxdn_code const Nxdn_facch1 = { "FACCH1", 80, 12, Crc12, 144, 16, "11", "01" };
struct nxdn_code const Nxdn_udch = { "UDCH", 184, 15, Crc15, 348, 12, "1111111", "1011101" };

uint32_t nxdn_crc(uint8_t const *bits,int n,int width,uint32_t poly){
  return crc_remainder(bits,n,poly,width,(uint32_t)((1ULL << width) - 1));
}

uint32_t nxdn_block_field(struct nxdn_block const *b,int offset,int count){
  assert(count >= 0 && count <= 32 && offset >= 0 && offset + count <= NXDN_MAX_INPUT_BITS);
  uint32_t v = 0;
  for(int i=0; i < count; i++)
    v = (v << 1) | b->bits[offset + i];
  return v;
}

// The two outputs (G1 in bit 1, G2 in bit 0) for input 'bit' in a state holding the last four
// inputs, the newest in bit 3 (D) and the oldest in bit 0 (D4)
static inline int outputs(int state,int bit){
  int const d1 = (state >> 3) & 1, d2 = (state >> 2) & 1, d3 = (state >> 1) & 1, d4 = state & 1;
  return ((bit ^ d3 ^ d4) << 1) | (bit ^ d1 ^ d2 ^ d4);
}

void nxdn_decode_block(struct nxdn_block *out,struct nxdn_code const *code,float const *soft){
  assert(out != NULL && code != NULL && soft != NULL);
  memset(out,0,sizeof *out);
  out->info_bits = code->info_bits;
  int const n = nxdn_code_input_bits(code);
  int const rows = code->coded_bits / code->columns;
  int const period = (int)strlen(code->g1);
  assert(n <= NXDN_MAX_INPUT_BITS && (int)strlen(code->g2) == period);

  // Undo the interleaver and the puncturing: y[2i] and y[2i+1] are input bit i's G1 and G2 outputs
  float y[2 * NXDN_MAX_INPUT_BITS];
  int sent = 0;
  for(int i=0; i < n; i++){
    int const p = i % period;
    y[2*i] = y[2*i+1] = 0;
    for(int k=0; k < 2; k++){
      if((k == 0 ? code->g1 : code->g2)[p] != '1')
	continue;
      int const r = sent / code->columns, c = sent % code->columns;
      sent++;
      y[2*i+k] = soft[c * rows + r];
    }
  }
  assert(sent == code->coded_bits);

  float const unreached = -1e30f;
  float metric[16];
  for(int s=0; s < 16; s++)
    metric[s] = unreached;
  metric[0] = 0;
  uint8_t from[NXDN_MAX_INPUT_BITS][16]; // the oldest bit of the state each survivor came from
  for(int i=0; i < n; i++){
    float const a = y[2*i], b = y[2*i+1];
    float grown[16];
    for(int to=0; to < 16; to++){
      int const bit = to >> 3;
      float best = unreached;
      uint8_t oldest = 0;
      for(int d4=0; d4 < 2; d4++){
	int const state = ((to & 7) << 1) | d4;
	int const o = outputs(state,bit);
	float const m = metric[state] + ((o & 2) ? -a : a) + ((o & 1) ? -b : b);
	if(m > best){
	  best = m;
	  oldest = (uint8_t)d4;
	}
      }
      grown[to] = best;
      from[i][to] = oldest;
    }
    memcpy(metric,grown,sizeof metric);
  }
  int state = 0; // the tail ends the encoder in state 0
  for(int i=n-1; i >= 0; i--){
    out->bits[i] = (uint8_t)(state >> 3);
    state = ((state & 7) << 1) | from[i][state];
  }

  float possible = 0;
  int s = 0;
  for(int i=0; i < n; i++){
    int const bit = out->bits[i];
    int const o = outputs(s,bit);
    s = (bit << 3) | (s >> 1);
    for(int k=0; k < 2; k++){
      float const v = y[2*i+k];
      possible += fabsf(v);
      bool const one = ((o >> (1 - k)) & 1) != 0;
      if((v > 0 && one) || (v < 0 && !one))
	out->errors++;
    }
  }
  out->reliability = possible > 0 ? metric[0] / possible : 0;
  uint32_t const received = nxdn_block_field(out,code->info_bits,code->crc_bits);
  out->crc_valid = nxdn_crc(out->bits,code->info_bits,code->crc_bits,code->crc_poly) == received;
}

void nxdn_encode_block(uint8_t *out,struct nxdn_code const *code,uint8_t const *info){
  assert(out != NULL && code != NULL && info != NULL);
  uint8_t in[NXDN_MAX_INPUT_BITS] = {0};
  int const n = nxdn_code_input_bits(code);
  for(int i=0; i < code->info_bits; i++)
    in[i] = info[i] & 1;
  uint32_t const check = nxdn_crc(in,code->info_bits,code->crc_bits,code->crc_poly);
  for(int i=0; i < code->crc_bits; i++)
    in[code->info_bits + i] = (uint8_t)((check >> (code->crc_bits - 1 - i)) & 1);
  int const rows = code->coded_bits / code->columns;
  int const period = (int)strlen(code->g1);
  int sent = 0;
  int d1 = 0, d2 = 0, d3 = 0, d4 = 0;
  for(int i=0; i < n; i++){
    int const bit = in[i], p = i % period;
    int const g[2] = { bit ^ d3 ^ d4, bit ^ d1 ^ d2 ^ d4 };
    for(int k=0; k < 2; k++){
      if((k == 0 ? code->g1 : code->g2)[p] != '1')
	continue;
      out[(sent % code->columns) * rows + sent / code->columns] = (uint8_t)g[k];
      sent++;
    }
    d4 = d3; d3 = d2; d2 = d1; d1 = bit;
  }
  assert(sent == code->coded_bits);
}
