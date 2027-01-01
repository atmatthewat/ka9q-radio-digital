// D-STAR channel coding (see dstarfec.h)
// Copyright 2026, Chris Hanson
//
// The radio header (JARL, "D-STAR System" specification, the radio header's coding): 41 octets
// (39 and their CRC) and two zero tail bits, 330 bits, through a rate 1/2 convolutional code of
// constraint length 3 (generators 111 and 101: 660 bits), interleaved in 24 columns, and scrambled
// by the sequence of x^7 + x^4 + 1 from all ones. Each octet is sent least significant bit first.
//
// The voice frame: 72 bits of AMBE, then 24 of slow data. The AMBE is two Golay (24,12) words, c0
// (u0) and c1 (u1, masked as AMBE+2's c1 is, the sequence carried to 24 bits), and 24 bits sent as
// they are, all interleaved by Dstar_ambe_order. That order and the 24-bit mask are OP25's
// (boatbod/op25, gr-op25_repeater/lib/p25p2_vf.cc, decode_dstar(): GPL-3, Max H. Parke KA1RBI),
// which both reads and makes D-STAR voice that radios take; the mask is computed here, as AMBE+2's
// (TIA-102.BABA-1), not taken from its table. The slow data is scrambled by 0x70 0x4f 0x93, repeated
// for each frame's three octets.
//
// Checked against recordings of a DM32UV (tests/dstar).
#include <assert.h>
#include <string.h>

#include "dfec.h"
#include "dstarfec.h"

uint8_t const Dstar_header_sync[DSTAR_HEADER_SYNC_BITS] = { 1,1,1,0,1,1,0,0,1,0,1,0,0,0,0 };
uint8_t const Dstar_frame_sync[DSTAR_FRAME_SYNC_BITS] = {
  1,0,1,0,1,0,1,0, 1,0,1,1,0,1,0,0, 0,1,1,0,1,0,0,0,
};
uint8_t const Dstar_end[DSTAR_END_BITS] = {
  1,0,1,0,1,0,1,0, 1,0,1,0,1,0,1,0, 1,0,1,0,1,0,1,0, 1,0,1,0,1,0,1,0,
  0,0,0,1,0,0,1,1, 0,1,0,1,1,1,1,0,
};

uint16_t dstar_crc(uint8_t const *octets,int n){
  uint16_t crc = 0xffff;
  for(int i=0; i < n; i++){
    crc ^= octets[i];
    for(int b=0; b < 8; b++)
      crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
  }
  return (uint16_t)~crc;
}

// The header's interleaving: the code's 660 bits are written in rows of 24 (27 full rows and 12 bits
// of a 28th) and sent column by column, the first 12 columns 28 bits long and the rest 27. Returns
// where in the code the bit sent i-th is
static int header_place(int i){
  int const c = i < 12 * 28 ? i / 28 : 12 + (i - 12 * 28) / 27;
  int const r = i < 12 * 28 ? i % 28 : (i - 12 * 28) % 27;
  return 24 * r + c;
}

bool dstar_header_decode(struct dstar_header *h,float const in[DSTAR_HEADER_BITS]){
  assert(h != NULL && in != NULL);
  memset(h,0,sizeof *h);
  // Descramble and deinterleave
  float code[DSTAR_HEADER_BITS];
  unsigned reg = 0x7f;
  for(int i=0; i < DSTAR_HEADER_BITS; i++){
    unsigned const fb = ((reg >> 3) ^ (reg >> 6)) & 1;
    reg = ((reg << 1) | fb) & 0x7f;
    code[header_place(i)] = fb ? -in[i] : in[i];
  }
  // Viterbi, soft: the branch metric is how far the received values are from the branch's bits
  // (+1 for a 1, -1 for a 0), summed as -value * sign; the state is the last two input bits
  enum { Steps = DSTAR_HEADER_BITS / 2 };
  float metric[4] = { 0, 1e30f, 1e30f, 1e30f };
  uint8_t from[Steps][4]; // (on the stack: each channel's thread decodes its own headers)
  for(int t=0; t < Steps; t++){
    float next[4] = { 1e30f, 1e30f, 1e30f, 1e30f };
    uint8_t prev[4] = { 0 };
    for(int st=0; st < 4; st++){
      for(int b=0; b < 2; b++){
        int const r = (b << 2) | st;          // the newest bit on top
        int const o1 = __builtin_popcount(r & 7) & 1;
        int const o2 = __builtin_popcount(r & 5) & 1;
        float const m = metric[st] - (o1 ? code[2*t] : -code[2*t]) - (o2 ? code[2*t+1] : -code[2*t+1]);
        int const ns = r >> 1;
        if(m < next[ns]){
          next[ns] = m;
          prev[ns] = (uint8_t)st;
        }
      }
    }
    memcpy(from[t],prev,sizeof prev);
    memcpy(metric,next,sizeof next);
  }
  // The tail bits bring it back to state 0
  uint8_t bits[Steps];
  int st = 0;
  for(int t=Steps - 1; t >= 0; t--){
    bits[t] = (uint8_t)(st >> 1);             // the input bit is the new state's top bit
    st = from[t][st];
  }
  // The distance, as the hard decisions would count it: the bits re-encoded against the signs
  int dist = 0;
  int s = 0;
  for(int t=0; t < Steps; t++){
    int const r = (bits[t] << 2) | s;
    dist += ((__builtin_popcount(r & 7) & 1) != (code[2*t] > 0)) + ((__builtin_popcount(r & 5) & 1) != (code[2*t+1] > 0));
    s = r >> 1;
  }
  uint8_t octets[DSTAR_HEADER_OCTETS];
  for(int i=0; i < DSTAR_HEADER_OCTETS; i++){
    uint8_t o = 0;
    for(int j=0; j < 8; j++)
      o |= (uint8_t)(bits[8*i + j] << j);    // lsb first
    octets[i] = o;
  }
  dstar_header_fields(h,octets);
  h->metric = (float)dist;
  return h->crc_ok;
}

bool dstar_header_fields(struct dstar_header *h,uint8_t const octets[DSTAR_HEADER_OCTETS]){
  memset(h,0,sizeof *h);
  memcpy(h->octets,octets,DSTAR_HEADER_OCTETS);
  memcpy(h->flags,h->octets,3);
  memcpy(h->rpt2,h->octets + 3,8);
  memcpy(h->rpt1,h->octets + 11,8);
  memcpy(h->ur,h->octets + 19,8);
  memcpy(h->my,h->octets + 27,8);
  memcpy(h->suffix,h->octets + 35,4);
  uint16_t const crc = dstar_crc(h->octets,39);
  h->crc_ok = h->octets[39] == (crc & 0xff) && h->octets[40] == (crc >> 8);
  return h->crc_ok;
}

// Bit i of c0 (0-23), c1 (24-47) and the rest (48-71): where it is on the air
uint8_t const Dstar_ambe_order[DSTAR_AMBE_BITS] = {
  7, 1, 11, 21, 31, 25, 35, 45, 55, 49, 59, 69,  6, 0, 10, 20, 30, 24, 34, 44, 54, 48, 58, 68,
  5, 15, 9, 19, 29, 39, 33, 43, 53, 63, 57, 67,  4, 14, 8, 18, 28, 38, 32, 42, 52, 62, 56, 66,
  3, 13, 23, 17, 27, 37, 47, 41, 51, 61, 71, 65,  2, 12, 22, 16, 26, 36, 46, 40, 50, 60, 70, 64,
};

uint32_t dstar_ambe_mask(uint16_t u0){
  uint32_t pr = 16u * u0,out = 0;
  for(int i=0; i < 24; i++){
    pr = (173u * pr + 13849u) % 65536u;
    out = (out << 1) | (pr >= 32768u ? 1u : 0u);
  }
  return out;
}

// A Golay (24,12) word: bits 0-22 a Golay (23,12) word, always corrected, its data bits 0-11; bit 23
// the parity of all 24. *data gets the bits corrected among 0-11. Returns the bits corrected, or 4
// when three were and the parity still fails (a fourth error, the correction wrong); then *data is 4
// too, whatever was corrected among 0-11, so the vocoder's rule (repeat when et > 3) repeats the frame
static int golay24(uint8_t c[24],int *data){
  int n = golay23_decode(c,data);
  int parity = 0;
  for(int i=0; i < 24; i++)
    parity ^= c[i];
  // With fewer than three corrected an odd parity is the parity bit's own error
  if(parity != 0 && n == 3)
    *data = n = 4;
  return n;
}

bool dstar_ambe_erased(struct dstar_ambe const *f){
  return f->errors[0] > 3 || f->errors[1] >= DSTAR_NOISY_ERRORS;
}

void dstar_ambe_decode(struct dstar_ambe *f,uint8_t const raw[DSTAR_AMBE_BITS]){
  assert(f != NULL && raw != NULL);
  uint8_t c[DSTAR_AMBE_BITS];
  for(int i=0; i < DSTAR_AMBE_BITS; i++)
    c[i] = raw[Dstar_ambe_order[i]] & 1;
  f->errors[0] = golay24(c,&f->data_errors[0]);
  uint16_t u0 = 0;
  for(int i=0; i < 12; i++)
    u0 = (uint16_t)(u0 << 1 | c[i]);
  uint32_t const mask = dstar_ambe_mask(u0);
  for(int i=0; i < 24; i++)
    c[24 + i] ^= (mask >> (23 - i)) & 1;
  f->errors[1] = golay24(c + 24,&f->data_errors[1]);
  for(int i=0; i < 12; i++){
    f->bits[i] = c[i];
    f->bits[12 + i] = c[24 + i];
  }
  memcpy(f->bits + 24,c + 48,24);
}

void dstar_slow_octets(uint8_t out[3],uint8_t const bits[DSTAR_SLOW_BITS]){
  static uint8_t const scramble[3] = { 0x70, 0x4f, 0x93 };
  for(int k=0; k < 3; k++){
    uint8_t o = 0;
    for(int j=0; j < 8; j++)
      o |= (uint8_t)((bits[8*k + j] & 1) << j);
    out[k] = o ^ scramble[k];
  }
}
