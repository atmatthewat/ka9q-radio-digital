// D-STAR signal generator for the tests (see dstargen.h)
// Copyright 2026, Chris Hanson
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "dstargen.h"

uint64_t gen_next(struct gen_rng *r){
  // xorshift64*
  r->s ^= r->s >> 12;
  r->s ^= r->s << 25;
  r->s ^= r->s >> 27;
  return r->s * 2685821657736338717ULL;
}
static double gen_uniform(struct gen_rng *r){
  return ((double)(gen_next(r) >> 11) + 0.5) / 9007199254740992.0;
}
double gen_gauss(struct gen_rng *r){
  return sqrt(-2.0 * log(gen_uniform(r))) * cos(2.0 * M_PI * gen_uniform(r));
}

// CRC-CCITT as D-STAR uses it, bit by bit: the register shifts right, each octet's bits taken lsb first
static uint16_t crc(uint8_t const *o,int n){
  uint16_t reg = 0xffff;
  for(int i=0; i < n; i++)
    for(int b=0; b < 8; b++){
      int const in = (o[i] >> b) & 1;
      int const out = reg & 1;
      reg >>= 1;
      if(in ^ out)
        reg ^= 0x8408; // x^16 + x^12 + x^5 + 1, reflected
    }
  return (uint16_t)~reg;
}

static void field(uint8_t *out,char const *s,int n){
  memset(out,' ',(size_t)n);
  size_t const len = strlen(s);
  memcpy(out,s,len < (size_t)n ? len : (size_t)n);
}

void gen_header_octets(uint8_t out[41],uint8_t const flags[3],char const *rpt2,char const *rpt1,char const *ur,
                       char const *my,char const *suffix){
  memcpy(out,flags,3);
  field(out + 3,rpt2,8);
  field(out + 11,rpt1,8);
  field(out + 19,ur,8);
  field(out + 27,my,8);
  field(out + 35,suffix,4);
  uint16_t const c = crc(out,39);
  out[39] = (uint8_t)(c & 0xff);
  out[40] = (uint8_t)(c >> 8);
}

void gen_header_bits(uint8_t out[660],uint8_t const octets[41]){
  // 328 bits lsb first and two zeros through the code: each bit gives G1 = 1 + D + D^2, then
  // G2 = 1 + D^2
  uint8_t code[660];
  int d1 = 0,d2 = 0; // the last two bits in
  for(int i=0; i < 330; i++){
    int const b = i < 328 ? (octets[i / 8] >> (i % 8)) & 1 : 0;
    code[2*i] = (uint8_t)(b ^ d1 ^ d2);
    code[2*i + 1] = (uint8_t)(b ^ d2);
    d2 = d1;
    d1 = b;
  }
  // Interleaving: written into rows of 24, read out by columns (the first 12 have 28 bits, the rest
  // 27); then scrambled by x^7 + x^4 + 1 from all ones
  int k = 0;
  uint8_t sent[660];
  for(int c=0; c < 24; c++)
    for(int r=0; r < (c < 12 ? 28 : 27); r++)
      sent[k++] = code[24 * r + c];
  int reg[7] = { 1,1,1,1,1,1,1 }; // reg[0] the newest
  for(int i=0; i < 660; i++){
    int const s = reg[3] ^ reg[6];
    for(int j=6; j > 0; j--)
      reg[j] = reg[j-1];
    reg[0] = s;
    out[i] = (uint8_t)(sent[i] ^ s);
  }
}

// A Golay (24,12) word from 12 data bits (msb first): the data, the remainder of data x^11 by
// x^11 + x^10 + x^6 + x^5 + x^4 + x^2 + 1, then the parity of all
static void golay24(uint8_t out[24],uint8_t const data[12]){
  uint32_t r = 0;
  for(int i=0; i < 12; i++)
    r = r << 1 | data[i];
  r <<= 11;
  for(int bit = 22; bit >= 11; bit--)
    if(r & (1u << bit))
      r ^= 0xC75u << (bit - 11);
  int parity = 0;
  for(int i=0; i < 12; i++){
    out[i] = data[i];
    parity ^= data[i];
  }
  for(int i=0; i < 11; i++){
    out[12 + i] = (uint8_t)((r >> (10 - i)) & 1);
    parity ^= out[12 + i];
  }
  out[23] = (uint8_t)parity;
}

// Where each air bit of an AMBE frame comes from: of c0 (0-23), c1 (24-47) and the rest (48-71). Written
// out from OP25's table (boatbod/op25, gr-op25_repeater/lib/p25p2_vf.cc, decode_dstar(): GPL-3,
// Max H. Parke KA1RBI), turned round: air bit i carries code bit From[i]
static int const From[72] = {
  13,  1, 60, 48, 36, 24, 12,  0, 38, 26, 14,  2, 61, 49, 37, 25, 63, 51, 39, 27, 15,  3, 62, 50,
  17,  5, 64, 52, 40, 28, 16,  4, 42, 30, 18,  6, 65, 53, 41, 29, 67, 55, 43, 31, 19,  7, 66, 54,
  21,  9, 68, 56, 44, 32, 20,  8, 46, 34, 22, 10, 69, 57, 45, 33, 71, 59, 47, 35, 23, 11, 70, 58,
};

void gen_ambe_bits(uint8_t out[72],uint8_t const info[48]){
  uint8_t code[72];
  golay24(code,info);
  // c1's mask: a linear congruential sequence from 16 u0, each step's top bit
  int u0 = 0;
  for(int i=0; i < 12; i++)
    u0 = u0 << 1 | info[i];
  uint8_t c1[24];
  golay24(c1,info + 12);
  uint32_t p = 16u * (uint32_t)u0;
  for(int i=0; i < 24; i++){
    p = (173u * p + 13849u) & 0xffff;
    code[24 + i] = (uint8_t)(c1[i] ^ (p >> 15));
  }
  memcpy(code + 48,info + 24,24);
  for(int i=0; i < 72; i++)
    out[i] = code[From[i]];
}

void gen_slow_bits(uint8_t out[24],uint8_t const octets[3]){
  static uint8_t const scramble[3] = { 0x70, 0x4f, 0x93 };
  for(int k=0; k < 3; k++)
    for(int b=0; b < 8; b++)
      out[8*k + b] = (uint8_t)(((octets[k] ^ scramble[k]) >> b) & 1);
}

void gen_slow_blocks(uint8_t out[20][3],uint8_t const blocks[10][6]){
  for(int i=0; i < 10; i++){
    memcpy(out[2*i],blocks[i],3);
    memcpy(out[2*i + 1],blocks[i] + 3,3);
  }
}

static long put(uint8_t *out,long k,char const *pattern){
  for(char const *p = pattern; *p != '\0'; p++)
    if(*p == '0' || *p == '1')
      out[k++] = (uint8_t)(*p - '0');
  return k;
}

long gen_transmission(uint8_t *out,struct gen_transmission const *t){
  long k = 0;
  for(int i=0; i < t->preamble; i++)
    out[k++] = (uint8_t)((i & 1) == 0);
  if(t->header){
    k = put(out,k,"111011001010000");
    gen_header_bits(out + k,t->header_octets);
    k += 660;
  }
  for(int f=0; f < t->frames; f++){
    int const place = (t->first + f) % 21;
    uint8_t info[48];
    if(t->info != NULL)
      memcpy(info,t->info[f],48);
    else
      for(int i=0; i < 48; i++)
        info[i] = (uint8_t)(((f * 7 + i * 13) >> 2) & 1);
    gen_ambe_bits(out + k,info);
    k += 72;
    if(place == 0)
      k = put(out,k,"1010101010110100 01101000");
    else {
      static uint8_t const filler[3] = { 0x66, 0x66, 0x66 };
      gen_slow_bits(out + k,t->slow != NULL ? t->slow[f] : filler);
      k += 24;
    }
  }
  if(t->end)
    k = put(out,k,"10101010 10101010 10101010 10101010 00010011 01011110");
  return k;
}

// The Gaussian filter's response to one bit (+1 for T): the frequency pulse of GMSK, BT 0.5, at 't'
// bit periods from the bit's centre: (Q(a(t - 1/2)) - Q(a(t + 1/2))) / 2 with a = 2 pi BT / sqrt(ln 2),
// scaled so that a long run of one bit reaches 1
static double pulse(double t){
  double const a = 2.0 * M_PI * 0.5 / sqrt(log(2.0));
  return 0.5 * (erfc(a * (t - 0.5) / sqrt(2.0)) - erfc(a * (t + 0.5) / sqrt(2.0)));
}

float complex *gen_modulate(struct gen_mod_config const *c,uint8_t const *bits,long nbits,long *count){
  double const bitrate = 4800.0 * (1.0 + c->ppm * 1e-6);
  long const n = (long)ceil((c->start + c->tail) * c->samprate + nbits * c->samprate / bitrate);
  float complex *out = malloc((size_t)(n > 0 ? n : 1) * sizeof *out);
  if(out == NULL)
    return NULL;
  struct gen_rng rng = { c->seed | 1 };
  double const esn0 = pow(10.0,c->esn0_db / 10.0);
  double const sigma = c->esn0_db > 200 ? 0.0 : sqrt(c->samprate / 4800.0 / esn0 / 2.0); // per real dimension
  double phase = 0.0;
  int const span = 4; // bits each side
  for(long k=0; k < n; k++){
    double const t = ((k + 0.5) / c->samprate - c->start) * bitrate;
    double f = 0.0;
    long const lo = (long)floor(t) - span,hi = (long)ceil(t) + span;
    for(long s = lo < 0 ? 0 : lo; s <= hi && s < nbits; s++)
      f += (bits[s] ? 1.0 : -1.0) * pulse(t - s);
    f = (c->invert ? -f : f) * c->deviation + c->carrier;
    out[k] = (float complex)(cexp(I * phase) + sigma * (gen_gauss(&rng) + I * gen_gauss(&rng)));
    phase = fmod(phase + 2.0 * M_PI * f / c->samprate,2.0 * M_PI);
  }
  *count = n;
  return out;
}
