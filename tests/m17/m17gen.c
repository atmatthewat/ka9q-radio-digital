// M17 signal generator for the tests (see m17gen.h)
// Copyright 2026, Chris Hanson
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "m17gen.h"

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

// The bits of n bytes, msb first
static void unpack(uint8_t *bits,uint8_t const *bytes,int nbits){
  for(int i=0; i < nbits; i++)
    bits[i] = (bytes[i / 8] >> (7 - i % 8)) & 1;
}

// x^16 + x^14 + x^12 + x^11 + x^8 + x^5 + x^4 + x^2 + 1 (0x5935), the register preset to all ones:
// the message's bits, msb first, divided through, bit by bit
uint16_t gen_crc(uint8_t const *data,int n){
  uint32_t reg = 0xffff;
  for(int i=0; i < 8 * n; i++){
    int const in = (data[i / 8] >> (7 - i % 8)) & 1;
    int const top = (reg >> 15) & 1;
    reg = (reg << 1) & 0xffff;
    if(in ^ top)
      reg ^= 0x5935;
  }
  return (uint16_t)reg;
}

void gen_address(uint8_t out[6],char const *callsign){
  static char const alphabet[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-/.";
  uint64_t v = 0;
  if(strcmp(callsign,"@ALL") == 0)
    v = 0xffffffffffffULL;
  else {
    bool const hash = callsign[0] == '#';
    char const *s = hash ? callsign + 1 : callsign;
    // The last character the most significant
    for(int i=(int)strlen(s) - 1; i >= 0; i--){
      char const *p = strchr(alphabet,s[i]);
      v = v * 40 + (uint64_t)(p != NULL && s[i] != '\0' ? p - alphabet : 0);
    }
    if(hash)
      v += 262144000000000ULL; // 40^9
  }
  for(int i=0; i < 6; i++)
    out[i] = (uint8_t)(v >> (40 - 8 * i));
}

void gen_lsf(uint8_t out[30],char const *dst,char const *src,uint16_t type,uint8_t const meta[14]){
  gen_address(out,dst);
  gen_address(out + 6,src);
  out[12] = (uint8_t)(type >> 8);
  out[13] = (uint8_t)type;
  if(meta != NULL)
    memcpy(out + 14,meta,14);
  else
    memset(out + 14,0,14);
  uint16_t const c = gen_crc(out,28);
  out[28] = (uint8_t)(c >> 8);
  out[29] = (uint8_t)c;
}

// The rate 1/2 code: a register of the last four bits in; G1 taps the bit in and those 3 and 4 back,
// G2 the bit in and those 1, 2 and 4 back. n bits in and 4 zeros, 2 (n + 4) out
static int convolve(uint8_t *out,uint8_t const *in,int n){
  int d[5] = { 0 }; // d[0] the bit in, d[k] the one k back
  int k = 0;
  for(int i=0; i < n + 4; i++){
    for(int j=4; j > 0; j--)
      d[j] = d[j-1];
    d[0] = i < n ? in[i] : 0;
    out[k++] = (uint8_t)(d[0] ^ d[3] ^ d[4]);
    out[k++] = (uint8_t)(d[0] ^ d[1] ^ d[2] ^ d[4]);
  }
  return k;
}
// The bits a pattern keeps
static int puncture(uint8_t *out,uint8_t const *in,int n,char const *pattern){
  int const period = (int)strlen(pattern);
  int k = 0;
  for(int i=0; i < n; i++)
    if(pattern[i % period] == '1')
      out[k++] = in[i];
  return k;
}
static char const P1[] = "1" "1011" "1011" "1011" "1011" "1011" "1011" "1011" "1011" "1011" "1011" "1011"
  "1011" "1011" "1011" "1011";
static char const P2[] = "111111111110";
static char const P3[] = "11111110";

// Interleaved, randomized and mapped to symbols after the sync burst
static void payload_symbols(int8_t out[184],uint8_t const type3[368]){
  static uint8_t const randomizer[46] = {
    0xD6, 0xB5, 0xE2, 0x30, 0x82, 0xFF, 0x84, 0x62, 0xBA, 0x4E, 0x96, 0x90, 0xD8, 0x98, 0xDD, 0x5D,
    0x0C, 0xC8, 0x52, 0x43, 0x91, 0x1D, 0xF8, 0x6E, 0x68, 0x2F, 0x35, 0xDA, 0x14, 0xEA, 0xCD, 0x76,
    0x19, 0x8D, 0xD5, 0x80, 0xD1, 0x33, 0x87, 0x13, 0x57, 0x18, 0x2D, 0x29, 0x78, 0xC3,
  };
  uint8_t type4[368];
  for(long i=0; i < 368; i++)
    type4[(45 * i + 92 * i * i) % 368] = type3[i];
  for(int i=0; i < 368; i++)
    type4[i] ^= (randomizer[i / 8] >> (7 - i % 8)) & 1;
  for(int i=0; i < 184; i++){
    int const dibit = type4[2*i] << 1 | type4[2*i+1];
    static int8_t const level[4] = { +1, +3, -1, -3 }; // 00, 01, 10, 11
    out[i] = level[dibit];
  }
}
static void sync(int8_t out[8],uint16_t word){
  static int8_t const level[4] = { +1, +3, -1, -3 };
  for(int i=0; i < 8; i++)
    out[i] = level[(word >> (14 - 2*i)) & 3];
}

void gen_lsf_frame(int8_t out[192],uint8_t const lsf[30]){
  uint8_t bits[240],coded[488],type3[368];
  unpack(bits,lsf,240);
  convolve(coded,bits,240);
  puncture(type3,coded,488,P1);
  sync(out,0x55F7);
  payload_symbols(out + 8,type3);
}

// Golay(24,12): the 12 data bits, the remainder of data x^11 by x^11 + x^10 + x^6 + x^5 + x^4 + x^2 + 1,
// and a bit that makes the word's weight even
static uint32_t golay(uint32_t data){
  uint32_t r = data << 11;
  for(int i=22; i >= 11; i--)
    if((r >> i) & 1)
      r ^= 0xC75u << (i - 11);
  uint32_t const word = (data << 11 | r) << 1;
  return word | (uint32_t)(__builtin_popcount(word) & 1);
}

void gen_stream_frame(int8_t out[192],uint8_t const lsf[30],int counter,uint16_t fn,uint8_t const payload[16]){
  uint8_t type3[368];
  // The LICH: 40 bits of the LSF, the counter, 5 zeros, in four Golay words
  uint8_t lich[6];
  memcpy(lich,lsf + 5 * counter,5);
  lich[5] = (uint8_t)(counter << 5);
  uint8_t lbits[48];
  unpack(lbits,lich,48);
  for(int w=0; w < 4; w++){
    uint32_t d = 0;
    for(int i=0; i < 12; i++)
      d = d << 1 | lbits[12*w + i];
    uint32_t const word = golay(d);
    for(int i=0; i < 24; i++)
      type3[24*w + i] = (word >> (23 - i)) & 1;
  }
  uint8_t frame[18],bits[144],coded[296];
  frame[0] = (uint8_t)(fn >> 8);
  frame[1] = (uint8_t)fn;
  memcpy(frame + 2,payload,16);
  unpack(bits,frame,144);
  convolve(coded,bits,144);
  puncture(type3 + 96,coded,296,P2);
  sync(out,0xFF5D);
  payload_symbols(out + 8,type3);
}

void gen_packet_frame(int8_t out[192],uint8_t const chunk[25],int metadata){
  uint8_t bytes[26],bits[206],coded[420],type3[368];
  memcpy(bytes,chunk,25);
  bytes[25] = (uint8_t)(metadata << 2);
  unpack(bits,bytes,206);
  convolve(coded,bits,206);
  puncture(type3,coded,420,P3);
  sync(out,0x75FF);
  payload_symbols(out + 8,type3);
}

void gen_preamble(int8_t out[192]){
  for(int i=0; i < 192; i++)
    out[i] = (int8_t)(i % 2 == 0 ? +3 : -3); // the LSF burst starts +3: the preamble's last is -3
}
void gen_eot(int8_t out[192]){
  for(int i=0; i < 192; i += 8)
    sync(out + i,0x555D);
}

long gen_stream(int8_t *out,struct gen_stream const *t){
  long k = 0;
  if(t->preamble){
    gen_preamble(out + k);
    k += 192;
  }
  if(t->lsf){
    gen_lsf_frame(out + k,t->lsf_bytes);
    k += 192;
  }
  for(int f=0; f < t->frames; f++){
    int const number = t->first + f;
    uint8_t payload[16];
    if(t->payload != NULL)
      memcpy(payload,t->payload[f],16);
    else
      for(int i=0; i < 16; i++)
        payload[i] = (uint8_t)(number * 31 + i * 7);
    uint16_t fn = (uint16_t)(number & 0x7fff);
    if(t->eos && f == t->frames - 1)
      fn |= 0x8000;
    uint8_t const *lsf = t->nlich > 0 ? t->lich[(number / 6) % t->nlich] : t->lsf_bytes;
    gen_stream_frame(out + k,lsf,number % 6,fn,payload);
    k += 192;
  }
  if(t->eot){
    gen_eot(out + k);
    k += 192;
  }
  return k;
}

long gen_packet(int8_t *out,uint8_t const lsf[30],uint8_t const *data,int length){
  long k = 0;
  gen_preamble(out + k);
  k += 192;
  gen_lsf_frame(out + k,lsf);
  k += 192;
  uint8_t all[33 * 25];
  memcpy(all,data,(size_t)length);
  uint16_t const c = gen_crc(data,length);
  all[length] = (uint8_t)(c >> 8);
  all[length + 1] = (uint8_t)c;
  int const total = length + 2;
  for(int f=0, at=0; at < total; f++, at += 25){
    uint8_t chunk[25] = { 0 };
    int const n = total - at < 25 ? total - at : 25;
    memcpy(chunk,all + at,(size_t)n);
    int const metadata = at + 25 >= total ? 0x20 | n : f;
    gen_packet_frame(out + k,chunk,metadata);
    k += 192;
  }
  gen_eot(out + k);
  k += 192;
  return k;
}

// The root raised cosine, alpha 0.5, at 't' symbols from its centre, its integral 1 symbol
static double rrc(double t){
  double const a = 0.5;
  if(fabs(t) < 1e-9)
    return 1.0 - a + 4.0 * a / M_PI;
  if(fabs(fabs(4.0 * a * t) - 1.0) < 1e-9)
    return a / sqrt(2.0) * ((1.0 + 2.0 / M_PI) * sin(M_PI / (4.0 * a)) + (1.0 - 2.0 / M_PI) * cos(M_PI / (4.0 * a)));
  return (sin(M_PI * t * (1.0 - a)) + 4.0 * a * t * cos(M_PI * t * (1.0 + a))) / (M_PI * t * (1.0 - 16.0 * a * a * t * t));
}

float complex *gen_modulate(struct gen_mod_config const *c,int8_t const *symbols,long nsym,long *count){
  double const symrate = 4800.0 * (1.0 + c->ppm * 1e-6);
  long const n = (long)ceil((c->start + c->tail) * c->samprate + nsym * c->samprate / symrate);
  float complex *out = malloc((size_t)(n > 0 ? n : 1) * sizeof *out);
  if(out == NULL)
    return NULL;
  struct gen_rng rng = { c->seed | 1 };
  double const esn0 = pow(10.0,c->esn0_db / 10.0);
  double const sigma = c->esn0_db > 200 ? 0.0 : sqrt(c->samprate / 4800.0 / esn0 / 2.0); // per real dimension
  double phase = 0.0;
  int const span = 8; // symbols each side
  for(long k=0; k < n; k++){
    double const t = ((k + 0.5) / c->samprate - c->start) * symrate;
    double f = 0.0;
    long const lo = (long)floor(t) - span,hi = (long)ceil(t) + span;
    for(long s = lo < 0 ? 0 : lo; s <= hi && s < nsym; s++)
      f += symbols[s] * rrc(t - (double)s);
    f = f * c->deviation / 3.0 + c->carrier;
    out[k] = (float complex)(cexp(I * phase) + sigma * (gen_gauss(&rng) + I * gen_gauss(&rng)));
    phase = fmod(phase + 2.0 * M_PI * f / c->samprate,2.0 * M_PI);
  }
  *count = n;
  return out;
}
