// YSF signal generator for the tests (see ysfgen.h)
// Copyright 2026, Chris Hanson
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "ysfgen.h"

uint64_t gen_next(struct gen_rng *r){
  // xorshift64*
  r->s ^= r->s >> 12;
  r->s ^= r->s << 25;
  r->s ^= r->s >> 27;
  return r->s * 2685821657736338717ULL;
}
double gen_uniform(struct gen_rng *r){
  return ((gen_next(r) >> 11) + 0.5) / 9007199254740992.0;
}
double gen_gauss(struct gen_rng *r){
  return sqrt(-2.0 * log(gen_uniform(r))) * cos(2.0 * M_PI * gen_uniform(r));
}

uint32_t gen_fich(int fi,int cm,int fn,int ft,int dt,int dgid){
  // FI 2 CS 2 CM 2 BN 2 | BT 2 FN 3 FT 3 | - DEV MR 3 VoIP DT 2 | SQL SC 7
  return (uint32_t)(fi & 3) << 30 | (uint32_t)(cm & 3) << 26 | (uint32_t)(fn & 7) << 19 | (uint32_t)(ft & 7) << 16
    | (uint32_t)(dt & 3) << 8 | (uint32_t)(dgid & 0x7f);
}

// ---------------- coding ----------------

static void bits_of(uint8_t *out,uint32_t v,int n){
  for(int i=0; i < n; i++)
    out[i] = (v >> (n - 1 - i)) & 1;
}
// CRC-CCITT by long division: M(x) x^16 mod x^16 + x^12 + x^5 + 1, then inverted
static uint16_t crc16(uint8_t const *bits,int n){
  uint8_t r[256 + 16] = {0};
  memcpy(r,bits,(size_t)n);
  static uint8_t const g[17] = {1,0,0,0,1,0,0,0,0,0,0,1,0,0,0,0,1};
  for(int i=0; i < n; i++)
    if(r[i])
      for(int k=0; k < 17; k++)
        r[i + k] ^= g[k];
  uint16_t c = 0;
  for(int k=0; k < 16; k++)
    c = (uint16_t)(c << 1 | r[n + k]);
  return (uint16_t)~c;
}
// Golay(24,12): the 12 data bits, the remainder of d(x) x^11 mod x^11 + x^10 + x^6 + x^5 + x^4 + x^2 + 1, even parity
static void golay(uint8_t out[24],uint8_t const data[12]){
  uint8_t r[23] = {0};
  memcpy(r,data,12);
  static uint8_t const g[12] = {1,1,0,0,0,1,1,1,0,1,0,1};
  for(int i=0; i < 12; i++)
    if(r[i])
      for(int k=0; k < 12; k++)
        r[i + k] ^= g[k];
  memcpy(out,data,12);
  memcpy(out + 12,r + 12,11);
  int p = 0;
  for(int i=0; i < 23; i++)
    p ^= out[i];
  out[23] = (uint8_t)p;
}
// The K = 5 code (G1 = 1 + D3 + D4, G2 = 1 + D + D2 + D4) on 20*cols bits, each output pair a dibit,
// interleaved 20 deep: written in rows of cols, read by columns
static void convolve(uint8_t *dibits,uint8_t const *in,int cols){
  int const n = 20 * cols;
  for(int k=0; k < n; k++){
    int const b0 = in[k], b1 = k >= 1 ? in[k-1] : 0, b2 = k >= 2 ? in[k-2] : 0;
    int const b3 = k >= 3 ? in[k-3] : 0, b4 = k >= 4 ? in[k-4] : 0;
    int const g1 = b0 ^ b3 ^ b4, g2 = b0 ^ b1 ^ b2 ^ b4;
    int const row = k / cols, col = k % cols;
    dibits[row + 20 * col] = (uint8_t)(g1 << 1 | g2);
  }
}
static void whitening(uint8_t out[160]){
  uint8_t s[160 + 9];
  static uint8_t const first[9] = {1,0,0,1,0,0,1,1,1};
  memcpy(s,first,9);
  for(int k=0; k + 9 < 160; k++)
    s[k + 9] = s[k + 4] ^ s[k];
  memcpy(out,s,160);
}
// A data channel: octets, whitened, CRC, four zero bits, convolved
static void data_channel(uint8_t *dibits,uint8_t const *octets,int noctets,int cols){
  uint8_t in[180] = {0},white[160];
  whitening(white);
  int const n = 8 * noctets;
  for(int i=0; i < n; i++)
    in[i] = (uint8_t)(((octets[i / 8] >> (7 - i % 8)) & 1) ^ white[i]);
  bits_of(in + n,crc16(in,n),16);
  convolve(dibits,in,cols);
}

static int8_t level(int dibit){
  static int8_t const levels[4] = { +1, +3, -1, -3 }; // 00 01 10 11
  return levels[dibit & 3];
}

void gen_build(struct gen_frame const *f,int8_t symbols[GEN_FRAME]){
  uint8_t d[GEN_FRAME] = {0}; // dibits
  // sync D471C9634D
  uint64_t const sync = 0xD471C9634DULL;
  for(int i=0; i < 20; i++)
    d[i] = (sync >> (38 - 2 * i)) & 3;
  // FICH
  uint8_t fb[48],in[100] = {0};
  bits_of(fb,f->fich,32);
  bits_of(fb + 32,crc16(fb,32),16);
  for(int w=0; w < 4; w++)
    golay(in + 24 * w,fb + 12 * w);
  convolve(d + 20,in,5);
  int const fi = (f->fich >> 30) & 3, dt = (f->fich >> 8) & 3;
  uint8_t white[160];
  whitening(white);
  if(fi == 0 || fi == 2){
    for(int which=0; which < 2; which++){
      uint8_t c[180];
      data_channel(c,f->csd[which],20,9);
      for(int b=0; b < 5; b++)
        memcpy(d + 120 + 72 * b + 36 * which,c + 36 * b,36);
    }
  } else if(dt == 2){
    uint8_t c[100];
    data_channel(c,f->dch,10,5);
    for(int b=0; b < 5; b++){
      memcpy(d + 120 + 72 * b,c + 20 * b,20);
      // voice: 27 bits three times, 22 once, a spare; whitened; 26 rows of 4
      uint8_t v[104] = {0},bits[104];
      for(int i=0; i < 27; i++)
        v[3*i] = v[3*i+1] = v[3*i+2] = f->dn[b][i];
      memcpy(v + 81,f->dn[b] + 27,22);
      for(int i=0; i < 104; i++)
        v[i] ^= white[i];
      for(int row=0; row < 26; row++)
        for(int col=0; col < 4; col++)
          bits[4 * row + col] = v[26 * col + row];
      for(int i=0; i < 52; i++)
        d[120 + 72 * b + 20 + i] = (uint8_t)(bits[2*i] << 1 | bits[2*i+1]);
    }
  } else if(dt == 3){
    for(int b=0; b < 5; b++)
      for(int i=0; i < 72; i++)
        d[120 + 72 * b + i] = (uint8_t)(f->vw[b][2*i] << 1 | f->vw[b][2*i+1]);
  }
  for(int i=0; i < GEN_FRAME; i++)
    symbols[i] = level(d[i]);
}

// ---------------- the modulator ----------------

// The root of a raised cosine, alpha 0.2, t in symbols, unit area
static double rrc(double t){
  double const a = 0.2;
  if(fabs(t) < 1e-9)
    return 1.0 - a + 4.0 * a / M_PI;
  if(fabs(fabs(t) - 1.0 / (4.0 * a)) < 1e-9)
    return a / sqrt(2.0) * ((1.0 + 2.0 / M_PI) * sin(M_PI / (4.0 * a)) + (1.0 - 2.0 / M_PI) * cos(M_PI / (4.0 * a)));
  return (sin(M_PI * t * (1.0 - a)) + 4.0 * a * t * cos(M_PI * t * (1.0 + a))) / (M_PI * t * (1.0 - 16.0 * a * a * t * t));
}

float complex *gen_modulate(struct gen_mod_config const *c,int8_t const *symbols,long nsymbols,long *count){
  double const symrate = 4800.0 * (1.0 + c->ppm * 1e-6);
  double const hz_per_unit = c->deviation / 3.0;
  long const n = (long)ceil((c->start + c->tail) * c->samprate + nsymbols * c->samprate / symrate);
  float complex *out = malloc((size_t)n * sizeof *out);
  if(out == NULL)
    return NULL;
  struct gen_rng rng = { c->seed | 1 };
  double const esn0 = pow(10.0,c->esn0_db / 10.0);
  double const sigma = c->esn0_db > 200 ? 0.0 : sqrt(c->samprate / 4800.0 / esn0 / 2.0); // per real dimension
  double phase = 0.0;
  int const span = 10; // symbols each side
  for(long k=0; k < n; k++){
    // the frequency midway through the sample's interval, symbols from the first symbol's centre
    double const t = ((k + 0.5) / c->samprate - c->start) * symrate;
    double f = 0.0;
    long const lo = (long)floor(t) - span, hi = (long)ceil(t) + span;
    for(long s = lo < 0 ? 0 : lo; s <= hi && s < nsymbols; s++)
      f += symbols[s] * rrc(t - s);
    f = f * hz_per_unit + c->carrier;
    out[k] = (float complex)(cexp(I * phase) + sigma * (gen_gauss(&rng) + I * gen_gauss(&rng)));
    phase = fmod(phase + 2.0 * M_PI * f / c->samprate,2.0 * M_PI);
  }
  *count = n;
  return out;
}
