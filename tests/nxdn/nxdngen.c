// NXDN signal generator from NXDN TS 1-A v2.1 (see nxdngen.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "nxdngen.h"

// ---------- channel coding, 1-A 4.5.1 and 4.5.2 ----------
// Information bits, CRC generator as exponents (highest first, the x^n term included), puncturing
// matrix rows as printed (all ones: none), interleaver rows
struct spec {
  int info;
  int crc[9];
  int ncrc;
  char const *p1,*p2;
  int rows;
};
static struct spec const Specs[GEN_NCHAN] = {
  [GEN_CAC] = { 155, {16, 12, 5, 0}, 4, "1111111", "1011101", 25 },
  [GEN_LONG_CAC] = { 136, {16, 12, 5, 0}, 4, "1111111111111", "0110001110111", 21 },
  [GEN_SHORT_CAC] = { 106, {16, 12, 5, 0}, 4, "1", "1", 21 },
  [GEN_SACCH] = { 26, {6, 5, 2, 1, 0}, 5, "111111", "110110", 5 },
  [GEN_FACCH1] = { 80, {12, 11, 3, 2, 1, 0}, 6, "11", "01", 9 },
  [GEN_UDCH] = { 184, {15, 14, 11, 10, 7, 6, 2, 0}, 8, "1111111", "1011101", 29 },
};
int gen_info_bits(enum gen_chan c){ return Specs[c].info; }
static int punctured(struct spec const *s,int pairs){
  int const period = (int)strlen(s->p1);
  int n = 0;
  for(int k=0; k < pairs; k++)
    n += (s->p1[k % period] == '1') + (s->p2[k % period] == '1');
  return n;
}
int gen_coded_bits(enum gen_chan c){
  struct spec const *s = &Specs[c];
  return punctured(s,s->info + s->crc[0] + 4);
}
void gen_encode(enum gen_chan c,uint8_t const *info,uint8_t *coded){
  struct spec const *s = &Specs[c];
  int const n = s->crc[0];
  int const total = s->info + n + 4;
  uint8_t in[256] = {0};
  // CRC: register preset to ones = the message's first n bits complemented; M(x) x^n mod G(x)
  uint8_t a[256] = {0};
  for(int i=0; i < s->info; i++)
    a[i] = info[i] ^ (i < n ? 1 : 0);
  for(int i=0; i < s->info; i++){
    if(!a[i])
      continue;
    for(int e=0; e < s->ncrc; e++)
      a[i + n - s->crc[e]] ^= 1;
  }
  memcpy(in,info,(size_t)s->info);
  memcpy(in + s->info,a + s->info,(size_t)n);
  // tail: 4 zeros (already)
  // K = 5, G1 = 1 + D^3 + D^4, G2 = 1 + D + D^2 + D^4, G1's output first
  uint8_t conv[512];
  int d1 = 0, d2 = 0, d3 = 0, d4 = 0;
  for(int i=0; i < total; i++){
    int const b = in[i];
    conv[2*i] = (uint8_t)(b ^ d3 ^ d4);
    conv[2*i+1] = (uint8_t)(b ^ d1 ^ d2 ^ d4);
    d4 = d3; d3 = d2; d2 = d1; d1 = b;
  }
  uint8_t p[512];
  int np = 0;
  int const period = (int)strlen(s->p1);
  for(int k=0; k < total; k++){
    if(s->p1[k % period] == '1')
      p[np++] = conv[2*k];
    if(s->p2[k % period] == '1')
      p[np++] = conv[2*k+1];
  }
  // written in rows of 'cols', read out by columns
  int const cols = np / s->rows;
  int o = 0;
  for(int col=0; col < cols; col++)
    for(int row=0; row < s->rows; row++)
      coded[o++] = p[row * cols + col];
}

// ---------- scrambler, 1-A 4.6 (figure 4.6-1, table 4.6-1) ----------
void gen_scramble_sequence(uint8_t out[182]){
  int S[9] = {0, 0, 1, 0, 0, 1, 1, 1, 0}; // S0 .. S8
  for(int i=0; i < 182; i++){
    out[i] = (uint8_t)S[0];
    int const fb = S[0] ^ S[4];
    for(int k=0; k < 8; k++)
      S[k] = S[k+1];
    S[8] = fb;
  }
}

// ---------- frames ----------
static int const Fsw[10] = { -3, 1, -3, 3, -3, -3, 3, 3, -1, 3 }; // 1-A 4.4.4: CDF59
static int dibit_symbol(int b0,int b1){ // table 3.3-1
  static int const map[4] = { 1, 3, -1, -3 }; // 00 01 10 11
  return map[b0 * 2 + b1];
}
void gen_frame_symbols(uint8_t lich7,uint8_t const payload[348],int8_t symbols[192]){
  uint8_t scr[182];
  gen_scramble_sequence(scr);
  for(int i=0; i < 10; i++)
    symbols[i] = (int8_t)Fsw[i];
  // LICH: 7 bits and even parity over the 4 most significant, one bit a symbol: 0 -> 01, 1 -> 11
  int const parity = ((lich7 >> 6) ^ (lich7 >> 5) ^ (lich7 >> 4) ^ (lich7 >> 3)) & 1;
  int const lich8 = (lich7 << 1) | parity;
  for(int i=0; i < 8; i++){
    int const bit = (lich8 >> (7 - i)) & 1;
    symbols[10 + i] = (int8_t)(bit ? -3 : 3);
  }
  for(int i=0; i < 174; i++)
    symbols[18 + i] = (int8_t)dibit_symbol(payload[2*i],payload[2*i+1]);
  for(int i=0; i < 182; i++)
    if(scr[i])
      symbols[10 + i] = (int8_t)-symbols[10 + i];
}

uint64_t gen_next(struct gen_rng *r){
  // splitmix64
  uint64_t z = (r->s += 0x9E3779B97F4A7C15ULL);
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
  return z ^ (z >> 31);
}
double gen_uniform(struct gen_rng *r){
  return ((double)(gen_next(r) >> 11) + 0.5) / 9007199254740992.0;
}
double gen_gauss(struct gen_rng *r){
  double const u = gen_uniform(r), v = gen_uniform(r);
  return sqrt(-2.0 * log(u)) * cos(2.0 * M_PI * v);
}

// Payload layouts from figure 4.6-2 (bits after the LICH)
void gen_build_from(uint8_t lich7,struct gen_sent *sent,int8_t symbols[192]){
  uint8_t payload[348];
  memset(payload,0,sizeof payload);
  for(int i=0; i < 348; i++) // E, post and anything not set: a fixed pattern
    payload[i] = (uint8_t)((i * 7 + 3) % 5 < 2);
  sent->lich = lich7;
  for(int b=0; b < sent->nblocks; b++){
    uint8_t coded[400];
    gen_encode(sent->chan[b],sent->info[b],coded);
    memcpy(payload + sent->offset[b],coded,(size_t)gen_coded_bits(sent->chan[b]));
  }
  for(int h=0; h < 2; h++)
    if(sent->voice[h])
      memcpy(payload + 60 + 144 * h,sent->voice_bits[h],144);
  gen_frame_symbols(lich7,payload,symbols);
}
void gen_build(uint8_t lich7,struct gen_rng *rng,int8_t symbols[192],struct gen_sent *sent){
  memset(sent,0,sizeof *sent);
  int const rf = lich7 >> 5, fct = (lich7 >> 3) & 3, option = (lich7 >> 1) & 3, out = lich7 & 1;
  if(rf == 0){ // control: CAC, long or short
    sent->nblocks = 1;
    sent->chan[0] = out ? GEN_CAC : fct == 1 ? GEN_LONG_CAC : GEN_SHORT_CAC;
  } else if(fct == 1){ // UDCH or FACCH2: the same coding
    sent->nblocks = 1;
    sent->chan[0] = GEN_UDCH;
  } else {
    sent->nblocks = 1;
    sent->chan[0] = GEN_SACCH;
    if(fct != 3){
      for(int h=0; h < 2; h++){
	// steal flag: bit 2 (option's high bit) the first half voice, bit 1 the second half
	bool const voice = fct == 2 && ((option >> (1 - h)) & 1);
	sent->voice[h] = voice;
	if(!voice){
	  sent->chan[sent->nblocks] = GEN_FACCH1;
	  sent->offset[sent->nblocks] = 60 + 144 * h;
	  sent->nblocks++;
	}
      }
    }
  }
  for(int b=0; b < sent->nblocks; b++)
    for(int i=0; i < gen_info_bits(sent->chan[b]); i++)
      sent->info[b][i] = (uint8_t)(gen_next(rng) & 1);
  for(int h=0; h < 2; h++)
    if(sent->voice[h])
      for(int i=0; i < 144; i++)
	sent->voice_bits[h][i] = (uint8_t)(gen_next(rng) & 1);
  gen_build_from(lich7,sent,symbols);
}

// ---------- the modulator ----------
// q(t): the inverse transform of H(f) P(f) (1-A 3.4), t and f in symbol units, real and even:
// 2 * integral over 0 .. (1 + alpha) / 2 of H P cos(2 pi f t), Gauss-Legendre on 64 panels. Its area
// is H(0) P(0) = 1, so a symbol held for ever gives its own deviation (and 3.6's reference sequence
// gives 4 / pi of the outer deviation: tested)
static double const Alpha = 0.2;
enum { Span = 16, Table_per_symbol = 512, Table = 2 * Span * Table_per_symbol + 1 };
static double hp(double f){
  double h;
  if(f <= (1 - Alpha) / 2)
    h = 1;
  else if(f <= (1 + Alpha) / 2)
    h = cos(M_PI / (4 * Alpha) * (2 * f - (1 - Alpha)));
  else
    return 0;
  double const p = f > 0 ? sin(M_PI * f) / (M_PI * f) : 1;
  return h * p;
}
double gen_tx_response(double t){
  static double const x[4] = { -0.8611363115940526, -0.3399810435848563, 0.3399810435848563, 0.8611363115940526 };
  static double const w[4] = { 0.3478548451374538, 0.6521451548625461, 0.6521451548625461, 0.3478548451374538 };
  double const edge = (1 + Alpha) / 2;
  int const panels = 64;
  double sum = 0;
  for(int p=0; p < panels; p++){
    double const a = edge * p / panels, b = edge * (p + 1) / panels;
    for(int k=0; k < 4; k++){
      double const f = (a + b) / 2 + (b - a) / 2 * x[k];
      sum += (b - a) / 2 * w[k] * hp(f) * cos(2 * M_PI * f * t);
    }
  }
  return 2 * sum;
}

struct gen_mod {
  struct gen_mod_config c;
  double inner;           // Hz, an inner symbol's deviation
  double Q[Table];        // integral of q from -Span to t, t = -Span .. Span, normalized to end at 1
  struct gen_rng rng;
  double sigma;
};
struct gen_mod *gen_mod_create(struct gen_mod_config const *c){
  struct gen_mod *m = calloc(1,sizeof *m);
  if(m == NULL)
    return NULL;
  m->c = *c;
  if(m->c.amplitude == 0)
    m->c.amplitude = 1;
  m->inner = (c->rate == 4800 ? 350.0 : 800.0) * c->level;
  // cumulative trapezoid of q on the table's grid
  double prev = gen_tx_response(-Span);
  m->Q[0] = 0;
  for(int i=1; i < Table; i++){
    double const t = -Span + (double)i / Table_per_symbol;
    double const q = gen_tx_response(t);
    m->Q[i] = m->Q[i-1] + (prev + q) / 2 / Table_per_symbol;
    prev = q;
  }
  double const end = m->Q[Table - 1];
  for(int i=0; i < Table; i++)
    m->Q[i] /= end;
  m->rng.s = c->seed;
  double const symrate = c->rate == 4800 ? 2400.0 : 4800.0;
  double const sps = c->samprate / symrate;
  m->sigma = c->esn0_db > 200 ? 0 : m->c.amplitude * sqrt(sps / pow(10.0,c->esn0_db / 10) / 2);
  return m;
}
void gen_mod_delete(struct gen_mod *m){
  free(m);
}
static double Qat(struct gen_mod const *m,double t){
  if(t <= -Span)
    return 0;
  if(t >= Span)
    return 1;
  double const x = (t + Span) * Table_per_symbol;
  int const i = (int)x;
  double const u = x - i;
  if(i >= Table - 1)
    return 1;
  return m->Q[i] + u * (m->Q[i+1] - m->Q[i]);
}
long gen_mod_samples(struct gen_mod const *m,long nsymbols){
  double const symrate = m->c.rate == 4800 ? 2400.0 : 4800.0;
  return (long)ceil((nsymbols + Span + m->c.start) * m->c.samprate / symrate / (1 + m->c.ppm * 1e-6)) + 1;
}
// Phase (radians, without the carrier) at time t symbols from the first symbol's centre:
// 2 pi inner T sum a_k Q(t - k)
static double phase_at(struct gen_mod const *m,int8_t const *symbols,long n,double t){
  double const symrate = m->c.rate == 4800 ? 2400.0 : 4800.0;
  long k0 = (long)floor(t - Span);
  long k1 = (long)ceil(t + Span);
  double sum = 0;
  // whole symbols before k0 contribute a_k (Q = 1): kept as a prefix sum by the caller would be faster;
  // here summed directly in blocks
  long const full_end = k0 < n ? k0 : n; // symbols 0 .. full_end-1 complete
  static long cached_end = -1;
  static double cached_sum = 0;
  static int8_t const *cached_symbols = NULL;
  if(cached_symbols != symbols || full_end < cached_end){
    cached_end = 0;
    cached_sum = 0;
    cached_symbols = symbols;
  }
  if(full_end > 0){
    while(cached_end < full_end)
      cached_sum += symbols[cached_end++];
    sum = cached_sum;
  }
  for(long k = k0 < 0 ? 0 : k0; k <= k1 && k < n; k++)
    sum += symbols[k] * Qat(m,t - k);
  return 2 * M_PI * m->inner / symrate * sum;
}
void gen_mod_run(struct gen_mod *m,int8_t const *symbols,long nsymbols,long first,int count,bool present,
                 float complex *out){
  double const symrate = m->c.rate == 4800 ? 2400.0 : 4800.0;
  for(int i=0; i < count; i++){
    long const n = first + i;
    double const seconds = n / m->c.samprate;
    double const t = seconds * symrate * (1 + m->c.ppm * 1e-6) - m->c.start;
    double complex x = 0;
    if(present){
      double const ph = m->c.phase + 2 * M_PI * m->c.carrier * seconds + phase_at(m,symbols,nsymbols,t);
      x = m->c.amplitude * cexp(I * ph);
    }
    if(m->sigma > 0)
      x += m->sigma * (gen_gauss(&m->rng) + I * gen_gauss(&m->rng));
    out[i] = (float complex)x;
  }
}
