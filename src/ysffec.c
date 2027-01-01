// YSF channel coding (see ysffec.h)
// Copyright 2026, Chris Hanson
#include <assert.h>
#include <math.h>
#include <string.h>

#include "dfec.h"
#include "ysffec.h"

// Theory of operation
//
// Where this comes from. Yaesu published the air interface: "Amateur Radio Digital Standards", Yaesu
// Musen, version 1.0 of 15 January 2013, revised since; revision 1.01 of 18 April 2013 was read here,
// and the numbers below are its. The symbol map is its Table 3-1; the FICH's fields Figure 4-9 and
// Table 4-1 (section 4.2.1 (4)) and its coding section 4.5 (1), Figures 4-24 to 4-26; the data
// channels' coding, whitening (PN(9,5), Figure 4-28) and CRC section 4.5 (2); DN voice section
// 4.5 (3), Figure 4-32; VW's voice Figure 4-23 and its first frame after the header section 4.4,
// Figures 4-20 and 4-21; the Golay and convolutional codes Appendices A and B. Where a drawing left the bit
// order open, OP25's YSF receiver (boatbod/op25; ysf_const.h and rx_sync.cc, after gr-ysf by Mathias
// Weyland) and MMDVM were read for it (their licences: docs/ysfd.md, Credits); nothing of theirs is
// copied. Every piece was checked against recordings of a DM32UV and a Yaesu FTX-1: the FICH and
// data channel CRCs pass, and the callsigns read back as sent.
//
// Symbols. 4800 a second, C4FM: dibit 01 is +3, 00 +1, 10 -1, 11 -3, so a dibit's first bit is the
// symbol's sign and its second says outer. The soft bits are the level, clamped at +-2 so that one
// wild symbol cannot outweigh a whole path, and 2 - |level|, clamped at +-1 (as nxdnframe.c).
//
// The convolutional code (FICH, data channels). K = 5 with NXDN's generators. Each input bit's two
// outputs are one dibit, G1 first, and the dibits are interleaved 20 rows deep: written in rows of
// 5 (the FICH, V/D mode 2's data channel) or 9 (a header's CSD), read out by columns. The decoder is
// a 16-state Viterbi decoder over the soft bits, from state 0 to state 0 (four zero tail bits),
// keeping every decision and tracing back once: at most 180 steps.
//
// FICH. 100 dibits: 96 bits, four Golay(24,12) words (dfec.c's code: data first), 48 bits: 32 of
// FICH and a CRC-CCITT (x^16 + x^12 + x^5 + 1, zero preset, sent inverted: dfec.c's crc_ccitt())
// over them. The CRC is what says a FICH is real, and so a frame.
//
// Data channels. V/D mode 2 (DN) gives each frame 20 symbols at the start of each block: 100 dibits,
// coded as the FICH but without the Golay code: 80 bits and their CRC. The superframe's frames carry
// destination, source, downlink and uplink callsigns (10 characters each) in frames 0 to 3, then
// four 5-character remarks (the fourth the radio's ID) in 4 and 5, then data (a position report,
// for one) in 6 and 7. A header or terminator frame carries CSD1 (destination, source) in the first
// 36 symbols of each block and CSD2 (downlink, uplink) in the last 36: 180 dibits, 9 columns, 160
// bits and a CRC. The CRC is computed over the bits as whitened, so it is checked on the bits as
// received, and they are whitened back after.
//
// Whitening. The spec's PN(9,5) from the register 1 1100 1001 (Figure 4-28), which as the sequence
// this runs is s(k+9) = s(k+4) xor s(k) (x^9 + x^4 + 1) from s(0..8) = 1 0 0 1 0 0 1 1 1: the 160
// bits of OP25's table, which this reproduces.
//
// DN voice. The last 52 symbols of each block: 104 bits read 4 to a row into 26 rows, whitened. The
// AMBE+2 frame's 27 most important bits are sent three times each, then its other 22 once, then a
// spare bit. A majority vote takes the first 27, and its disagreements stand in for the error
// counts a vocoder's repeat and mute rules take. The 49 bits are then in the order mbelib takes them
// (OP25 hands them to mbelib's AMBE 2450 parameter decoder unchanged).
//
// Voice FR (VW). Each block is a whole IMBE frame, 144 bits coded and interleaved exactly as a P25
// Phase 1 voice frame (OP25's 144-entry YSF permutation is P25's interleave), so p25p1unit.c's
// decoder takes it as sent. Except one frame: frame 0 of a superframe of two (FN 0, FT 1, the first
// after the header) carries five 72-bit data channel pieces and 72 reserved bits in its first three
// blocks and voice in its last two only (the spec's Figure 4-21; MMDVMHost's YSFControl.cpp takes
// it so too; ysf_vw_first_voice()).

int8_t const Ysf_frame_sync[YSF_SYNC_SYMBOLS] = {
  // D4 71 C9 63 4D: 11 01 01 00 | 01 11 00 01 | 11 00 10 01 | 01 10 00 11 | 01 00 11 01
  -3, +3, +3, +1,  +3, -3, +1, +3,  -3, +1, -1, +3,  +3, -1, +1, -3,  +3, +1, -3, +3,
};

void ysf_whitening(uint8_t out[YSF_WHITENING_BITS]){
  unsigned reg = 0x1c9; // s(0) in bit 0
  for(int i=0; i < YSF_WHITENING_BITS; i++){
    out[i] = reg & 1;
    unsigned const next = (reg ^ (reg >> 4)) & 1;
    reg = (reg >> 1) | (next << 8);
  }
}

static inline float clampf(float v,float lo,float hi){ return v < lo ? lo : hi < v ? hi : v; }

void ysf_soft_bits(float *soft,float const *levels,int nsymbols){
  for(int i=0; i < nsymbols; i++){
    float const v = levels[i];
    soft[2*i] = clampf(v,-2.0f,2.0f);
    soft[2*i+1] = clampf(2.0f - fabsf(v),-1.0f,1.0f);
  }
}
void ysf_hard_bits(uint8_t *bits,float const *soft,int n){
  for(int i=0; i < n; i++)
    bits[i] = soft[i] < 0.0f;
}

// ---------------- the convolutional code ----------------

enum { States = 16, Max_steps = 180 };
static float const Unreached = -1e30f; // a state no path reaches yet (no infinities: the tree builds with unsafe math)
static inline int parity5(unsigned x){ return __builtin_parity(x & 31); }
// The dibit sent for input 'bit' from 'state' (the last four inputs, the newest in bit 0)
static inline int conv_output(int state,int bit){
  unsigned const reg = ((unsigned)state << 1 | (unsigned)bit) & 31;
  return parity5(reg & 0x19) << 1 | parity5(reg & 0x17);
}
// The sent dibit position of coded dibit p
static inline int sent_dibit(int p,int columns){
  return p / columns + 20 * (p % columns);
}

int ysf_viterbi(uint8_t *out,float const *soft,int columns){
  assert(out != NULL && soft != NULL && columns > 0 && 20 * columns <= Max_steps);
  int const n = 20 * columns;
  float metric[States],next[States];
  uint8_t decision[Max_steps][States]; // the predecessor's high bit
  for(int s=0; s < States; s++)
    metric[s] = s == 0 ? 0.0f : Unreached;
  for(int t=0; t < n; t++){
    int const d = sent_dibit(t,columns);
    float const s1 = soft[2*d], s2 = soft[2*d+1];
    for(int ns=0; ns < States; ns++){
      int const bit = ns & 1;
      float best = Unreached;
      uint8_t choice = 0;
      for(int high=0; high < 2; high++){
        int const ps = (ns >> 1) | (high << 3);
        if(metric[ps] <= Unreached)
          continue;
        int const o = conv_output(ps,bit);
        float const m = metric[ps] + ((o & 2) ? -s1 : s1) + ((o & 1) ? -s2 : s2);
        if(m > best){
          best = m;
          choice = (uint8_t)high;
        }
      }
      next[ns] = best;
      decision[t][ns] = choice;
    }
    memcpy(metric,next,sizeof metric);
  }
  int state = 0; // the tail brings it back to 0
  for(int t=n-1; t >= 0; t--){
    out[t] = state & 1;
    state = (state >> 1) | (decision[t][state] << 3);
  }
  // Sent bits the path disagrees with
  int errors = 0;
  state = 0;
  for(int t=0; t < n; t++){
    int const o = conv_output(state,out[t]);
    int const d = sent_dibit(t,columns);
    errors += ((o >> 1) != (soft[2*d] < 0.0f)) + ((o & 1) != (soft[2*d+1] < 0.0f));
    state = ((state << 1) | out[t]) & 15;
  }
  return errors;
}

void ysf_conv_encode(uint8_t *dibits,uint8_t const *in,int columns){
  int const n = 20 * columns;
  int state = 0;
  for(int t=0; t < n; t++){
    dibits[sent_dibit(t,columns)] = (uint8_t)conv_output(state,in[t] & 1);
    state = ((state << 1) | (in[t] & 1)) & 15;
  }
}

// ---------------- FICH ----------------

char const *ysf_fi_name(int fi){
  static char const *names[] = { "header", "communication", "terminator", "test" };
  return names[fi & 3];
}
char const *ysf_dt_name(int dt){
  static char const *names[] = { "V/D1", "data FR", "V/D2", "voice FR" };
  return names[dt & 3];
}

static uint16_t bits16(uint8_t const *b){
  uint16_t v = 0;
  for(int i=0; i < 16; i++)
    v = (uint16_t)(v << 1 | b[i]);
  return v;
}
static void put_bits(uint8_t *b,uint32_t v,int n){
  for(int i=0; i < n; i++)
    b[i] = (v >> (n - 1 - i)) & 1;
}

void ysf_fich_decode(struct ysf_fich *f,float const soft[2 * YSF_FRAME_SYMBOLS]){
  assert(f != NULL && soft != NULL);
  memset(f,0,sizeof *f);
  uint8_t coded[YSF_FICH_SYMBOLS];
  f->errors = ysf_viterbi(coded,soft + 2 * YSF_SYNC_SYMBOLS,5);
  uint8_t bits[48];
  for(int w=0; w < 4; w++){
    int const fixed = golay24_decode(coded + 24 * w);
    if(fixed < 0)
      return;
    memcpy(bits + 12 * w,coded + 24 * w,12);
  }
  if(crc_ccitt(bits,32) != bits16(bits + 32))
    return;
  for(int i=0; i < 32; i++)
    f->value = f->value << 1 | bits[i];
  f->valid = true;
}

// The Golay(24,12) codeword of 12 data bits, data first (dfec.c's code: g(x) = x^11 + x^10 + x^6 +
// x^5 + x^4 + x^2 + 1, then even parity)
static void golay24_encode(uint8_t out[24],uint8_t const data[12]){
  uint32_t reg = 0;
  for(int i=0; i < 12; i++)
    reg = reg << 1 | data[i];
  uint32_t rem = reg << 11;
  for(int i=22; i >= 11; i--)
    if(rem & (1u << i))
      rem ^= 0xC75u << (i - 11); // g(x) with its x^11 term
  uint32_t const word = reg << 11 | (rem & 0x7ff);
  memcpy(out,data,12);
  put_bits(out + 12,rem & 0x7ff,11);
  out[23] = __builtin_parity(word);
}

void ysf_fich_encode(uint8_t dibits[YSF_FICH_SYMBOLS],uint32_t value){
  uint8_t bits[48],in[YSF_FICH_SYMBOLS];
  put_bits(bits,value,32);
  put_bits(bits + 32,crc_ccitt(bits,32),16);
  for(int w=0; w < 4; w++)
    golay24_encode(in + 24 * w,bits + 12 * w);
  memset(in + 96,0,4);
  ysf_conv_encode(dibits,in,5);
}

// ---------------- data channels ----------------

// The soft bits of the data channel's dibits, gathered from the blocks: 'per' symbols from 'offset'
// in each
static void gather(float *out,float const soft[2 * YSF_FRAME_SYMBOLS],int offset,int per){
  for(int b=0; b < YSF_BLOCKS; b++)
    memcpy(out + 2 * per * b,soft + 2 * (YSF_PAYLOAD_START + YSF_BLOCK_SYMBOLS * b + offset),2 * per * sizeof *out);
}
static void scatter(uint8_t dibits[YSF_FRAME_SYMBOLS],uint8_t const *in,int offset,int per){
  for(int b=0; b < YSF_BLOCKS; b++)
    memcpy(dibits + YSF_PAYLOAD_START + YSF_BLOCK_SYMBOLS * b + offset,in + per * b,(size_t)per);
}

// 20*columns dibits' soft bits -> 'octets' octets after their CRC and whitening
static void dch_decode(struct ysf_dch *d,float const *soft,int columns,int octets){
  memset(d,0,sizeof *d);
  uint8_t bits[Max_steps];
  d->errors = ysf_viterbi(bits,soft,columns);
  int const n = 8 * octets;
  if(crc_ccitt(bits,n) != bits16(bits + n))
    return;
  uint8_t white[YSF_WHITENING_BITS];
  ysf_whitening(white);
  for(int i=0; i < n; i++)
    d->octets[i / 8] |= (uint8_t)((bits[i] ^ white[i]) << (7 - i % 8));
  d->noctets = octets;
  d->valid = true;
}
static void dch_encode(uint8_t *dibits,uint8_t const *octets,int columns,int noctets){
  uint8_t white[YSF_WHITENING_BITS],in[Max_steps] = {0};
  ysf_whitening(white);
  int const n = 8 * noctets;
  for(int i=0; i < n; i++)
    in[i] = ((octets[i / 8] >> (7 - i % 8)) & 1) ^ white[i];
  put_bits(in + n,crc_ccitt(in,n),16);
  ysf_conv_encode(dibits,in,columns);
}

void ysf_dn_dch_decode(struct ysf_dch *d,float const soft[2 * YSF_FRAME_SYMBOLS]){
  assert(d != NULL && soft != NULL);
  float s[2 * 100];
  gather(s,soft,0,20);
  dch_decode(d,s,5,YSF_DN_DCH_OCTETS);
}
void ysf_dn_dch_encode(uint8_t dibits[YSF_FRAME_SYMBOLS],uint8_t const octets[YSF_DN_DCH_OCTETS]){
  uint8_t d[100];
  dch_encode(d,octets,5,YSF_DN_DCH_OCTETS);
  scatter(dibits,d,0,20);
}
void ysf_csd_decode(struct ysf_dch *d,float const soft[2 * YSF_FRAME_SYMBOLS],int which){
  assert(d != NULL && soft != NULL && (which == 0 || which == 1));
  float s[2 * 180];
  gather(s,soft,36 * which,36);
  dch_decode(d,s,9,YSF_CSD_OCTETS);
}
void ysf_csd_encode(uint8_t dibits[YSF_FRAME_SYMBOLS],uint8_t const octets[YSF_CSD_OCTETS],int which){
  uint8_t d[180];
  dch_encode(d,octets,9,YSF_CSD_OCTETS);
  scatter(dibits,d,36 * which,36);
}

// ---------------- voice ----------------

static int dn_voice_offset(int block){
  return 2 * (YSF_PAYLOAD_START + YSF_BLOCK_SYMBOLS * block + 20);
}

void ysf_dn_voice(struct ysf_ambe *a,uint8_t const frame_bits[2 * YSF_FRAME_SYMBOLS],int block){
  assert(a != NULL && frame_bits != NULL && block >= 0 && block < YSF_BLOCKS);
  memset(a,0,sizeof *a);
  uint8_t const *cw = frame_bits + dn_voice_offset(block);
  uint8_t white[YSF_WHITENING_BITS],buf[YSF_DN_VOICE_BITS];
  ysf_whitening(white);
  for(int i=0; i < 4; i++)
    for(int j=0; j < 26; j++)
      buf[j + 26 * i] = cw[i + 4 * j] ^ white[j + 26 * i];
  for(int i=0; i < 27; i++){
    int const votes = buf[3*i] + buf[3*i+1] + buf[3*i+2];
    a->bits[i] = votes >= 2;
    if(votes == 1 || votes == 2){
      a->errors++;
      if(i < 12)
        a->errors_u0++;
    }
  }
  memcpy(a->bits + 27,buf + 81,YSF_AMBE_BITS - 27);
}
// The vocoder's rule for AMBE+2 (p25audio.c) repeats a frame when more than 3 bits were corrected in
// its 47 Golay-coded bits (u0 and u1). DN codes 27 bits three times each instead, 81 bits, and a
// triple that was not unanimous is one error among them, so at a given bit error rate the count of
// those triples runs about 81/47 of the Golay corrections. It is given to the rule on that scale,
// rounded: more than 6 triples not unanimous repeats the frame. Measured (ysf-rx noise), at 8 dB
// Es/N0, about 3 % bit errors: 3 % of DN frames repeated, where counting the triples as corrections
// would repeat 24 %, and the Golay rule at that rate about 4 %
int ysf_dn_golay_scale(int triples){
  return (47 * triples + 40) / 81;
}

void ysf_dn_voice_encode(uint8_t frame_bits[2 * YSF_FRAME_SYMBOLS],int block,uint8_t const bits[YSF_AMBE_BITS]){
  uint8_t white[YSF_WHITENING_BITS],buf[YSF_DN_VOICE_BITS];
  ysf_whitening(white);
  for(int i=0; i < 27; i++)
    buf[3*i] = buf[3*i+1] = buf[3*i+2] = bits[i] & 1;
  memcpy(buf + 81,bits + 27,YSF_AMBE_BITS - 27);
  buf[103] = 0;
  uint8_t *cw = frame_bits + dn_voice_offset(block);
  for(int i=0; i < 4; i++)
    for(int j=0; j < 26; j++)
      cw[i + 4 * j] = buf[j + 26 * i] ^ white[j + 26 * i];
}
void ysf_vw_voice(uint8_t out[YSF_VW_VOICE_BITS],uint8_t const frame_bits[2 * YSF_FRAME_SYMBOLS],int block){
  assert(out != NULL && frame_bits != NULL && block >= 0 && block < YSF_BLOCKS);
  memcpy(out,frame_bits + 2 * (YSF_PAYLOAD_START + YSF_BLOCK_SYMBOLS * block),YSF_VW_VOICE_BITS);
}
