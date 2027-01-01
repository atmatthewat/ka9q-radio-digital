// Yaesu System Fusion (YSF) channel coding: the frame sync word, the frame information channel
// (FICH), the data channels of a header frame and of V/D mode 2 (DN), the DN voice channel's
// repetition code and whitening, and the field layouts. A frame is 480 symbols (100 ms at 4800
// symbols a second): sync 20 | FICH 100 | five blocks of 72. ysffec.c has the theory
// Copyright 2026, Chris Hanson
#ifndef _YSFFEC_H
#define _YSFFEC_H 1

#include <stdbool.h>
#include <stdint.h>

enum {
  YSF_FRAME_SYMBOLS = 480,
  YSF_SYNC_SYMBOLS = 20,
  YSF_FICH_SYMBOLS = 100,
  YSF_BLOCKS = 5,
  YSF_BLOCK_SYMBOLS = 72,
  YSF_PAYLOAD_START = YSF_SYNC_SYMBOLS + YSF_FICH_SYMBOLS, // the first block's first symbol
  YSF_WHITENING_BITS = 160,
  YSF_DN_DCH_OCTETS = 10,     // V/D mode 2: a data channel's message, per frame
  YSF_CSD_OCTETS = 20,        // a header or terminator's CSD1 or CSD2
  YSF_DN_VOICE_BITS = 104,    // V/D mode 2: one AMBE+2 frame with its repetition code, per block
  YSF_AMBE_BITS = 49,         // its information bits, in the order the vocoder takes them
  YSF_VW_VOICE_BITS = 144,    // Voice FR: one IMBE frame per block, coded and interleaved as P25 Phase 1's
};

// The frame sync word D471C9634D as symbol levels (dibit 01 is +3, 00 +1, 10 -1, 11 -3)
extern int8_t const Ysf_frame_sync[YSF_SYNC_SYMBOLS];

// The whitening sequence the data and voice channels are XORed with: the spec's PN(9,5) from the
// register 1 1100 1001, its low bit first, run as s(k+9) = s(k+4) xor s(k) (x^9 + x^4 + 1). Fills
// out[0..159] with 0s and 1s
void ysf_whitening(uint8_t out[YSF_WHITENING_BITS]);

// A frame's soft bits: two per symbol, the dibit's first (sign: 1 for -1 and -3) and second
// (outer: 1 for +3 and -3), each positive for a 0, from levels +-1, +-3 nominal
void ysf_soft_bits(float *soft,float const *levels,int nsymbols);

// The convolutional code of the FICH and the data channels: K = 5, rate 1/2, G1 = 1 + D3 + D4,
// G2 = 1 + D + D2 + D4, four zero tail bits, the two outputs of each input bit sent as one dibit.
// The dibits are interleaved by writing them in rows of 'columns', 20 rows, reading out by
// columns: the coded dibit i*columns + j is sent as dibit i + 20 j. 'soft' is ysf_soft_bits() of the
// 20*columns sent dibits; out[] gets the 20*columns decoded bits, the tail included. Returns the
// sent bits the decoded path disagrees with (hard decisions)
int ysf_viterbi(uint8_t *out,float const *soft,int columns);
// The inverse, for the tests: 20*columns input bits (the last four 0) to 20*columns dibits as 0-3,
// the first bit high
void ysf_conv_encode(uint8_t *dibits,uint8_t const *in,int columns);

// The FICH, 32 bits, MSB first: FI 2 CS 2 CM 2 BN 2 | BT 2 FN 3 FT 3 | - - MR 3 VoIP DT 2 | SQL SC 7
// (the spec's Figure 4-9 and Table 4-1; SC is the squelch code, which radios now call the DG-ID. Bits
// 15 and 14 are reserved in revision 1.01; other decoders read 14 as narrow deviation. It is not used:
// the framer reads each frame's level)
enum ysf_fi { YSF_FI_HEADER = 0, YSF_FI_COMMUNICATION = 1, YSF_FI_TERMINATOR = 2, YSF_FI_TEST = 3 };
enum ysf_dt { YSF_DT_VD1 = 0, YSF_DT_DATA_FR = 1, YSF_DT_VD2 = 2, YSF_DT_VOICE_FR = 3 };
struct ysf_fich {
  uint32_t value;
  bool valid;               // its CRC passed
  int errors;               // bits the Viterbi decoder corrected (not the Golay code's)
};
static inline int ysf_fich_fi(uint32_t f){ return (f >> 30) & 3; }
static inline int ysf_fich_cs(uint32_t f){ return (f >> 28) & 3; }
static inline int ysf_fich_cm(uint32_t f){ return (f >> 26) & 3; }  // 0 group (CQ), 1 radio ID, 3 individual
static inline int ysf_fich_bn(uint32_t f){ return (f >> 24) & 3; }
static inline int ysf_fich_bt(uint32_t f){ return (f >> 22) & 3; }
static inline int ysf_fich_fn(uint32_t f){ return (f >> 19) & 7; }  // frame in the superframe, 0 first
static inline int ysf_fich_ft(uint32_t f){ return (f >> 16) & 7; }  // the superframe's last
static inline int ysf_fich_mr(uint32_t f){ return (f >> 11) & 7; }
static inline bool ysf_fich_voip(uint32_t f){ return (f >> 10) & 1; }
static inline int ysf_fich_dt(uint32_t f){ return (f >> 8) & 3; }
static inline bool ysf_fich_sql(uint32_t f){ return (f >> 7) & 1; }
static inline int ysf_fich_sc(uint32_t f){ return f & 0x7f; }
char const *ysf_fi_name(int fi);
char const *ysf_dt_name(int dt);

// The FICH from a frame's soft bits (ysf_soft_bits() of all 480 symbols): the Viterbi decoder over
// its 100 dibits (5 columns), four Golay(24,12) words, 32 bits and a CRC-CCITT
void ysf_fich_decode(struct ysf_fich *f,float const soft[2 * YSF_FRAME_SYMBOLS]);
// The other way, for the tests: the 100 FICH symbols' dibits
void ysf_fich_encode(uint8_t dibits[YSF_FICH_SYMBOLS],uint32_t value);

// A data channel: 'octets' after its CRC and whitening
struct ysf_dch {
  uint8_t octets[YSF_CSD_OCTETS];
  int noctets;
  bool valid;
  int errors;
};
// V/D mode 2: the first 20 symbols of each block, 5 columns: 80 bits and a CRC-CCITT -> 10 octets
void ysf_dn_dch_decode(struct ysf_dch *d,float const soft[2 * YSF_FRAME_SYMBOLS]);
void ysf_dn_dch_encode(uint8_t dibits[YSF_FRAME_SYMBOLS],uint8_t const octets[YSF_DN_DCH_OCTETS]);
// A header or terminator: CSD1 from the first 36 symbols of each block, CSD2 from the last 36, 9
// columns: 160 bits and a CRC-CCITT -> 20 octets each. which: 0 CSD1, 1 CSD2
void ysf_csd_decode(struct ysf_dch *d,float const soft[2 * YSF_FRAME_SYMBOLS],int which);
void ysf_csd_encode(uint8_t dibits[YSF_FRAME_SYMBOLS],uint8_t const octets[YSF_CSD_OCTETS],int which);

// V/D mode 2's voice in block 'block' (0-4): the last 52 symbols, 104 bits sent as 26 rows of 4,
// whitened; the first 81 are the AMBE+2 frame's first 27 bits three times each, then its other 22,
// then one spare. bits[] gets the 49 bits (majority votes for the first 27); 'errors' the triples
// that were not unanimous among the 12 (u0) and the 27 bits
struct ysf_ambe {
  uint8_t bits[YSF_AMBE_BITS];
  int errors_u0;
  int errors;
};
// The count of triples not unanimous (errors, errors_u0) as the vocoder's AMBE+2 rule counts Golay
// corrections (see ysffec.c)
int ysf_dn_golay_scale(int triples);
void ysf_dn_voice(struct ysf_ambe *a,uint8_t const frame_bits[2 * YSF_FRAME_SYMBOLS],int block);
void ysf_dn_voice_encode(uint8_t frame_bits[2 * YSF_FRAME_SYMBOLS],int block,uint8_t const bits[YSF_AMBE_BITS]);
// Voice FR's in block 'block': all 72 symbols, 144 bits, as P25 Phase 1 sends an IMBE frame
// (p25_imbe_decode() takes them as they are)
void ysf_vw_voice(uint8_t out[YSF_VW_VOICE_BITS],uint8_t const frame_bits[2 * YSF_FRAME_SYMBOLS],int block);
// The first of a Voice FR frame's blocks with voice, from its FICH's FN and FT: 3 in frame 0 of a
// superframe of two (data in blocks 0 to 2), 0 in any other
static inline int ysf_vw_first_voice(int fn,int ft){ return fn == 0 && ft == 1 ? 3 : 0; }

// Hard bits from soft ones (1 where the soft value is negative)
void ysf_hard_bits(uint8_t *bits,float const *soft,int n);

#endif
