// D-STAR channel coding: the radio header (scrambled, interleaved, convolutionally coded, with a CRC),
// the voice frame's AMBE (Golay coded and masked), the slow data's scrambling, and the sync patterns.
// What the air carries, from JARL's D-STAR specification and the decoders that read it (see dstarfec.c)
// Copyright 2026, Chris Hanson
#ifndef _DSTARFEC_H
#define _DSTARFEC_H 1

#include <stdbool.h>
#include <stdint.h>

enum {
  DSTAR_SYMBOL_RATE = 4800,     // GMSK, one bit a symbol
  DSTAR_FRAME_BITS = 96,        // a voice frame, 20 ms: the AMBE, then the slow data
  DSTAR_AMBE_BITS = 72,
  DSTAR_SLOW_BITS = 24,
  DSTAR_SUPERFRAME = 21,        // frames from one slow-data sync (frame 0's) to the next
  DSTAR_AMBE_INFO_BITS = 48,    // the vocoder's (vocoder.h, VOCODER_AMBE)
  DSTAR_HEADER_BITS = 660,      // the radio header on the air
  DSTAR_HEADER_OCTETS = 41,     // decoded: 39 octets and their CRC
  DSTAR_HEADER_SYNC_BITS = 15,
  DSTAR_FRAME_SYNC_BITS = 24,   // in frame 0's slow data
  DSTAR_END_BITS = 48,          // the end of a transmission, in place of a voice frame
};

// The patterns, as sent (first bit first, in the low bit of each octet's place: D-STAR sends each
// octet least significant bit first)
extern uint8_t const Dstar_header_sync[DSTAR_HEADER_SYNC_BITS]; // 111011001010000, after the 1010 preamble
extern uint8_t const Dstar_frame_sync[DSTAR_FRAME_SYNC_BITS];   // 1010101010110100 01101000
extern uint8_t const Dstar_end[DSTAR_END_BITS];                 // 1010 x 8, then 000100110101111 0

// The radio header, decoded: its fields (octets as sent; text is ASCII, padded with spaces)
struct dstar_header {
  uint8_t octets[DSTAR_HEADER_OCTETS];
  uint8_t flags[3];
  char rpt2[9],rpt1[9],ur[9],my[9],suffix[5]; // as sent, NUL ended (not trimmed)
  bool crc_ok;
  float metric;                 // the Viterbi path's distance from what was received (0: clean)
};
// The 660 bits of a radio header as received, soft: each > 0 for a 1, < 0 for a 0, its size the
// confidence (hard bits are +1 and -1). The scrambling and interleaving are undone and the code
// Viterbi decoded. Returns crc_ok
bool dstar_header_decode(struct dstar_header *h,float const in[DSTAR_HEADER_BITS]);
// The fields of a header's 41 octets (as the slow data repeats them); metric 0. Returns crc_ok
bool dstar_header_fields(struct dstar_header *h,uint8_t const octets[DSTAR_HEADER_OCTETS]);
// The header's CRC: CCITT, reflected (x^16 + x^12 + x^5 + 1 taken lsb first), preset 0xffff, inverted,
// over the first 39 octets; sent low octet first
uint16_t dstar_crc(uint8_t const *octets,int n);

// One voice frame's AMBE: the 72 bits as sent. c0 and c1 are Golay (24,12) words, c1 masked by a
// sequence seeded from u0 (AMBE+2's, carried to 24 bits); the other 24 bits are unprotected
struct dstar_ambe {
  uint8_t bits[DSTAR_AMBE_INFO_BITS]; // u0 (12), u1 (12), u2 (24), msb first: vocoder.h's order
  // Bits corrected in c0 and c1 (0-3, or 4: a fourth error seen by the word's parity bit), and of
  // those the ones in u0 and u1 (4 for a word with a fourth error): the counts p25_vocoder_decode()
  // takes (data_errors[0], and the sum), so it repeats a frame with a word it can't trust
  int errors[2];
  int data_errors[2];
};
void dstar_ambe_decode(struct dstar_ambe *f,uint8_t const raw[DSTAR_AMBE_BITS]);
// A frame that looks like noise: c1 needed DSTAR_NOISY_ERRORS corrections or more, which noise nearly
// always does (Golay(23,12) is perfect: every word is within 3 of a codeword) and a signal of any use
// nearly never. Or one with c0 known wrong (a fourth error), u0 and so c1's mask with it. Neither is
// taken as speech: the vocoder conceals it as a lost frame
enum { DSTAR_NOISY_ERRORS = 3 };
bool dstar_ambe_erased(struct dstar_ambe const *f);
// The interleaving: the place on the air of bit i of c0, c1, then the rest
extern uint8_t const Dstar_ambe_order[DSTAR_AMBE_BITS];
// c1's mask for u0: 24 bits, the first sent in bit 23
uint32_t dstar_ambe_mask(uint16_t u0);

// A frame's 24 slow-data bits to its 3 octets (lsb first), descrambled
void dstar_slow_octets(uint8_t out[3],uint8_t const bits[DSTAR_SLOW_BITS]);

#endif
