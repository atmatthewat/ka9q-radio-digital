// NXDN frames (NXDN TS 1-A v2.1, 4.4 to 5.3): the framer, which finds frames in the receiver's
// matched-filtered frequency and reads each one's timing, level and carrier from its own symbols; the
// frame split, from 192 symbol levels to the link header and the decoded functional channels; and
// the assembly of a SACCH superframe's four quarters into a message. nxdnframe.c has the theory
//
//   control channel, outbound    FSW 10 | LICH 8 | CAC 150 | E 12 | post 12         (symbols)
//   control channel, inbound     FSW 10 | LICH 8 | long or short CAC 126 | guard 48
//   traffic channel, voice       FSW 10 | LICH 8 | SACCH 30 | two halves of 72: voice or FACCH1
//   traffic channel, data        FSW 10 | LICH 8 | UDCH or FACCH2 174
//
// Type-C and conventional frames only: Type-D (TS 1-E) has other LICH values and an SCCH in place of
// the SACCH
// Copyright 2026, Matthew Kaufman, KA6SQG
#ifndef _NXDNFRAME_H
#define _NXDNFRAME_H 1

#include <stdbool.h>
#include <stdint.h>

#include "nxdnfec.h"

enum {
  NXDN_VOICE_HALF_BITS = 144,  // two 72-bit half-rate (EHR) frames, or one 144-bit full-rate (EFR) frame
  NXDN_EHR_BITS = 72,
  NXDN_EFR_BITS = 144,
  NXDN_SACCH_MESSAGE_OCTETS = 9,
};

// The RF channel type: the LICH's two most significant bits (1-A table 5.2-1)
enum nxdn_rf {
  NXDN_RF_CONTROL = 0,        // RCCH
  NXDN_RF_TRAFFIC = 1,        // RTCH
  NXDN_RF_CONVENTIONAL = 2,   // RDCH
  NXDN_RF_COMPOSITE = 3,      // RTCH_C: a control channel carrying a call, framed as a traffic channel
};

// What a frame carries, by its LICH
enum nxdn_kind {
  NXDN_KIND_CAC,              // outbound control channel
  NXDN_KIND_LONG_CAC,         // inbound
  NXDN_KIND_SHORT_CAC,        // inbound
  NXDN_KIND_SACCH_SINGLE,     // voice framing, the SACCH a message of its own; both halves FACCH1
  NXDN_KIND_SACCH_SUPERFRAME, // voice framing, the SACCH a quarter of a message
  NXDN_KIND_SACCH_IDLE,       // as SACCH_SUPERFRAME, the halves not meant to be received
  NXDN_KIND_UDCH,
  NXDN_KIND_FACCH2,
  NXDN_KIND_RESERVED,
};

struct nxdn_lich {
  uint8_t value;              // 7 bits
  bool parity_valid;
};
static inline enum nxdn_rf nxdn_lich_rf(struct nxdn_lich l){ return (enum nxdn_rf)((l.value >> 5) & 3); }
static inline int nxdn_lich_functional(struct nxdn_lich l){ return (l.value >> 3) & 3; }
static inline int nxdn_lich_option(struct nxdn_lich l){ return (l.value >> 1) & 3; }
static inline bool nxdn_lich_outbound(struct nxdn_lich l){ return (l.value & 1) != 0; }
enum nxdn_kind nxdn_lich_kind(struct nxdn_lich l);
// A control channel frame a radio need not receive: it may hold no valid message, so a CRC that fails
// in it is no lost message (1-C 16.1.2)
bool nxdn_lich_idle(struct nxdn_lich l);
// Whether a voice frame's half (0 first, 1 second) is voice; else a FACCH1
bool nxdn_lich_half_is_voice(struct nxdn_lich l,int half);
// Valid parity and a defined kind
bool nxdn_lich_valid(struct nxdn_lich l);
char const *nxdn_kind_name(enum nxdn_kind kind);
char const *nxdn_rf_name(enum nxdn_rf rf);

// The SR field ahead of every message but a FACCH1's (1-A 6.3)
struct nxdn_sr {
  uint8_t structure;          // 2 bits
  uint8_t ran;                // radio access number; a trunked site's is its site code mod 64
};
struct nxdn_sr nxdn_sr_of(struct nxdn_block const *b);
// Outbound control channel (table 6.3-1): the first frame of a superframe; two 9-octet messages
static inline bool nxdn_sr_superframe_head(struct nxdn_sr s){ return (s.structure & 2) != 0; }
static inline bool nxdn_sr_dual(struct nxdn_sr s){ return (s.structure & 1) != 0; }
// Traffic channel superframe (table 6.3-2): the quarter this SACCH carries, 0 (first) to 3
static inline int nxdn_sr_quarter(struct nxdn_sr s){ return 3 - s.structure; }

// One frame split and decoded
struct nxdn_frame {
  struct nxdn_lich lich;
  enum nxdn_kind kind;
  bool has_block;                       // the main coded channel: CAC, SACCH, UDCH or FACCH2 by kind
  struct nxdn_block block;
  bool has_facch1[2];
  struct nxdn_block facch1[2];
  bool has_voice[2];
  uint8_t voice[2][NXDN_VOICE_HALF_BITS]; // as sent (descrambled), one bit per byte
  float voice_confidence[2];            // mean over the half, 0 to 1
};
// 'symbols': the frame's 192 symbol levels, +-1 and +-3 nominal, the sync word first, still scrambled
void nxdn_split_frame(struct nxdn_frame *f,float const symbols[NXDN_FRAME_SYMBOLS]);
// The frame's soft bits after the LICH, descrambled (NXDN_PAYLOAD_BITS), as nxdn_decode_block() takes them
void nxdn_frame_soft(float soft[NXDN_PAYLOAD_BITS],float const symbols[NXDN_FRAME_SYMBOLS]);

// The four quarters of a SACCH superframe -> the 9-octet message (1-A 6.3.3). The quarters must be in
// order, of one RAN, with no frame between them
struct nxdn_sacch_assembler {
  uint8_t octets[NXDN_SACCH_MESSAGE_OCTETS];
  int next;                   // the quarter expected next; -1 none
  uint64_t frame;             // the last quarter's frame number
  uint8_t ran;
};
void nxdn_sacch_reset(struct nxdn_sacch_assembler *a);
// 'number' counts the channel's frames, lost ones too. True when this completes a message (out)
bool nxdn_sacch_add(struct nxdn_sacch_assembler *a,struct nxdn_block const *sacch,uint64_t number,
                    uint8_t out[NXDN_SACCH_MESSAGE_OCTETS]);

#endif
