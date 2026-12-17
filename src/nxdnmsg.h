// NXDN layer 3 messages (NXDN TS 1-A v2.1, section 6) for Type-C trunked and conventional systems:
// parsing and the log text
// Copyright 2026, Matthew Kaufman, KA6SQG
#ifndef _NXDNMSG_H
#define _NXDNMSG_H 1

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "nxdnframe.h"

// A message type number means different things on a control channel and on a traffic channel (0x01 is
// VCALL_RESP on the one and VCALL on the other: 1-A table 6.4-12), so a message is always parsed with
// the RF channel type of the frame it came in.
//
// A grant's channel field has one of two layouts, and only the site's SITE_INFO says which (its Channel
// Access Information: a channel number, or a directly assigned frequency, "DFA"). Until one has been read
// the parser leaves the channel out of the messages that name one: it never guesses.
//
// Only a VCALL (and the data call headers) say whether a call is encrypted. No grant does.

enum {
  NXDN_MSG_MAX_OCTETS = 22,     // a UDCH's or FACCH2's layer 3 field
  NXDN_CAC_OCTETS = 18,         // an outbound CAC's: one message of 18 octets, or two of 9
  NXDN_FACCH1_OCTETS = 10,
  NXDN_MAX_ADJACENT = 4,        // most adjacent sites in one ADJ_SITE_INFO (FACCH2, channel version)
};

enum nxdn_msg_type {
  NXDN_MSG_UNKNOWN = 0,
  NXDN_MSG_VCALL, NXDN_MSG_VCALL_IV, NXDN_MSG_VCALL_RESP, NXDN_MSG_VCALL_REC_REQ, NXDN_MSG_VCALL_CONN_RESP,
  NXDN_MSG_VCALL_ASSGN, NXDN_MSG_VCALL_ASSGN_DUP,
  NXDN_MSG_DCALL, NXDN_MSG_DCALL_DATA, NXDN_MSG_DCALL_ACK, NXDN_MSG_DCALL_RESP, NXDN_MSG_DCALL_REC_REQ,
  NXDN_MSG_DCALL_ASSGN, NXDN_MSG_DCALL_ASSGN_DUP, NXDN_MSG_HEAD_DLY,
  NXDN_MSG_TX_REL, NXDN_MSG_TX_REL_EX, NXDN_MSG_IDLE, NXDN_MSG_DISC,
  NXDN_MSG_DST_ID_INFO, NXDN_MSG_SITE_INFO, NXDN_MSG_SRV_INFO, NXDN_MSG_CCH_INFO, NXDN_MSG_ADJ_SITE_INFO,
  NXDN_MSG_FAIL_STAT_INFO,
  NXDN_MSG_REG_RESP, NXDN_MSG_REG_C_RESP, NXDN_MSG_REG_COMM, NXDN_MSG_GRP_REG_RESP,
  NXDN_MSG_AUTH_INQ_REQ, NXDN_MSG_AUTH_INQ_REQ2, NXDN_MSG_AUTH_INQ_RESP2,
  NXDN_MSG_STAT_INQ_REQ, NXDN_MSG_STAT_INQ_RESP, NXDN_MSG_STAT_REQ, NXDN_MSG_STAT_RESP,
  NXDN_MSG_REM_CON_REQ, NXDN_MSG_REM_CON_RESP, NXDN_MSG_REM_CON_E_REQ,
  NXDN_MSG_SDCALL_REQ, NXDN_MSG_SDCALL_DATA, NXDN_MSG_SDCALL_IV, NXDN_MSG_SDCALL_RESP,
  NXDN_MSG_PROP_FORM,
};
// Table 6.4-12, outbound
enum nxdn_msg_type nxdn_msg_type_of(uint8_t code,bool control);
char const *nxdn_msg_type_name(enum nxdn_msg_type t);

// Which coded channel a message came in
enum nxdn_carrier { NXDN_CARRIER_CAC, NXDN_CARRIER_SACCH, NXDN_CARRIER_FACCH1, NXDN_CARRIER_FACCH2, NXDN_CARRIER_UDCH };
char const *nxdn_carrier_name(enum nxdn_carrier c);

// Location ID (6.5.2): a category, then a system code and a site code whose sizes it sets
enum nxdn_category { NXDN_GLOBAL = 0, NXDN_LOCAL = 1, NXDN_REGIONAL = 2, NXDN_CATEGORY_RESERVED = 3 };
static inline enum nxdn_category nxdn_location_category(uint32_t raw){ return (enum nxdn_category)((raw >> 22) & 3); }
int nxdn_location_site_bits(uint32_t raw);   // 12, 5, 8; 0 for the reserved category
uint32_t nxdn_location_system(uint32_t raw);
uint32_t nxdn_location_site(uint32_t raw);
// The radio access number every channel of the site sends: its site code mod 64 (table 6.3-4)
static inline uint8_t nxdn_location_ran(uint32_t raw){ return (uint8_t)(nxdn_location_site(raw) & 63); }
char const *nxdn_category_name(enum nxdn_category c);

// Channel Access Information (6.5.36): how the site names a channel
struct nxdn_access {
  bool known;                   // a SITE_INFO has said
  bool dfa;                     // frequencies; else channel numbers
  uint8_t step;                 // 2 (1.25 kHz) and 3 (3.125 kHz) are defined; 0 and 1 the system's own
  uint8_t base;                 // 1 to 4 defined; 7 the system's own
};
uint64_t nxdn_access_step_hz(struct nxdn_access const *a);  // 0: not a defined step
uint64_t nxdn_access_base_hz(struct nxdn_access const *a);  // 0: not a defined base
// A frequency number's frequency, Hz; 0 unless DFA with a defined step and base (then the
// configuration has to give them)
uint64_t nxdn_access_hz(struct nxdn_access const *a,uint32_t number);

// A channel as a message names it
struct nxdn_chan {
  bool valid;                   // a message named one (the null channel 0 is none)
  bool dfa;
  uint16_t number;              // the channel number (1-1023), or the outbound frequency number
  uint16_t inbound;             // DFA only: the inbound frequency number
  int rate;                     // DFA only: 4800 or 9600 from its bandwidth field; 0 unknown
};

// Call Type (6.5.12)
enum nxdn_call_type {
  NXDN_CALL_BROADCAST = 0,      // one-way group
  NXDN_CALL_CONFERENCE = 1,     // group
  NXDN_CALL_UNSPECIFIED = 2,
  NXDN_CALL_INDIVIDUAL = 4,
  NXDN_CALL_INTERCONNECT = 6,   // telephone
  NXDN_CALL_SPEED_DIAL = 7,     // telephone
};
static inline bool nxdn_call_type_group(int t){ return t == NXDN_CALL_BROADCAST || t == NXDN_CALL_CONFERENCE; }
char const *nxdn_call_type_name(int t);

// Octets 1 to 6 of every call message: CC Option (6.5.11), Call Type, Voice or Data Call Option
// (6.5.13, 6.5.14), source and destination
struct nxdn_call {
  bool valid;
  bool emergency;
  bool location_present;        // H/V: a Location ID follows (a visitor on the control channel)
  bool priority_paging;
  uint8_t call_type;            // enum nxdn_call_type
  bool duplex;
  uint8_t mode;                 // transmission mode, 3 bits: 0 4800 bps EHR, 2 9600 EHR, 3 9600 EFR
  bool has_source;              // false only in the DFA duplicate grant on a traffic channel (6.4-40, 6.4-50)
  uint16_t source;
  uint16_t destination;
};
int nxdn_mode_rate(uint8_t mode);                    // 4800, 9600; 0 for a reserved value
static inline bool nxdn_mode_full_rate(uint8_t mode){ return mode == 3; }

// Cipher Type (6.5.22): 0 none, 1 scramble, 2 DES, 3 AES
enum { NXDN_CIPHER_NONE = 0, NXDN_CIPHER_SCRAMBLE = 1, NXDN_CIPHER_DES = 2, NXDN_CIPHER_AES = 3 };
char const *nxdn_cipher_name(int cipher);

// Channel Structure Information (6.5.35): a superframe is nxdn_structure_frames() long, its SITE_INFO in
// the first
struct nxdn_structure {
  uint8_t broadcast,groups,paging,multipurpose,iterations;
};
static inline int nxdn_structure_frames(struct nxdn_structure const *s){
  return s->broadcast + (s->paging + s->multipurpose) * s->groups * s->iterations;
}

struct nxdn_adjacent {
  uint32_t location;
  uint8_t site_number;
  struct nxdn_chan control;
};

struct nxdn_msg {
  enum nxdn_msg_type type;
  uint8_t code;                 // as sent, 6 bits
  enum nxdn_rf rf;              // of the frame it came in
  enum nxdn_carrier carrier;
  int length;                   // octets
  uint8_t octets[NXDN_MSG_MAX_OCTETS];

  struct nxdn_call call;        // call messages
  bool has_cipher;              // VCALL, DCALL and SDCALL_REQ headers
  uint8_t cipher;
  uint8_t key_id;               // means nothing on its own: 0 is not "clear"
  bool has_iv;                  // VCALL_IV, SDCALL_IV
  uint8_t iv[8];
  struct nxdn_chan channel;     // assignments
  uint8_t call_timer;           // assignments: the 6-bit code of 6.5.32
  bool has_location;            // the site a broadcast message speaks of
  uint32_t location;
  struct nxdn_access access;    // SITE_INFO
  bool has_structure;           // SITE_INFO
  struct nxdn_structure structure;
  uint8_t version;              // SITE_INFO
  uint16_t services;            // SITE_INFO, SRV_INFO (6.5.33)
  bool site_isolated;           // SITE_INFO, SRV_INFO: cut off from its network
  uint8_t adjacent_sites;       // SITE_INFO: how many
  struct nxdn_chan control[2];  // SITE_INFO (channel version), CCH_INFO: the first and second control channels
  bool new_control;             // CCH_INFO: control[0] is where the site is moving
  int nadjacent;                // ADJ_SITE_INFO
  struct nxdn_adjacent adjacent[NXDN_MAX_ADJACENT];
  bool has_cause;               // DISC, responses
  uint8_t cause;
  bool has_status;              // STAT_REQ
  uint8_t status;
  int talkback;                 // TX_REL_EX: 1 transmission permitted, 0 inhibited; -1 not this message
};
static inline bool nxdn_msg_voice_grant(struct nxdn_msg const *m){
  return m->type == NXDN_MSG_VCALL_ASSGN || m->type == NXDN_MSG_VCALL_ASSGN_DUP;
}
static inline bool nxdn_msg_data_grant(struct nxdn_msg const *m){
  return m->type == NXDN_MSG_DCALL_ASSGN || m->type == NXDN_MSG_DCALL_ASSGN_DUP;
}

// One message of 'length' octets (at most NXDN_MSG_MAX_OCTETS) from a frame of RF channel type 'rf'.
// 'access': the site's, or NULL (or not known) if no SITE_INFO has been read
void nxdn_msg_parse(struct nxdn_msg *m,uint8_t const *octets,int length,enum nxdn_rf rf,enum nxdn_carrier carrier,
                    struct nxdn_access const *access);
// The messages of an outbound CAC whose CRC passed: one, or two of nine octets. A filler (message type
// 0) is left out. Returns how many (0 if the CRC failed)
int nxdn_msg_parse_cac(struct nxdn_msg out[2],struct nxdn_block const *cac,struct nxdn_access const *access);
// A FACCH1 (its 80 bits are the message), a UDCH's or FACCH2's (22 octets after the SR) or an assembled
// SACCH superframe (9 octets) from a frame of RF channel type 'rf'. Nothing is checked here: the caller
// passes only blocks whose CRC passed
void nxdn_msg_parse_facch1(struct nxdn_msg *m,struct nxdn_block const *b,enum nxdn_rf rf,struct nxdn_access const *access);
void nxdn_msg_parse_udch(struct nxdn_msg *m,struct nxdn_block const *b,enum nxdn_kind kind,enum nxdn_rf rf,
                         struct nxdn_access const *access);
void nxdn_msg_parse_sacch(struct nxdn_msg *m,uint8_t const octets[NXDN_SACCH_MESSAGE_OCTETS],enum nxdn_rf rf,
                          struct nxdn_access const *access);

// One log line, no newline: e.g. "VCALL_ASSGN conference src=4660 tg=200 9600/EHR emergency chan 677 timer 4".
// A message not read is written whole in hex. 'access' (may be NULL) turns DFA frequency numbers into MHz
int nxdn_msg_describe(char *buf,size_t size,struct nxdn_msg const *m,struct nxdn_access const *access);

#endif
