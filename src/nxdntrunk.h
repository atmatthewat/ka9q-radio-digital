// NXDN trunking (Type-C, NXDN TS 1-A and 1-B) and conventional channels: which grants to follow,
// what a call is and when it ends, whether its voice is clear, from a site's control channel
// messages and the traffic channels being received
// Copyright 2026, Matthew Kaufman, KA6SQG

#ifndef _NXDNTRUNK_H
#define _NXDNTRUNK_H 1

#include <stdbool.h>
#include <stdint.h>

#include "nxdnmsg.h"
#include "nxdnalias.h"

// As p25trunk.h: nothing here does I/O, keeps a clock or allocates after create_nxdn_trunk(). The
// caller passes every message and the time (nanoseconds, any epoch, never decreasing) and is told
// what happened through one handler. One struct nxdn_trunk per site (control channel), or per
// conventional channel; not thread safe.
//
// How a caller uses it. Each control channel message goes to nxdn_trunk_control(). A CALL_START with
// NXDN_TRUNK_F_FOLLOW asks for its traffic channel (freq_hz, at the rate given); from then on each
// frame received there goes to nxdn_trunk_traffic() with the messages decoded from it, and the
// return value says what to do with its voice: decode it or not. A CALL_UPDATE without F_FOLLOW
// means stop receiving the call (its VCALL said encrypted, say); with F_MOVED the call goes on on
// another channel (freq_hz). CALL_END means the call is over. Calls time out in any entry point;
// control loss is noticed only in nxdn_trunk_tick(): call it a few times a second. Messages are
// parsed by the caller (nxdnmsg.h) with the site's channel access, nxdn_trunk_access(). Frames of
// another RAN than nxdn_trunk_ran() should not be passed. The top of nxdntrunk.c says how a call
// lives and how its voice is labelled.

enum {
  NXDN_TRUNK_MAX_CALLS = 32,     // a grant for a new call is refused (NXDN_TRUNK_NOT_TABLE_FULL)
  NXDN_TRUNK_MAX_CHANNELS = 256, // channel numbers in the configuration's table
  NXDN_TRUNK_MAX_ENCRYPTED = 32, // calls remembered as encrypted
  NXDN_TRUNK_MAX_ADJACENT = 16,  // neighbour sites recorded
  NXDN_TRUNK_MAX_FRAME_MSGS = 3, // messages one frame can complete: two FACCH1s and a SACCH superframe
};

// Times, nanoseconds
#define NXDN_TRUNK_CALL_TIMEOUT (3000LL * 1000000)     // no frame and no grant: the call has ended
#define NXDN_TRUNK_CONTROL_LOSS (15LL * 1000000000)    // no control channel message: control lost
#define NXDN_TRUNK_MOVE_WINDOW (1000LL * 1000000)      // a call granted elsewhere within this of its last grant is moved,
#define NXDN_TRUNK_MOVE_SPAN (500LL * 1000000)         // if it had been granted for no longer than this, and not heard
#define NXDN_TRUNK_ENCRYPTED_MEMORY (5LL * 1000000000) // an encrypted call is remembered this long after its last grant
#define NXDN_TRUNK_TX_GAP (1000LL * 1000000)           // no frame of a transmission for this long ends it

// A channel number and its downlink frequency, as the sites file lists them
struct nxdn_trunk_channel {
  uint16_t number;
  uint64_t freq_hz;
};

// Policy. Zero-initialised: follow every call that is not encrypted, data channels not asked for
struct nxdn_trunk_config {
  bool follow_encrypted;      // follow calls whose VCALL said encrypted (their voice is still not decoded)
  bool follow_data;           // follow data call grants (call type NXDN_TRUNK_DATA)
  bool ignore_private;        // do not follow individual and telephone calls
  int max_calls;              // most calls followed at once; 0: no limit but the table's
  uint16_t const *allow;      // group calls on only these groups are followed (copied)
  int nallow;                 // 0: every group
  uint16_t const *deny;       // group calls on these groups are never followed (copied)
  int ndeny;
  struct nxdn_trunk_channel const *channels; // channel numbers to frequencies (copied)
  int nchannels;
  uint64_t base_hz,step_hz;   // or a system's own rule: base + step * number (step 0: none)
  uint64_t dfa_base_hz,dfa_step_hz; // a DFA site with the system's own base or step (6.5.36): these
  int ran;                    // the radio access number to expect; -1: learn it from SITE_INFO
};

enum nxdn_trunk_event_type {
  NXDN_TRUNK_CALL_START,      // a call: freq_hz wanted now if NXDN_TRUNK_F_FOLLOW
  NXDN_TRUNK_CALL_UPDATE,     // a grant refreshed it (F_GRANT), its attributes or the decision changed, or it moved (F_MOVED)
  NXDN_TRUNK_CALL_TALKER,     // its talker became known or changed
  NXDN_TRUNK_CALL_END,        // it ended (end_reason): the channel may be released
  NXDN_TRUNK_SITE,            // site identity, services, control channels or a neighbour site learned or changed
  NXDN_TRUNK_CONTROL,         // control channel messages started arriving, or stopped (F_LOST)
  NXDN_TRUNK_OTHER,           // a grant that cannot be placed, a status message and the like, for the log
  NXDN_TRUNK_CALL_ALIAS,      // the call's alias (its talker's) became known or changed, and no other event said so
};

enum nxdn_trunk_call_type {
  NXDN_TRUNK_GROUP,           // broadcast or conference: destination is the group
  NXDN_TRUNK_UNIT,            // individual: destination is the called unit
  NXDN_TRUNK_TELEPHONE,       // interconnect or speed dial
  NXDN_TRUNK_DATA,            // a data call (only with follow_data)
};

enum nxdn_trunk_end {
  NXDN_TRUNK_END_NONE = 0,
  NXDN_TRUNK_END_DISC,        // DISC
  NXDN_TRUNK_END_TIMEOUT,     // no frame and no grant for NXDN_TRUNK_CALL_TIMEOUT
  NXDN_TRUNK_END_NEW_CALL,    // the channel was granted to another call
  NXDN_TRUNK_END_VCALL,       // the traffic channel's VCALL named another call
};

enum nxdn_trunk_why {         // why a call is not followed
  NXDN_TRUNK_FOLLOWED = 0,
  NXDN_TRUNK_NOT_ENCRYPTED,
  NXDN_TRUNK_NOT_GROUP,       // allow or deny list
  NXDN_TRUNK_NOT_PRIVATE,     // ignore_private
  NXDN_TRUNK_NOT_DATA,        // a data call, follow_data not set
  NXDN_TRUNK_NOT_CHANNEL,     // its channel's frequency is not known
  NXDN_TRUNK_NOT_MAX_CALLS,
  NXDN_TRUNK_NOT_TABLE_FULL,  // CALL_START only, with call_id 0: the call is not tracked
};

// Event flags
#define NXDN_TRUNK_F_FOLLOW     0x0001  // the caller should receive this call
#define NXDN_TRUNK_F_EMERGENCY  0x0002
#define NXDN_TRUNK_F_ENCRYPTED  0x0004  // as the current transmission stands (the last word wins)
#define NXDN_TRUNK_F_ENC_KNOWN  0x0008  // a VCALL or VCALL_IV has said, cipher and key_id are its
#define NXDN_TRUNK_F_REMEMBERED 0x0010  // encrypted because this call was found encrypted moments ago
#define NXDN_TRUNK_F_GRANT      0x0020  // UPDATE: a grant named the call
#define NXDN_TRUNK_F_NEW_TALKER 0x0040  // TALKER: another unit keyed up in the same call
#define NXDN_TRUNK_F_MOVED      0x0080  // UPDATE: the call was granted on another channel (freq_hz, chan)
#define NXDN_TRUNK_F_FULL_RATE  0x0100  // EFR voice (else EHR)
#define NXDN_TRUNK_F_DUPLEX     0x0200
#define NXDN_TRUNK_F_LOST       0x0400  // CONTROL: control lost (else acquired)
#define NXDN_TRUNK_F_ADJACENT   0x0800  // SITE: a neighbour site
#define NXDN_TRUNK_F_TRAFFIC    0x1000  // START: found on a traffic channel, not granted
#define NXDN_TRUNK_F_SEED       0x2000  // START: seed_offset_hz is the control channel's carrier offset
#define NXDN_TRUNK_F_ALIAS_VERIFIED 0x4000 // calls: the alias carried its sum, and it was right

struct nxdn_trunk_event {
  enum nxdn_trunk_event_type type;
  int64_t time;
  uint32_t call_id;           // calls: unique while this nxdn_trunk lives
  enum nxdn_trunk_call_type call_type;
  uint64_t freq_hz;           // calls: downlink, 0 if not known; SITE and CONTROL: a control channel
  struct nxdn_chan chan;      // as granted (not valid for a call found on a traffic channel)
  int rate;                   // bps of the call's channel, 0 if not known
  uint16_t destination;       // group or unit
  uint16_t source;            // 0 until known
  uint16_t prev_source;       // TALKER
  uint32_t flags;             // NXDN_TRUNK_F_*
  enum nxdn_trunk_why why_not;
  uint8_t cipher;             // with F_ENC_KNOWN
  uint8_t key_id;
  enum nxdn_trunk_end end_reason;
  float seed_offset_hz;       // START with F_SEED
  uint32_t location;          // SITE: the site's (or the neighbour's) Location ID
  int ran;                    // SITE: the site's RAN
  char alias[NXDN_ALIAS_TEXT]; // calls: the talker's alias, "" if none is known
  char text[200];             // one log line, no newline
};
typedef void (*nxdn_trunk_handler)(void *arg,struct nxdn_trunk_event const *event);

// What to do with a frame's voice
enum nxdn_trunk_voice {
  NXDN_TRUNK_VOICE_NONE = 0,  // no call there: drop it
  NXDN_TRUNK_VOICE_CLEAR,     // decode
  NXDN_TRUNK_VOICE_ENCRYPTED, // do not decode
};
struct nxdn_trunk_label {
  enum nxdn_trunk_voice decision;
  uint32_t call_id;
  enum nxdn_trunk_call_type call_type;
  uint16_t destination;
  uint16_t source;
  bool emergency;
  bool encrypted;
  bool enc_known;             // a VCALL or VCALL_IV of this transmission said
  uint8_t cipher;
  uint8_t key_id;
  bool full_rate;             // EFR: one 144-bit frame a half (else two 72-bit EHR frames)
  bool rate_known;            // a VCALL or grant gave the transmission mode
};

// One frame from a traffic channel, with the messages it completed (a FACCH1 in either half, a SACCH
// superframe assembled at this frame, a UDCH's or FACCH2's), CRCs passed, parsed with the frame's RF
// type. Frames whose link header failed are not passed
struct nxdn_trunk_frame {
  enum nxdn_kind kind;
  uint64_t number;            // the receiver's frame count
  bool voice[2];              // halves of voice
  int nmsgs;
  struct nxdn_msg const *msgs[NXDN_TRUNK_MAX_FRAME_MSGS];
};

struct nxdn_trunk_call {
  uint32_t id;
  enum nxdn_trunk_call_type type;
  uint8_t nxdn_call_type;     // as the messages give it (6.5.12)
  uint64_t freq_hz;
  struct nxdn_chan chan;
  int rate;
  bool full_rate,rate_known;
  uint16_t destination;
  uint16_t source;
  uint16_t grant_source;      // the unit the grants name: the one that began the conversation
  bool emergency;
  bool duplex;
  bool encrypted,enc_known,remembered;
  uint8_t cipher,key_id;
  bool in_transmission;
  bool had_voice;
  bool followed;
  enum nxdn_trunk_why why_not;
  int64_t started;
  int64_t last_activity;      // last frame, or start
  int64_t last_grant;         // INT64_MIN if never granted
  char alias[NXDN_ALIAS_TEXT]; // the talker's (nxdnalias.h), "" if none is known
  bool alias_verified;
};

struct nxdn_trunk_adjacent {
  uint32_t location;
  uint8_t site_number;
  struct nxdn_chan control;
  uint64_t control_hz;
};
struct nxdn_trunk_site {
  bool known;                 // a SITE_INFO seen
  uint32_t location;
  int ran;                    // -1 not known
  struct nxdn_access access;
  uint16_t services;
  bool isolated;
  struct nxdn_chan control[2];
  uint64_t control_hz[2];
  bool control_up;
  int64_t last_control;
  int nadjacent;
  struct nxdn_trunk_adjacent adjacent[NXDN_TRUNK_MAX_ADJACENT];
};

struct nxdn_trunk;
struct nxdn_trunk *create_nxdn_trunk(struct nxdn_trunk_config const *config,nxdn_trunk_handler handler,void *arg);
void delete_nxdn_trunk(struct nxdn_trunk *t);

// A message from the control channel (an outbound CAC's; fillers left out)
void nxdn_trunk_control(struct nxdn_trunk *t,struct nxdn_msg const *msg,int64_t now);
// A frame from the traffic channel at freq_hz (as given in CALL_START, or a conventional channel's).
// Returns what to do with its voice (enum nxdn_trunk_voice); nxdn_trunk_label() describes it
int nxdn_trunk_traffic(struct nxdn_trunk *t,uint64_t freq_hz,struct nxdn_trunk_frame const *frame,int64_t now);
struct nxdn_trunk_label const *nxdn_trunk_label(struct nxdn_trunk const *t);
// The receiver on freq_hz lost the frame lock: the transmission there has ended
void nxdn_trunk_signal_lost(struct nxdn_trunk *t,uint64_t freq_hz,int64_t now);
void nxdn_trunk_tick(struct nxdn_trunk *t,int64_t now);

// The control channel's frequency as the caller receives it, and its carrier offset (seeded into
// newly granted channels)
void nxdn_trunk_set_control(struct nxdn_trunk *t,uint64_t freq_hz,float offset_hz);
// A channel's downlink frequency, Hz; 0 if not known
uint64_t nxdn_trunk_chan_hz(struct nxdn_trunk const *t,struct nxdn_chan ch);
// The site's channel access, for parsing; NULL until a SITE_INFO has said
struct nxdn_access const *nxdn_trunk_access(struct nxdn_trunk const *t);
// The RAN frames should carry: configured, or learned; -1 while not known
int nxdn_trunk_ran(struct nxdn_trunk const *t);
struct nxdn_trunk_site const *nxdn_trunk_site(struct nxdn_trunk const *t);
int nxdn_trunk_calls(struct nxdn_trunk const *t,struct nxdn_trunk_call *out,int max);

char const *nxdn_trunk_event_name(enum nxdn_trunk_event_type type);
char const *nxdn_trunk_end_name(enum nxdn_trunk_end reason);
char const *nxdn_trunk_why_name(enum nxdn_trunk_why why);

#endif
