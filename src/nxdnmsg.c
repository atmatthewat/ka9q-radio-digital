// NXDN layer 3 messages: parsing and log text (see nxdnmsg.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "nxdnmsg.h"

// Theory of operation
//
// Every layout here is from NXDN TS 1-A v2.1 section 6.4, cited by figure beside the code that reads
// it, with the elements of 6.5. Octet 0 is two flags and the six-bit message type; the type's meaning
// depends on the RF channel type (table 6.4-12), and a composite control channel's frames are traffic
// framed, so its messages are read as a traffic channel's.
//
// Call messages share octets 1 to 6 (CC Option, Call Type and call option, source, destination); a
// message names which of them it has. The optional Location ID that the CC Option's H/V flag announces
// comes after the fields read here, so it moves nothing.
//
// Two layouts depend on the site. A grant names a channel by number (the channel version) or by
// frequency number (the DFA version), and so do CCH_INFO and ADJ_SITE_INFO; which one only SITE_INFO's
// Channel Access Information says. Without it the channel is left out, never guessed (a grant's call
// fields are the same in both layouts on a control channel, so those are read). SITE_INFO itself is
// read either way: its own layout differs only in its last two octets, which are the control channels
// in the channel version and spare in the DFA version.
//
// Nothing is read past the message's length: a field whose octets are not there is left out. Unknown
// messages, and the parts of known ones not read, stay in octets[] for the log.

// ---------------- names ----------------

enum nxdn_msg_type nxdn_msg_type_of(uint8_t code,bool control){
  switch(code & 0x3F){
  case 0x01: return control ? NXDN_MSG_VCALL_RESP : NXDN_MSG_VCALL;
  case 0x02: return NXDN_MSG_VCALL_REC_REQ;
  case 0x03: return control ? NXDN_MSG_VCALL_CONN_RESP : NXDN_MSG_VCALL_IV;
  case 0x04: return NXDN_MSG_VCALL_ASSGN;
  case 0x05: return NXDN_MSG_VCALL_ASSGN_DUP;
  case 0x07: return control ? NXDN_MSG_UNKNOWN : NXDN_MSG_TX_REL_EX;
  case 0x08: return control ? NXDN_MSG_UNKNOWN : NXDN_MSG_TX_REL;
  case 0x09: return control ? NXDN_MSG_DCALL_RESP : NXDN_MSG_DCALL;
  case 0x0A: return NXDN_MSG_DCALL_REC_REQ;
  case 0x0B: return control ? NXDN_MSG_UNKNOWN : NXDN_MSG_DCALL_DATA;
  case 0x0C: return control ? NXDN_MSG_UNKNOWN : NXDN_MSG_DCALL_ACK;
  case 0x0D: return NXDN_MSG_DCALL_ASSGN_DUP;
  case 0x0E: return NXDN_MSG_DCALL_ASSGN;
  case 0x0F: return control ? NXDN_MSG_UNKNOWN : NXDN_MSG_HEAD_DLY;
  case 0x10: return NXDN_MSG_IDLE;
  case 0x11: return NXDN_MSG_DISC;
  case 0x17: return NXDN_MSG_DST_ID_INFO;
  case 0x18: return control ? NXDN_MSG_SITE_INFO : NXDN_MSG_UNKNOWN;
  case 0x19: return NXDN_MSG_SRV_INFO;
  case 0x1A: return NXDN_MSG_CCH_INFO;
  case 0x1B: return NXDN_MSG_ADJ_SITE_INFO;
  case 0x1C: return control ? NXDN_MSG_UNKNOWN : NXDN_MSG_FAIL_STAT_INFO;
  case 0x20: return control ? NXDN_MSG_REG_RESP : NXDN_MSG_UNKNOWN;
  case 0x22: return control ? NXDN_MSG_REG_C_RESP : NXDN_MSG_UNKNOWN;
  case 0x23: return control ? NXDN_MSG_REG_COMM : NXDN_MSG_UNKNOWN;
  case 0x24: return control ? NXDN_MSG_GRP_REG_RESP : NXDN_MSG_UNKNOWN;
  case 0x28: return control ? NXDN_MSG_AUTH_INQ_REQ : NXDN_MSG_UNKNOWN;
  case 0x2A: return NXDN_MSG_AUTH_INQ_REQ2;
  case 0x2B: return control ? NXDN_MSG_UNKNOWN : NXDN_MSG_AUTH_INQ_RESP2;
  case 0x30: return NXDN_MSG_STAT_INQ_REQ;
  case 0x31: return NXDN_MSG_STAT_INQ_RESP;
  case 0x32: return NXDN_MSG_STAT_REQ;
  case 0x33: return NXDN_MSG_STAT_RESP;
  case 0x34: return NXDN_MSG_REM_CON_REQ;
  case 0x35: return NXDN_MSG_REM_CON_RESP;
  case 0x36: return control ? NXDN_MSG_REM_CON_E_REQ : NXDN_MSG_UNKNOWN;
  case 0x38: return NXDN_MSG_SDCALL_REQ;
  case 0x39: return NXDN_MSG_SDCALL_DATA;
  case 0x3A: return NXDN_MSG_SDCALL_IV;
  case 0x3B: return NXDN_MSG_SDCALL_RESP;
  case 0x3F: return NXDN_MSG_PROP_FORM;
  default: return NXDN_MSG_UNKNOWN;
  }
}

char const *nxdn_msg_type_name(enum nxdn_msg_type t){
  switch(t){
  case NXDN_MSG_UNKNOWN: break;
  case NXDN_MSG_VCALL: return "VCALL";
  case NXDN_MSG_VCALL_IV: return "VCALL_IV";
  case NXDN_MSG_VCALL_RESP: return "VCALL_RESP";
  case NXDN_MSG_VCALL_REC_REQ: return "VCALL_REC_REQ";
  case NXDN_MSG_VCALL_CONN_RESP: return "VCALL_CONN_RESP";
  case NXDN_MSG_VCALL_ASSGN: return "VCALL_ASSGN";
  case NXDN_MSG_VCALL_ASSGN_DUP: return "VCALL_ASSGN_DUP";
  case NXDN_MSG_DCALL: return "DCALL";
  case NXDN_MSG_DCALL_DATA: return "DCALL_DATA";
  case NXDN_MSG_DCALL_ACK: return "DCALL_ACK";
  case NXDN_MSG_DCALL_RESP: return "DCALL_RESP";
  case NXDN_MSG_DCALL_REC_REQ: return "DCALL_REC_REQ";
  case NXDN_MSG_DCALL_ASSGN: return "DCALL_ASSGN";
  case NXDN_MSG_DCALL_ASSGN_DUP: return "DCALL_ASSGN_DUP";
  case NXDN_MSG_HEAD_DLY: return "HEAD_DLY";
  case NXDN_MSG_TX_REL: return "TX_REL";
  case NXDN_MSG_TX_REL_EX: return "TX_REL_EX";
  case NXDN_MSG_IDLE: return "IDLE";
  case NXDN_MSG_DISC: return "DISC";
  case NXDN_MSG_DST_ID_INFO: return "DST_ID_INFO";
  case NXDN_MSG_SITE_INFO: return "SITE_INFO";
  case NXDN_MSG_SRV_INFO: return "SRV_INFO";
  case NXDN_MSG_CCH_INFO: return "CCH_INFO";
  case NXDN_MSG_ADJ_SITE_INFO: return "ADJ_SITE_INFO";
  case NXDN_MSG_FAIL_STAT_INFO: return "FAIL_STAT_INFO";
  case NXDN_MSG_REG_RESP: return "REG_RESP";
  case NXDN_MSG_REG_C_RESP: return "REG_C_RESP";
  case NXDN_MSG_REG_COMM: return "REG_COMM";
  case NXDN_MSG_GRP_REG_RESP: return "GRP_REG_RESP";
  case NXDN_MSG_AUTH_INQ_REQ: return "AUTH_INQ_REQ";
  case NXDN_MSG_AUTH_INQ_REQ2: return "AUTH_INQ_REQ2";
  case NXDN_MSG_AUTH_INQ_RESP2: return "AUTH_INQ_RESP2";
  case NXDN_MSG_STAT_INQ_REQ: return "STAT_INQ_REQ";
  case NXDN_MSG_STAT_INQ_RESP: return "STAT_INQ_RESP";
  case NXDN_MSG_STAT_REQ: return "STAT_REQ";
  case NXDN_MSG_STAT_RESP: return "STAT_RESP";
  case NXDN_MSG_REM_CON_REQ: return "REM_CON_REQ";
  case NXDN_MSG_REM_CON_RESP: return "REM_CON_RESP";
  case NXDN_MSG_REM_CON_E_REQ: return "REM_CON_E_REQ";
  case NXDN_MSG_SDCALL_REQ: return "SDCALL_REQ";
  case NXDN_MSG_SDCALL_DATA: return "SDCALL_DATA";
  case NXDN_MSG_SDCALL_IV: return "SDCALL_IV";
  case NXDN_MSG_SDCALL_RESP: return "SDCALL_RESP";
  case NXDN_MSG_PROP_FORM: return "PROP_FORM";
  }
  return "UNKNOWN";
}

char const *nxdn_carrier_name(enum nxdn_carrier c){
  switch(c){
  case NXDN_CARRIER_CAC: return "CAC";
  case NXDN_CARRIER_SACCH: return "SACCH";
  case NXDN_CARRIER_FACCH1: return "FACCH1";
  case NXDN_CARRIER_FACCH2: return "FACCH2";
  case NXDN_CARRIER_UDCH: return "UDCH";
  }
  return "?";
}

char const *nxdn_call_type_name(int t){
  switch(t){
  case NXDN_CALL_BROADCAST: return "broadcast";
  case NXDN_CALL_CONFERENCE: return "conference";
  case NXDN_CALL_UNSPECIFIED: return "unspecified";
  case NXDN_CALL_INDIVIDUAL: return "individual";
  case NXDN_CALL_INTERCONNECT: return "interconnect";
  case NXDN_CALL_SPEED_DIAL: return "speed-dial";
  }
  return "reserved";
}

char const *nxdn_cipher_name(int cipher){
  switch(cipher){
  case NXDN_CIPHER_NONE: return "none";
  case NXDN_CIPHER_SCRAMBLE: return "scramble";
  case NXDN_CIPHER_DES: return "DES";
  case NXDN_CIPHER_AES: return "AES";
  }
  return "?";
}

char const *nxdn_category_name(enum nxdn_category c){
  switch(c){
  case NXDN_GLOBAL: return "global";
  case NXDN_LOCAL: return "local";
  case NXDN_REGIONAL: return "regional";
  case NXDN_CATEGORY_RESERVED: break;
  }
  return "reserved";
}

// ---------------- elements ----------------

// Location ID (6.5.2, table 6.5-1): the category's values are not in order of size
int nxdn_location_site_bits(uint32_t raw){
  switch(nxdn_location_category(raw)){
  case NXDN_GLOBAL: return 12;
  case NXDN_REGIONAL: return 8;
  case NXDN_LOCAL: return 5;
  case NXDN_CATEGORY_RESERVED: break;
  }
  return 0;
}
uint32_t nxdn_location_system(uint32_t raw){
  int const bits = nxdn_location_site_bits(raw);
  return bits == 0 ? 0 : (raw & 0x3FFFFF) >> bits;
}
uint32_t nxdn_location_site(uint32_t raw){
  return raw & ((1u << nxdn_location_site_bits(raw)) - 1u);
}

// Channel Access Information (6.5.36, table 6.5-38) and the DFA frequency (6.5.45)
uint64_t nxdn_access_step_hz(struct nxdn_access const *a){
  return a->step == 2 ? 1250 : a->step == 3 ? 3125 : 0;
}
uint64_t nxdn_access_base_hz(struct nxdn_access const *a){
  switch(a->base){
  case 1: return 100000000;
  case 2: return 330000000;
  case 3: return 400000000;
  case 4: return 750000000;
  default: return 0;
  }
}
uint64_t nxdn_access_hz(struct nxdn_access const *a,uint32_t number){
  if(a == NULL || !a->known || !a->dfa)
    return 0;
  uint64_t const step = nxdn_access_step_hz(a), base = nxdn_access_base_hz(a);
  return step != 0 && base != 0 ? base + step * number : 0;
}

// Transmission mode (tables 6.5-10 and 6.5-11)
int nxdn_mode_rate(uint8_t mode){
  switch(mode & 7){
  case 0: return 4800;
  case 2: case 3: return 9600;
  default: return 0;
  }
}

// Bandwidth (6.5.44, table 6.5-44)
static int bandwidth_rate(uint8_t two){
  switch(two & 3){
  case 0: return 4800;
  case 1: return 9600;
  default: return 0;
  }
}

// ---------------- parsing ----------------

struct reader {
  uint8_t const *o;
  int n;
};
static inline bool has(struct reader const *r,int last){ return last < r->n; }
static inline uint8_t u8(struct reader const *r,int i){ return r->o[i]; }
static inline uint16_t u16(struct reader const *r,int i){ return (uint16_t)((r->o[i] << 8) | r->o[i+1]); }
static inline uint32_t u24(struct reader const *r,int i){ return ((uint32_t)r->o[i] << 16) | u16(r,i+1); }

// Channel (6.5.31): ten bits, 0 the null channel
static struct nxdn_chan numbered(uint16_t bits){
  struct nxdn_chan c = {0};
  bits &= 0x3FF;
  if(bits != 0){
    c.valid = true;
    c.number = bits;
  }
  return c;
}
static struct nxdn_chan direct(uint8_t bw,uint16_t outbound,uint16_t inbound){
  struct nxdn_chan c = { true, true, outbound, inbound, bandwidth_rate(bw) };
  return c;
}

// Octets 1 to 6 of a call message
static void call_header(struct nxdn_msg *m,struct reader const *r){
  if(!has(r,6))
    return;
  struct nxdn_call *h = &m->call;
  h->valid = true;
  h->emergency = (u8(r,1) & 0x80) != 0;
  h->location_present = (u8(r,1) & 0x40) != 0;
  h->priority_paging = (u8(r,1) & 0x20) != 0;
  h->call_type = u8(r,2) >> 5;
  h->duplex = (u8(r,2) & 0x10) != 0;
  h->mode = u8(r,2) & 7;
  h->has_source = true;
  h->source = u16(r,3);
  h->destination = u16(r,5);
}
// Cipher Type and Key ID (6.5.27, 6.5.28) in octet 7
static void cipher(struct nxdn_msg *m,struct reader const *r){
  if(!has(r,7))
    return;
  m->has_cipher = true;
  m->cipher = u8(r,7) >> 6;
  m->key_id = u8(r,7) & 0x3F;
}
// Service Information (6.5.33) at i, Restriction Information (6.5.34) three octets after it: the
// Temporarily Isolated Site bit counts only with the multi-site flag (SIF1)
static void services(struct nxdn_msg *m,struct reader const *r,int i){
  m->services = u16(r,i);
  m->site_isolated = (m->services & 0x8000) != 0 && (u8(r,i+4) & 1) != 0;
}

static bool is_duplicate(enum nxdn_msg_type t){
  return t == NXDN_MSG_VCALL_ASSGN_DUP || t == NXDN_MSG_DCALL_ASSGN_DUP;
}

void nxdn_msg_parse(struct nxdn_msg *m,uint8_t const *octets,int length,enum nxdn_rf rf,enum nxdn_carrier carrier,
                    struct nxdn_access const *access){
  assert(m != NULL);
  memset(m,0,sizeof *m);
  m->talkback = -1;
  m->rf = rf;
  m->carrier = carrier;
  if(length < 0)
    length = 0;
  if(length > NXDN_MSG_MAX_OCTETS)
    length = NXDN_MSG_MAX_OCTETS;
  m->length = length;
  if(length > 0)
    memcpy(m->octets,octets,(size_t)length);
  if(length == 0)
    return;
  if(access != NULL && !access->known)
    access = NULL;
  struct reader const rd = { m->octets, length };
  struct reader const *r = &rd;
  bool const control = rf == NXDN_RF_CONTROL;
  m->code = u8(r,0) & 0x3F;
  m->type = nxdn_msg_type_of(m->code,control);
  // Flags 1 and 2 (6.2) are spare in every message of 1-A, so a message with both set is none of its
  // messages. ARIB STD-B54 sets both for its own, as dsd-neo (GPL-3, Copyright arancormonk) reads them:
  // 0xE1 is a voice call whose call fields start an octet later than VCALL's, so read as VCALL its
  // cipher would come from the wrong octet; also 0xE3, 0xE4, 0xE5, 0xE7 and 0xE8. Such a message is
  // kept whole and nothing of it is read. Station ID (0x17) is let through, as other versions give it
  // flags of its own
  if((u8(r,0) & 0xC0) == 0xC0 && m->code != 0x17){
    m->type = NXDN_MSG_UNKNOWN;
    return;
  }

  switch(m->type){
  case NXDN_MSG_VCALL:       // figure 6.4-1
  case NXDN_MSG_DCALL:       // 6.4-3
  case NXDN_MSG_SDCALL_REQ:  // 6.4-9, 6.4-10 (the header; octet 7 is the cipher in both)
    call_header(m,r);
    cipher(m,r);
    break;
  case NXDN_MSG_VCALL_IV:    // 6.4-2
  case NXDN_MSG_SDCALL_IV:   // 6.4-15
    if(has(r,8)){
      m->has_iv = true;
      memcpy(m->iv,m->octets + 1,8);
    }
    break;
  case NXDN_MSG_VCALL_ASSGN:
  case NXDN_MSG_VCALL_ASSGN_DUP:
  case NXDN_MSG_DCALL_ASSGN:
  case NXDN_MSG_DCALL_ASSGN_DUP:
    if(access == NULL){
      // The call is the same in every layout on a control channel; on a traffic channel the DFA
      // duplicate has no source (6.4-40, 6.4-50)
      if(control)
	call_header(m,r);
      break;
    }
    if(access->dfa && !control && is_duplicate(m->type)){
      // Figures 6.4-40 and 6.4-50: the group in octets 3-4, then the timer, bandwidth and frequencies
      if(!has(r,9))
	break;
      struct nxdn_call *h = &m->call;
      h->valid = true;
      h->emergency = (u8(r,1) & 0x80) != 0;
      h->location_present = (u8(r,1) & 0x40) != 0;
      h->priority_paging = (u8(r,1) & 0x20) != 0;
      h->call_type = u8(r,2) >> 5;
      h->duplex = (u8(r,2) & 0x10) != 0;
      h->mode = u8(r,2) & 7;
      h->destination = u16(r,3);
      m->call_timer = u8(r,5) >> 2;
      m->channel = direct(u8(r,5),u16(r,6),u16(r,8));
      break;
    }
    // Channel version: figures 6.4-35, 6.4-37, 6.4-38, 6.4-45, 6.4-47, 6.4-48: the timer in octet 7's
    // six high bits, the ten-bit channel in its two low bits and octet 8. DFA version: 6.4-36, 6.4-39,
    // 6.4-46, 6.4-49: the timer and bandwidth in octet 7, the outbound frequency number in 8-9, the
    // inbound in 10-11
    call_header(m,r);
    if(!has(r,8))
      break;
    m->call_timer = u8(r,7) >> 2;
    if(!access->dfa)
      m->channel = numbered(u16(r,7));
    else if(has(r,11))
      m->channel = direct(u8(r,7),u16(r,8),u16(r,10));
    break;
  case NXDN_MSG_TX_REL:      // 6.4-6
  case NXDN_MSG_HEAD_DLY:    // 6.4-8
    call_header(m,r);
    break;
  case NXDN_MSG_TX_REL_EX:   // 6.4-7: the TX flag in octet 7
    call_header(m,r);
    if(has(r,7))
      m->talkback = (u8(r,7) & 0x80) != 0;
    break;
  case NXDN_MSG_DISC:        // 6.4-53
  case NXDN_MSG_VCALL_RESP:  // 6.4-28
  case NXDN_MSG_VCALL_CONN_RESP: // 6.4-34
  case NXDN_MSG_DCALL_RESP:  // 6.4-42
  case NXDN_MSG_STAT_RESP:   // 6.4-19
  case NXDN_MSG_SDCALL_RESP: // 6.4-13, 6.4-14
    call_header(m,r);
    if(has(r,7)){
      m->has_cause = true;
      m->cause = u8(r,7);
    }
    break;
  case NXDN_MSG_VCALL_REC_REQ: // 6.4-29
  case NXDN_MSG_DCALL_REC_REQ: // 6.4-43
  case NXDN_MSG_STAT_INQ_REQ:  // 6.4-16
  case NXDN_MSG_STAT_INQ_RESP: // 6.4-17
  case NXDN_MSG_REM_CON_REQ:   // 6.4-20
  case NXDN_MSG_REM_CON_RESP:  // 6.4-21
    call_header(m,r);
    break;
  case NXDN_MSG_STAT_REQ:    // 6.4-18: the status in octet 8
    call_header(m,r);
    if(has(r,8)){
      m->has_status = true;
      m->status = u8(r,8);
    }
    break;
  case NXDN_MSG_SITE_INFO: {
    // Figures 6.4-65 and 6.4-66: Location ID 1-3, Channel Structure Information 4-5 (6.5.35), Service
    // Information 6-7, Restriction Information 8-10, Channel Access Information 11-13 (6.5.36), Version
    // Number 14, Adjacent Site Allocation in octet 15's high four bits; in the channel version the
    // first control channel's ten bits follow it, and then the second's
    if(!has(r,17))
      break;
    m->has_location = true;
    m->location = u24(r,1);
    uint16_t const s = u16(r,4);
    m->has_structure = true;
    m->structure.broadcast = (uint8_t)(s >> 14);
    m->structure.groups = (uint8_t)((s >> 11) & 7);
    m->structure.paging = (uint8_t)((s >> 7) & 15);
    m->structure.multipurpose = (uint8_t)((s >> 4) & 7);
    m->structure.iterations = (uint8_t)(s & 15);
    services(m,r,6);
    m->access.known = true;
    m->access.dfa = (u8(r,11) & 0x80) != 0;
    m->access.step = (u8(r,11) >> 5) & 3;
    m->access.base = (u8(r,11) >> 2) & 7;
    m->version = u8(r,14);
    m->adjacent_sites = u8(r,15) >> 4;
    if(!m->access.dfa){
      m->control[0] = numbered((uint16_t)(u16(r,15) >> 2));
      m->control[1] = numbered(u16(r,16));
    }
    break;
  }
  case NXDN_MSG_SRV_INFO:    // 6.4-67: Location ID 1-3, Service Information 4-5, Restriction Information 6-8
    if(!has(r,8))
      break;
    m->has_location = true;
    m->location = u24(r,1);
    services(m,r,4);
    break;
  case NXDN_MSG_CCH_INFO:
    if(!has(r,7))
      break;
    m->has_location = true;
    m->location = u24(r,1);
    if(access == NULL)
      break;
    if(!access->dfa){
      // 6.4-68: flags Curr, New, Add, Del in octet 4's high bits. Curr names both control channels,
      // New the one being moved to; an added or deleted candidate is no channel to go to
      if(u8(r,4) & 0xC0)
	m->control[0] = numbered(u16(r,4));
      if(u8(r,4) & 0x80)
	m->control[1] = numbered(u16(r,6));
      m->new_control = (u8(r,4) & 0x40) != 0;
    } else {
      // 6.4-69: New (bit 6), Curr1 (bit 3), Curr2 (bit 2) and BW (1) in octet 4, OFN and IFN of the
      // first in 5-8, BW (2) in 9, OFN and IFN of the second in 10-13. FACCH1 carries octets 0 to 8 only
      m->new_control = (u8(r,4) & 0x40) != 0;
      if(has(r,8) && (u8(r,4) & 0x48))
	m->control[0] = direct(u8(r,4),u16(r,5),u16(r,7));
      if(has(r,13) && (u8(r,4) & 0x04))
	m->control[1] = direct(u8(r,9),u16(r,10),u16(r,12));
    }
    break;
  case NXDN_MSG_ADJ_SITE_INFO: {
    // 6.4-70: five octets a site, Location ID, then the Adjacent Site Option (6.5.38) in six bits and the
    // ten-bit control channel. 6.4-71: six a site, Location ID, option and BW, the outbound frequency
    // number. Unused entries have a null Location ID
    if(access == NULL)
      break;
    int const size = access->dfa ? 6 : 5;
    for(int i=1; has(r,i + size - 1) && m->nadjacent < NXDN_MAX_ADJACENT; i += size){
      uint32_t const location = u24(r,i);
      if(location == 0)
	continue;
      struct nxdn_adjacent a = {0};
      a.location = location;
      a.site_number = (u8(r,i+3) >> 2) & 15;
      if(access->dfa)
	a.control = direct(u8(r,i+3),u16(r,i+4),0);
      else {
	a.control = numbered(u16(r,i+3));
	if(!a.control.valid)
	  continue;
      }
      m->adjacent[m->nadjacent++] = a;
    }
    break;
  }
  case NXDN_MSG_FAIL_STAT_INFO: // 6.4-72
    if(has(r,3)){
      m->has_location = true;
      m->location = u24(r,1);
    }
    break;
  default:
    break;
  }
}

static void block_octets(uint8_t *out,struct nxdn_block const *b,int first_bit,int count){
  for(int i=0; i < count; i++)
    out[i] = (uint8_t)nxdn_block_field(b,first_bit + 8 * i,8);
}

// An outbound CAC (1-A 4.5.1.1, the SR of 6.3.1): after the SR, one message of 18 octets, or two of 9
// when the SR says dual (table 6.3-1)
int nxdn_msg_parse_cac(struct nxdn_msg out[2],struct nxdn_block const *cac,struct nxdn_access const *access){
  assert(out != NULL && cac != NULL);
  if(!cac->crc_valid)
    return 0;
  bool const dual = nxdn_sr_dual(nxdn_sr_of(cac));
  int const length = dual ? NXDN_CAC_OCTETS / 2 : NXDN_CAC_OCTETS;
  int n = 0;
  for(int part=0; part < (dual ? 2 : 1); part++){
    uint8_t octets[NXDN_CAC_OCTETS];
    block_octets(octets,cac,8 + 8 * part * (NXDN_CAC_OCTETS / 2),length);
    if((octets[0] & 0x3F) == 0)
      continue; // filler
    nxdn_msg_parse(&out[n++],octets,length,NXDN_RF_CONTROL,NXDN_CARRIER_CAC,access);
  }
  return n;
}
void nxdn_msg_parse_facch1(struct nxdn_msg *m,struct nxdn_block const *b,enum nxdn_rf rf,struct nxdn_access const *access){
  uint8_t octets[NXDN_FACCH1_OCTETS];
  block_octets(octets,b,0,NXDN_FACCH1_OCTETS);
  nxdn_msg_parse(m,octets,NXDN_FACCH1_OCTETS,rf,NXDN_CARRIER_FACCH1,access);
}
void nxdn_msg_parse_udch(struct nxdn_msg *m,struct nxdn_block const *b,enum nxdn_kind kind,enum nxdn_rf rf,
                         struct nxdn_access const *access){
  uint8_t octets[NXDN_MSG_MAX_OCTETS];
  block_octets(octets,b,8,NXDN_MSG_MAX_OCTETS);
  nxdn_msg_parse(m,octets,NXDN_MSG_MAX_OCTETS,rf,kind == NXDN_KIND_FACCH2 ? NXDN_CARRIER_FACCH2 : NXDN_CARRIER_UDCH,access);
}
void nxdn_msg_parse_sacch(struct nxdn_msg *m,uint8_t const octets[NXDN_SACCH_MESSAGE_OCTETS],enum nxdn_rf rf,
                          struct nxdn_access const *access){
  nxdn_msg_parse(m,octets,NXDN_SACCH_MESSAGE_OCTETS,rf,NXDN_CARRIER_SACCH,access);
}

// ---------------- log text ----------------

static void append(char *buf,size_t size,size_t *len,char const *fmt,...) __attribute__((format(printf,4,5)));
static void append(char *buf,size_t size,size_t *len,char const *fmt,...){
  if(*len >= size)
    return;
  va_list ap;
  va_start(ap,fmt);
  int const n = vsnprintf(buf + *len,size - *len,fmt,ap);
  va_end(ap);
  if(n > 0)
    *len += (size_t)n < size - *len ? (size_t)n : size - *len - 1;
}
static void hex(char *buf,size_t size,size_t *len,uint8_t const *o,int n){
  for(int i=0; i < n; i++)
    append(buf,size,len,"%02X",o[i]);
}
static void location(char *buf,size_t size,size_t *len,uint32_t raw){
  append(buf,size,len," %s system %u site %u",nxdn_category_name(nxdn_location_category(raw)),
	 (unsigned)nxdn_location_system(raw),(unsigned)nxdn_location_site(raw));
}
static void channel(char *buf,size_t size,size_t *len,char const *label,struct nxdn_chan const *c,struct nxdn_access const *a){
  if(!c->valid)
    return;
  if(!c->dfa){
    append(buf,size,len," %s %u",label,(unsigned)c->number);
    return;
  }
  uint64_t const hz = nxdn_access_hz(a,c->number);
  if(hz != 0)
    append(buf,size,len," %s %llu.%06llu MHz",label,(unsigned long long)(hz / 1000000),(unsigned long long)(hz % 1000000));
  else
    append(buf,size,len," %s fn %u",label,(unsigned)c->number);
  if(c->rate != 0)
    append(buf,size,len," (%d)",c->rate);
}
static void call_fields(char *buf,size_t size,size_t *len,struct nxdn_msg const *m){
  struct nxdn_call const *c = &m->call;
  if(!c->valid)
    return;
  append(buf,size,len," %s",nxdn_call_type_name(c->call_type));
  if(c->has_source)
    append(buf,size,len," src=%u",(unsigned)c->source);
  append(buf,size,len," %s=%u",nxdn_call_type_group(c->call_type) ? "tg" : "dst",(unsigned)c->destination);
  switch(m->type){
  case NXDN_MSG_TX_REL: case NXDN_MSG_TX_REL_EX: case NXDN_MSG_DISC: case NXDN_MSG_HEAD_DLY:
  case NXDN_MSG_STAT_INQ_REQ: case NXDN_MSG_STAT_INQ_RESP: case NXDN_MSG_STAT_REQ: case NXDN_MSG_STAT_RESP:
  case NXDN_MSG_REM_CON_REQ: case NXDN_MSG_REM_CON_RESP:
    break; // no transmission mode in these
  default:
    {
      int const rate = nxdn_mode_rate(c->mode);
      bool const voice = m->type == NXDN_MSG_VCALL || nxdn_msg_voice_grant(m) || m->type == NXDN_MSG_VCALL_RESP ||
	m->type == NXDN_MSG_VCALL_REC_REQ || m->type == NXDN_MSG_VCALL_CONN_RESP;
      if(rate == 0)
	append(buf,size,len," mode=%u",(unsigned)c->mode);
      else if(voice)
	append(buf,size,len," %d/%s",rate,nxdn_mode_full_rate(c->mode) ? "EFR" : "EHR");
      else
	append(buf,size,len," %d",rate);
    }
    if(c->duplex)
      append(buf,size,len," duplex");
  }
  if(c->emergency)
    append(buf,size,len," emergency");
  if(c->priority_paging)
    append(buf,size,len," priority");
}

int nxdn_msg_describe(char *buf,size_t size,struct nxdn_msg const *m,struct nxdn_access const *access){
  assert(buf != NULL || size == 0);
  size_t len = 0;
  if(size > 0)
    buf[0] = '\0';
  append(buf,size,&len,"%s",nxdn_msg_type_name(m->type));
  if(access != NULL && !access->known)
    access = NULL;
  switch(m->type){
  case NXDN_MSG_UNKNOWN:
    append(buf,size,&len," type=0x%02X on %s:",m->length > 0 ? (unsigned)m->octets[0] : (unsigned)m->code,nxdn_rf_name(m->rf));
    for(int i=0; i < m->length; i++)
      append(buf,size,&len," %02X",(unsigned)m->octets[i]);
    break;
  case NXDN_MSG_VCALL: case NXDN_MSG_DCALL: case NXDN_MSG_SDCALL_REQ:
    call_fields(buf,size,&len,m);
    if(m->has_cipher){
      if(m->cipher == NXDN_CIPHER_NONE)
	append(buf,size,&len," clear");
      else
	append(buf,size,&len," cipher=%s key=%u",nxdn_cipher_name(m->cipher),(unsigned)m->key_id);
    }
    break;
  case NXDN_MSG_VCALL_IV: case NXDN_MSG_SDCALL_IV:
    if(m->has_iv){
      append(buf,size,&len," iv=");
      hex(buf,size,&len,m->iv,8);
    }
    break;
  case NXDN_MSG_VCALL_ASSGN: case NXDN_MSG_VCALL_ASSGN_DUP: case NXDN_MSG_DCALL_ASSGN: case NXDN_MSG_DCALL_ASSGN_DUP:
    call_fields(buf,size,&len,m);
    if(m->channel.valid){
      channel(buf,size,&len,"chan",&m->channel,access);
      if(m->channel.dfa && m->channel.inbound != 0){
	struct nxdn_chan in = m->channel;
	in.number = in.inbound;
	in.rate = 0;
	channel(buf,size,&len,"in",&in,access);
      }
      if(m->call_timer != 0)
	append(buf,size,&len," timer=%u",(unsigned)m->call_timer);
    } else if(access == NULL)
      append(buf,size,&len," chan unknown (no SITE_INFO yet)");
    else
      append(buf,size,&len," no chan");
    break;
  case NXDN_MSG_TX_REL: case NXDN_MSG_HEAD_DLY:
  case NXDN_MSG_VCALL_REC_REQ: case NXDN_MSG_DCALL_REC_REQ:
  case NXDN_MSG_STAT_INQ_REQ: case NXDN_MSG_STAT_INQ_RESP: case NXDN_MSG_REM_CON_REQ: case NXDN_MSG_REM_CON_RESP:
    call_fields(buf,size,&len,m);
    break;
  case NXDN_MSG_TX_REL_EX:
    call_fields(buf,size,&len,m);
    if(m->talkback >= 0)
      append(buf,size,&len," %s",m->talkback ? "tx permitted" : "tx inhibited");
    break;
  case NXDN_MSG_DISC: case NXDN_MSG_VCALL_RESP: case NXDN_MSG_VCALL_CONN_RESP: case NXDN_MSG_DCALL_RESP:
  case NXDN_MSG_STAT_RESP: case NXDN_MSG_SDCALL_RESP:
    call_fields(buf,size,&len,m);
    if(m->has_cause)
      append(buf,size,&len," cause=0x%02X",(unsigned)m->cause);
    break;
  case NXDN_MSG_STAT_REQ:
    call_fields(buf,size,&len,m);
    if(m->has_status)
      append(buf,size,&len," status=%u",(unsigned)m->status);
    break;
  case NXDN_MSG_SITE_INFO:
    if(!m->has_location)
      break;
    location(buf,size,&len,m->location);
    append(buf,size,&len," ran %u",(unsigned)nxdn_location_ran(m->location));
    if(m->access.dfa){
      append(buf,size,&len," frequencies");
      uint64_t const step = nxdn_access_step_hz(&m->access), base = nxdn_access_base_hz(&m->access);
      if(base != 0)
	append(buf,size,&len," base %llu MHz",(unsigned long long)(base / 1000000));
      else
	append(buf,size,&len," base by system (%u)",(unsigned)m->access.base);
      if(step != 0)
	append(buf,size,&len," step %llu Hz",(unsigned long long)step);
      else
	append(buf,size,&len," step by system (%u)",(unsigned)m->access.step);
    } else {
      append(buf,size,&len," channel numbers");
      channel(buf,size,&len,"control",&m->control[0],&m->access);
      channel(buf,size,&len,"second",&m->control[1],&m->access);
    }
    append(buf,size,&len," superframe %d services 0x%04X adjacent %u",nxdn_structure_frames(&m->structure),
	   (unsigned)m->services,(unsigned)m->adjacent_sites);
    if(m->site_isolated)
      append(buf,size,&len," isolated");
    break;
  case NXDN_MSG_SRV_INFO:
    if(!m->has_location)
      break;
    location(buf,size,&len,m->location);
    append(buf,size,&len," services 0x%04X",(unsigned)m->services);
    if(m->site_isolated)
      append(buf,size,&len," isolated");
    break;
  case NXDN_MSG_CCH_INFO:
    if(m->has_location)
      location(buf,size,&len,m->location);
    if(m->new_control)
      append(buf,size,&len," moving");
    channel(buf,size,&len,m->new_control ? "to" : "control",&m->control[0],access);
    channel(buf,size,&len,"second",&m->control[1],access);
    if(!m->control[0].valid && !m->control[1].valid){
      append(buf,size,&len," octets=");
      hex(buf,size,&len,m->octets + 4,m->length - 4);
    }
    break;
  case NXDN_MSG_ADJ_SITE_INFO:
    for(int i=0; i < m->nadjacent; i++){
      append(buf,size,&len," [%u:",(unsigned)m->adjacent[i].site_number);
      location(buf,size,&len,m->adjacent[i].location);
      channel(buf,size,&len,"control",&m->adjacent[i].control,access);
      append(buf,size,&len,"]");
    }
    if(m->nadjacent == 0 && access == NULL){
      append(buf,size,&len," (no SITE_INFO yet) octets=");
      hex(buf,size,&len,m->octets + 1,m->length - 1);
    }
    break;
  case NXDN_MSG_FAIL_STAT_INFO:
    if(m->has_location)
      location(buf,size,&len,m->location);
    if(m->length > 4){
      append(buf,size,&len," condition=");
      hex(buf,size,&len,m->octets + 4,m->length - 4);
    }
    break;
  case NXDN_MSG_DST_ID_INFO:
    // Figure 6.4-74: the Station ID Option (6.5.42), then ASCII letters
    if(m->length > 1){
      append(buf,size,&len," option=0x%02X \"",(unsigned)m->octets[1]);
      for(int i=2; i < m->length; i++){
	uint8_t const c = m->octets[i];
	if(c >= 0x20 && c <= 0x7E && c != '"' && c != '\\')
	  append(buf,size,&len,"%c",c);
	else if(c != 0)
	  append(buf,size,&len,"\\x%02X",(unsigned)c);
      }
      append(buf,size,&len,"\"");
    }
    break;
  case NXDN_MSG_IDLE:
    break;
  default:
    // Not read here: the whole message
    append(buf,size,&len," octets=");
    hex(buf,size,&len,m->octets + 1,m->length - 1);
    break;
  }
  if(m->type == NXDN_MSG_UNKNOWN){
    append(buf,size,&len," octets=");
    hex(buf,size,&len,m->octets,m->length);
  }
  return (int)len;
}
