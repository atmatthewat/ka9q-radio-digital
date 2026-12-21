// Test-side DMR packet data builders, the C counterpart of the C++ cases' input
// builders: data headers written octet by octet from their fields, the header CRC-CCITT,
// the CRC-9 and CRC-32 by long division, confirmed blocks, whole packets with pad and CRC-32, bursts as a
// sink hands them on, a collector around the C assembler, and the application message layouts (IPv4 /
// UDP / ICMP, LRRP, ARS, TMS, Hytera tokens, short data, UDT).
//
// Independence from the C port's parsers: nothing here reads a header, a block or a packet. The channel
// encoders (BPTC(196,96), the rate 3/4 trellis, Golay(20,8), RS(12,9)) are dmrfec.c's:
// they put bits on the air, they do not decide what the bits mean.
// Copyright 2026, Matthew Kaufman, KA6SQG
#ifndef UNIT_DATA_BUILDER_H
#define UNIT_DATA_BUILDER_H 1

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint_least16_t u16ch;   // what a u"" literal holds (no <uchar.h> on macOS)

#include "dmr.h"
#include "dmrmsg.h"
#include "dmrdata.h"
#include "dmrdataapp.h"

// ---------------- std::mt19937, so that seeded cases draw the same numbers as in C++ ----------------

struct mt {
  uint32_t s[624];
  int i;
};
void mt_seed(struct mt *m,uint32_t seed);
uint32_t mt_next(struct mt *m);
// libc++'s std::normal_distribution<float> (Marsaglia's polar method, the second value kept for the next
// call) over std::uniform_real_distribution<float>(-1, 1): the same draws as libc++ makes on macOS
struct gaussf { bool hot; float v; };
float gaussf_next(struct gaussf *g,struct mt *m);

// ---------------- Per-test arena: freed after each test ----------------

void *tmalloc(size_t n);         // zeroed
void tfree_all(void);
size_t arena_mark(void);
void arena_release(size_t mark);   // free what was kept after mark

// ---------------- Octet strings ----------------

enum { OCT_MAX = 3400 };
typedef struct {
  size_t n;
  uint8_t v[OCT_MAX];
} oct;
oct *oct_new(void);              // in the arena, empty
void oct_clear(oct *o);
void oct_put(oct *o,uint8_t b);
void oct_add(oct *o,uint8_t const *p,size_t n);
void oct_cat(oct *o,oct const *other);
void oct_be16(oct *o,uint32_t v);
void oct_be32(oct *o,uint32_t v);
void oct_str(oct *o,char const *s);                  // without the NUL
void oct_utf16(oct *o,u16ch const *s,bool little_endian);
void oct_random(oct *o,size_t n,struct mt *rng);     // each octet the low 8 bits of one draw
void oct_resize(oct *o,size_t n);                    // zero fill
bool oct_eq(oct const *o,uint8_t const *p,size_t n);
#define OCT_ADD(o,...) do { uint8_t const oct_t_[] = {__VA_ARGS__}; oct_add((o),oct_t_,sizeof oct_t_); } while(0)
void pack7(oct *o,char const *s);                    // 7-bit characters, most significant bit first

// ---------------- Bits ----------------

void put_bits(uint8_t *dst,uint64_t value,int n);
uint64_t get_bits(uint8_t const *src,int n);
void octets_to_bits(uint8_t const *octets,size_t n,uint8_t *bits);

// ---------------- CRCs by long division ----------------

enum trate { T_HALF = 0, T_34 = 1, T_FULL = 2 };
size_t t_block_octets(enum trate r);
enum dmr_data_type t_block_type(enum trate r);
char const *t_rate_name(enum trate r);

struct crc_rules {
  bool crc9_serial_first;
  bool crc9_invert;
  unsigned crc9_mask_half, crc9_mask_34, crc9_mask_full;
  bool crc32_swap;
  bool crc32_invert;
  bool crc32_lsb_first;
};
void rules_default(struct crc_rules *r);
struct crc_rules other_crc_rules(void);              // the CRC-32 complemented: the assembler rejects it
uint64_t poly_remainder(uint8_t const *bits,size_t n,uint64_t generator,int width);
unsigned t_crc9(uint8_t const *data,size_t n,unsigned serial,enum trate rate,struct crc_rules const *rules);
void t_crc32(uint8_t const *octets,size_t n,struct crc_rules const *rules,uint8_t out[4]);
uint16_t t_crc_ccitt(uint8_t const *bits,int n);    // inverted, no mask

// ---------------- Data headers ----------------

typedef struct { uint8_t o[10]; } hdr80;

struct pkt_fields {
  bool group, response_requested;
  uint8_t sap;                   // 4
  uint32_t destination, source;
  unsigned blocks_to_follow, pad_octets;
  bool full_message;             // true
  unsigned fragment_seq;
  bool resync;
  unsigned send_seq;
};
void pkt_fields_init(struct pkt_fields *f);
hdr80 unconfirmed_header(struct pkt_fields const *f);
hdr80 confirmed_header(struct pkt_fields const *f);
hdr80 response_header(uint8_t sap,uint32_t destination,uint32_t source,unsigned blocks_to_follow,
                      unsigned response_class,unsigned type,unsigned status);

struct short_fields {
  bool group, response_requested;
  unsigned appended_blocks;
  uint8_t sap;                   // 10
  uint32_t destination, source;
  bool sarq;
  bool full_message;             // true
  unsigned bit_padding, defined_format, source_port, destination_port, status;
};
void short_fields_init(struct short_fields *f);
hdr80 defined_short_header(struct short_fields const *f);
hdr80 raw_short_header(struct short_fields const *f);
hdr80 status_precoded_header(struct short_fields f);

struct udt_fields {
  bool group, response_requested;
  uint8_t sap;
  unsigned format;
  uint32_t destination, source;
  unsigned pad_nibbles;
  unsigned appended_blocks;      // 1
  bool supplementary, protect;
  unsigned opcode;
};
void udt_fields_init(struct udt_fields *f);
hdr80 udt_header(struct udt_fields const *f);

hdr80 proprietary_header(uint8_t sap,uint8_t mfid,uint8_t const vendor[8]);
hdr80 motorola_encryption_header(uint8_t sap,uint8_t algorithm,uint8_t key_id,uint32_t iv,uint8_t mfid);
hdr80 hytera_encryption_header(uint8_t sap,uint8_t algorithm,uint8_t key_id,uint32_t iv);
hdr80 mnis_header(uint8_t message_type,uint8_t application_type,uint16_t packet_number,uint8_t p0,uint8_t p1,uint8_t p2);
hdr80 csbk_bits(uint8_t opcode);                    // last block, no protect, FID 0, payload 0

void with_crc(hdr80 const *h,uint16_t mask,uint8_t info96[96]);
void header_info(hdr80 const *h,uint8_t info96[96]);   // mask 0xCCCC
void usb_info(hdr80 const *h,uint8_t info96[96]);      // mask 0x3333
void full_lc_info(uint8_t const lc[9],uint8_t mask,uint8_t info96[96]);  // RS(12,9) parity XOR mask

// ---------------- Blocks ----------------

// serial(7) CRC-9(9), then the n data octets: n + 2 octets into out
void confirmed_block(enum trate rate,unsigned serial,uint8_t const *data,size_t n,struct crc_rules const *rules,
                     uint8_t *out);
void block_coded(enum trate rate,uint8_t const *octets,uint8_t coded[196]);

// ---------------- Bursts ----------------

struct tb {                      // a burst as built, before the sink's clock is put on it
  uint8_t slot;
  uint8_t color_code;
  enum dmr_data_type type;
  enum dmr_kind kind;
  bool slot_type_valid;
  uint8_t bits[DMR_BURST_BITS];
};
struct maker { int slot; uint8_t color_code; };
extern struct maker const Slot1;  // base station, slot 1, colour code 5

void tb_coded(struct tb *t,struct maker const *mk,enum dmr_data_type type,uint8_t const coded[196]);
void tb_bptc(struct tb *t,struct maker const *mk,enum dmr_data_type type,uint8_t const info96[96]);
void tb_header(struct tb *t,struct maker const *mk,hdr80 const *h);
void tb_block(struct tb *t,struct maker const *mk,enum trate rate,uint8_t const *octets);
void tb_idle(struct tb *t,struct maker const *mk);
void tb_voice(struct tb *t,struct maker const *mk,enum dmr_kind kind);

struct tbs { int n, cap; struct tb *v; };      // in the arena
struct tbs *tbs_new(void);
void tbs_push(struct tbs *l,struct tb const *t);
void tbs_insert(struct tbs *l,int at,struct tb const *t);   // t may point into l
void tbs_resize(struct tbs *l,int n);

// The dmr_burst an ideal sink hands on: confidence 1, slot type decoded, `period` slot periods of the slot
void as_sink_burst(struct tb const *t,uint64_t period,struct dmr_burst *b);

// ---------------- Packets ----------------

struct spec {
  bool confirmed;
  enum trate rate;
  bool group, response_requested;
  uint8_t sap;                   // 4
  uint32_t destination, source;  // 0x00C0FE, 0x2F9B21
  unsigned send_seq, fragment_seq;
  bool full_message;
  oct payload;
  bool has_second;
  hdr80 second;
  unsigned first_serial;
};
struct spec *spec_new(bool confirmed,enum trate rate,uint8_t const *payload,size_t n);  // in the arena

struct built {
  enum trate rate;
  bool confirmed;
  hdr80 header;
  bool has_second;
  hdr80 second;
  int nblocks;
  size_t block_len;
  uint8_t blocks[DMR_DATA_MAX_BLOCKS][24];
  oct data;                      // user data + pad + CRC-32
  unsigned pad;
  uint8_t crc[4];
};
struct built *built_new(void);   // in the arena
void build_packet(struct built *b,struct spec const *s,struct crc_rules const *rules);  // rules NULL: default
void build_short_packet(struct built *b,struct spec const *s,struct short_fields f,bool defined,
                        struct crc_rules const *rules);
void tbs_packet(struct tbs *l,struct maker const *mk,struct built const *b);

// ---------------- The collector: the C assembler with everything it reports kept ----------------

struct got {
  struct dmr_data_packet p;
  bool has_app;
  struct dmr_data_message app;
};
struct col {
  struct dmr_data_assembler *a;
  struct dmr_msg_decoder dec;
  struct dmr_burst_messages msgs;
  uint64_t period;
  int nh, ch;
  struct dmr_data_header *h;
  int np, cp;
  struct got *p;
  int nu, cu;
  struct dmr_usbd *u;
};
struct col *col_new(struct dmr_data_config const *config);   // NULL: defaults. Freed with the arena
void col_burst(struct col *c,struct dmr_burst const *b);     // dmr_msg_decode, then the assembler
void col_feed_at(struct col *c,struct tb const *t,uint64_t period);
void col_feed(struct col *c,struct tb const *t);
void col_feed_all(struct col *c,struct tbs const *l);
void col_skip(struct col *c,uint64_t periods);
void col_flush(struct col *c);
struct dmr_data_stats const *col_stats(struct col const *c); // slot 1's

// The one packet of a run of bursts (flushed at the end); a zeroed packet if it did not make exactly one
struct dmr_data_packet *packet_of(struct tbs const *l);
struct dmr_data_packet *packet_of_built(struct built const *b);
enum { K_SOURCE = 0x2F9B21, K_DESTINATION = 0x00C0FE };
struct spec *spec_of(uint8_t sap,oct const *payload,bool confirmed,enum trate rate);
struct dmr_data_packet *packet_of_sap(uint8_t sap,oct const *payload,bool confirmed,enum trate rate);
struct dmr_data_packet *mnis_packet_of(uint8_t application_type,oct const *message);
struct dmr_data_packet *hytera_packet_of(oct const *payload,uint8_t header_sap);
// classify into a fresh message in the arena; trace may be NULL
struct dmr_data_message *classify(struct dmr_data_packet const *p,struct dmr_data_classify_trace *trace);

// ---------------- IPv4 / UDP / ICMP ----------------

uint16_t ones_checksum(uint8_t const *p,size_t n,uint32_t sum);
enum { K_SOURCE_ADDRESS = 0x0C2F9B21, K_DESTINATION_ADDRESS = 0x0D00C0FE };
void ip_datagram(oct *out,uint8_t protocol,oct const *body);
void udp_datagram(oct *out,uint16_t sport,uint16_t dport,oct const *payload,bool checksum);
void icmp_datagram(oct *out,uint8_t type,uint8_t code,oct const *rest);

// ---------------- LRRP, ARS, TMS ----------------

void lrrp(oct *out,uint8_t type,oct const *tokens);
uint32_t lrrp_latitude(double degrees);
uint32_t lrrp_longitude(double degrees);
void lrrp_request_id(oct *out,uint8_t const *id,size_t n);
void lrrp_time(oct *out,unsigned year,unsigned month,unsigned day,unsigned hour,unsigned minute,unsigned second);
void lrrp_point(oct *out,uint8_t id,double latitude,double longitude);
void length_prefixed(oct *out,oct const *rest);
void ars_registration(oct *out,bool initial,char const *device,char const *user,char const *password,uint8_t type);
void tms_text(oct *out,u16ch const *text,uint8_t sequence,bool ack_required);

// ---------------- Hytera tokens ----------------

void hytera_token(oct *out,uint16_t opcode,uint8_t const *content,size_t n);
void hytera_id(oct *out,uint16_t opcode,uint32_t id);
void hytera_sms(oct *out,uint16_t encoding,oct const *payload);   // message ID 77, kSource, kDestination
void hytera_rrs(oct *out,uint32_t destination);

// ---------------- Short data and UDT bursts ----------------

void half_rate_blocks(struct tbs *l,oct const *body);
void short_data_bursts(struct tbs *l,bool defined,unsigned format,oct const *data,size_t bits,uint8_t sap);
void udt_bursts(struct tbs *l,unsigned format,oct const *data,size_t bits,bool supplementary);

#endif
