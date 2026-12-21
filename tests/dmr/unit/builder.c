// Test-side DMR packet data builders (builder.h): the layouts the C++ cases built their inputs with,
// written again in C
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dmrfec.h"
#include "builder.h"

// ---------------- mt19937 ----------------

void mt_seed(struct mt *m,uint32_t seed){
  m->s[0] = seed;
  for(int i=1; i < 624; i++)
    m->s[i] = 1812433253u * (m->s[i-1] ^ (m->s[i-1] >> 30)) + (uint32_t)i;
  m->i = 624;
}

uint32_t mt_next(struct mt *m){
  if(m->i >= 624){
    for(int k=0; k < 624; k++){
      uint32_t const y = (m->s[k] & 0x80000000u) | (m->s[(k + 1) % 624] & 0x7fffffffu);
      m->s[k] = m->s[(k + 397) % 624] ^ (y >> 1) ^ ((y & 1u) ? 0x9908b0dfu : 0u);
    }
    m->i = 0;
  }
  uint32_t y = m->s[m->i++];
  y ^= y >> 11;
  y ^= (y << 7) & 0x9d2c5680u;
  y ^= (y << 15) & 0xefc60000u;
  y ^= y >> 18;
  return y;
}

// generate_canonical<float, 24>: one 32-bit draw over 2^32, in float
static float canonical_f(struct mt *m){
  float const sp = (float)mt_next(m);
  float const rp = (float)0xFFFFFFFFu + 1.0f;
  return sp / rp;
}
static float uniform_f(struct mt *m){
  return (1.0f - -1.0f) * canonical_f(m) + -1.0f;
}
float gaussf_next(struct gaussf *g,struct mt *m){
  float up;
  if(g->hot){
    g->hot = false;
    up = g->v;
  } else {
    float u, v, s;
    do {
      u = uniform_f(m);
      v = uniform_f(m);
      s = u * u + v * v;
    } while(s > 1 || s == 0);
    float const fp = sqrtf(-2 * logf(s) / s);
    g->v = v * fp;
    g->hot = true;
    up = u * fp;
  }
  return up * 1.0f + 0.0f;
}

// ---------------- Arena ----------------

struct arena_entry {
  void *p;
  void (*destroy)(void *);
};
static struct arena_entry *Arena;
static size_t Arena_n, Arena_cap;

static void *arena_keep(void *p,void (*destroy)(void *)){
  if(Arena_n == Arena_cap){
    Arena_cap = Arena_cap ? 2 * Arena_cap : 64;
    Arena = realloc(Arena,Arena_cap * sizeof *Arena);
    assert(Arena != NULL);
  }
  Arena[Arena_n].p = p;
  Arena[Arena_n].destroy = destroy;
  Arena_n++;
  return p;
}

void *tmalloc(size_t n){
  void *p = calloc(1,n);
  assert(p != NULL);
  return arena_keep(p,NULL);
}

size_t arena_mark(void){ return Arena_n; }

void arena_release(size_t mark){
  for(size_t i = Arena_n; i > mark; i--){
    if(Arena[i-1].destroy != NULL)
      (*Arena[i-1].destroy)(Arena[i-1].p);
    else
      free(Arena[i-1].p);
  }
  Arena_n = mark;
}

void tfree_all(void){
  arena_release(0);
}

// ---------------- Octets ----------------

oct *oct_new(void){ return tmalloc(sizeof(oct)); }
void oct_clear(oct *o){ o->n = 0; }
void oct_put(oct *o,uint8_t b){
  assert(o->n < OCT_MAX);
  o->v[o->n++] = b;
}
void oct_add(oct *o,uint8_t const *p,size_t n){
  assert(o->n + n <= OCT_MAX);
  if(n > 0)
    memmove(o->v + o->n,p,n);
  o->n += n;
}
void oct_cat(oct *o,oct const *other){ oct_add(o,other->v,other->n); }
void oct_be16(oct *o,uint32_t v){
  oct_put(o,(uint8_t)(v >> 8));
  oct_put(o,(uint8_t)v);
}
void oct_be32(oct *o,uint32_t v){
  oct_be16(o,v >> 16);
  oct_be16(o,v);
}
void oct_str(oct *o,char const *s){ oct_add(o,(uint8_t const *)s,strlen(s)); }
void oct_utf16(oct *o,u16ch const *s,bool little_endian){
  for(; *s != 0; s++){
    uint8_t const high = (uint8_t)(*s >> 8);
    uint8_t const low = (uint8_t)*s;
    oct_put(o,little_endian ? low : high);
    oct_put(o,little_endian ? high : low);
  }
}
void oct_random(oct *o,size_t n,struct mt *rng){
  oct_clear(o);
  for(size_t i=0; i < n; i++)
    oct_put(o,(uint8_t)mt_next(rng));
}
void oct_resize(oct *o,size_t n){
  assert(n <= OCT_MAX);
  if(n > o->n)
    memset(o->v + o->n,0,n - o->n);
  o->n = n;
}
bool oct_eq(oct const *o,uint8_t const *p,size_t n){
  return o->n == n && (n == 0 || memcmp(o->v,p,n) == 0);
}
void pack7(oct *o,char const *s){
  size_t const len = strlen(s);
  size_t const start = o->n;
  oct_resize(o,start + (7 * len + 7) / 8);
  for(size_t c=0; c < len; c++){
    for(size_t b=0; b < 7; b++){
      if(((unsigned)(uint8_t)s[c] >> (6 - b)) & 1u)
        o->v[start + (7 * c + b) / 8] |= (uint8_t)(0x80u >> ((7 * c + b) % 8));
    }
  }
}

// ---------------- Bits ----------------

void put_bits(uint8_t *dst,uint64_t value,int n){
  for(int i=0; i < n; i++)
    dst[i] = (uint8_t)((value >> (n - 1 - i)) & 1u);
}
uint64_t get_bits(uint8_t const *src,int n){
  uint64_t v = 0;
  for(int i=0; i < n; i++)
    v = (v << 1) | (src[i] & 1u);
  return v;
}
void octets_to_bits(uint8_t const *octets,size_t n,uint8_t *bits){
  for(size_t i=0; i < n; i++)
    put_bits(bits + 8 * i,octets[i],8);
}

// ---------------- CRCs ----------------

size_t t_block_octets(enum trate r){ return r == T_HALF ? 12 : r == T_34 ? 18 : 24; }
enum dmr_data_type t_block_type(enum trate r){
  return r == T_HALF ? DMR_DT_RATE12_DATA : r == T_34 ? DMR_DT_RATE34_DATA : DMR_DT_RATE1_DATA;
}
char const *t_rate_name(enum trate r){ return r == T_HALF ? "1/2" : r == T_34 ? "3/4" : "1"; }

void rules_default(struct crc_rules *r){
  r->crc9_serial_first = false;
  r->crc9_invert = true;
  r->crc9_mask_half = 0x0F0;
  r->crc9_mask_34 = 0x1FF;
  r->crc9_mask_full = 0x10F;
  r->crc32_swap = true;
  r->crc32_invert = false;
  r->crc32_lsb_first = true;
}

struct crc_rules other_crc_rules(void){
  struct crc_rules r;
  rules_default(&r);
  r.crc32_invert = !r.crc32_invert;
  return r;
}

static struct crc_rules const *rules_or_default(struct crc_rules const *r,struct crc_rules *storage){
  if(r != NULL)
    return r;
  rules_default(storage);
  return storage;
}

// Schoolbook division of M(x) x^width by the generator (its x^width term included)
uint64_t poly_remainder(uint8_t const *bits,size_t n,uint64_t generator,int width){
  uint8_t *b = calloc(n + (size_t)width,1);
  assert(b != NULL);
  memcpy(b,bits,n);
  for(size_t i=0; i < n; i++){
    if(b[i] == 0)
      continue;
    for(int j=0; j <= width; j++)
      b[i + (size_t)j] ^= (uint8_t)((generator >> (width - j)) & 1u);
  }
  uint64_t r = 0;
  for(size_t i = n; i < n + (size_t)width; i++)
    r = (r << 1) | b[i];
  free(b);
  return r;
}

unsigned t_crc9(uint8_t const *data,size_t n,unsigned serial,enum trate rate,struct crc_rules const *rules){
  struct crc_rules storage;
  rules = rules_or_default(rules,&storage);
  size_t const nbits = 8 * n + 7;
  uint8_t *m = calloc(nbits,1);
  assert(m != NULL);
  uint8_t serial_bits[7];
  put_bits(serial_bits,serial & 0x7Fu,7);
  if(rules->crc9_serial_first){
    memcpy(m,serial_bits,7);
    octets_to_bits(data,n,m + 7);
  } else {
    octets_to_bits(data,n,m);
    memcpy(m + 8 * n,serial_bits,7);
  }
  unsigned crc = (unsigned)poly_remainder(m,nbits,0x259,9);
  free(m);
  if(rules->crc9_invert)
    crc ^= 0x1FFu;
  unsigned const mask = rate == T_HALF ? rules->crc9_mask_half : rate == T_34 ? rules->crc9_mask_34 : rules->crc9_mask_full;
  return (crc ^ mask) & 0x1FFu;
}

void t_crc32(uint8_t const *octets,size_t n,struct crc_rules const *rules,uint8_t out[4]){
  struct crc_rules storage;
  rules = rules_or_default(rules,&storage);
  uint8_t *ordered = malloc(n + 1);
  uint8_t *bits = malloc(8 * n + 1);
  assert(ordered != NULL && bits != NULL);
  memcpy(ordered,octets,n);
  if(rules->crc32_swap){
    for(size_t i=0; i + 1 < n; i += 2){
      uint8_t const t = ordered[i];
      ordered[i] = ordered[i+1];
      ordered[i+1] = t;
    }
  }
  octets_to_bits(ordered,n,bits);
  uint32_t crc = (uint32_t)poly_remainder(bits,8 * n,0x104C11DB7ull,32);
  free(ordered);
  free(bits);
  if(rules->crc32_invert)
    crc = ~crc;
  for(unsigned i=0; i < 4; i++){
    unsigned const shift = rules->crc32_lsb_first ? 8u * i : 24u - 8u * i;
    out[i] = (uint8_t)(crc >> shift);
  }
}

uint16_t t_crc_ccitt(uint8_t const *bits,int n){
  uint32_t reg = 0;
  for(int i=0; i < n; i++){
    uint32_t const top = ((reg >> 15) & 1u) ^ (bits[i] & 1u);
    reg = (reg << 1) & 0xFFFFu;
    if(top)
      reg ^= 0x1021u;
  }
  return (uint16_t)(reg ^ 0xFFFFu);
}

// ---------------- Headers ----------------

static void put_ids(hdr80 *h,uint32_t destination,uint32_t source){
  h->o[2] = (uint8_t)(destination >> 16);
  h->o[3] = (uint8_t)(destination >> 8);
  h->o[4] = (uint8_t)destination;
  h->o[5] = (uint8_t)(source >> 16);
  h->o[6] = (uint8_t)(source >> 8);
  h->o[7] = (uint8_t)source;
}

void pkt_fields_init(struct pkt_fields *f){
  memset(f,0,sizeof *f);
  f->sap = 4;
  f->full_message = true;
}

hdr80 unconfirmed_header(struct pkt_fields const *f){
  hdr80 h = {{0}};
  h.o[0] = (uint8_t)((f->group ? 0x80u : 0u) | (f->response_requested ? 0x40u : 0u) | (((f->pad_octets >> 4) & 1u) << 4) | 0x2u);
  h.o[1] = (uint8_t)((f->sap & 0xFu) << 4 | (f->pad_octets & 0xFu));
  put_ids(&h,f->destination,f->source);
  h.o[8] = (uint8_t)((f->full_message ? 0x80u : 0u) | (f->blocks_to_follow & 0x7Fu));
  h.o[9] = (uint8_t)(f->fragment_seq & 0xFu);
  return h;
}

hdr80 confirmed_header(struct pkt_fields const *f){
  hdr80 h = {{0}};
  h.o[0] = (uint8_t)((f->group ? 0x80u : 0u) | (f->response_requested ? 0x40u : 0u) | (((f->pad_octets >> 4) & 1u) << 4) | 0x3u);
  h.o[1] = (uint8_t)((f->sap & 0xFu) << 4 | (f->pad_octets & 0xFu));
  put_ids(&h,f->destination,f->source);
  h.o[8] = (uint8_t)((f->full_message ? 0x80u : 0u) | (f->blocks_to_follow & 0x7Fu));
  h.o[9] = (uint8_t)((f->resync ? 0x80u : 0u) | (f->send_seq & 7u) << 4 | (f->fragment_seq & 0xFu));
  return h;
}

hdr80 response_header(uint8_t sap,uint32_t destination,uint32_t source,unsigned blocks_to_follow,
                      unsigned response_class,unsigned type,unsigned status){
  hdr80 h = {{0}};
  h.o[0] = 0x01;
  h.o[1] = (uint8_t)((sap & 0xFu) << 4);
  put_ids(&h,destination,source);
  h.o[8] = (uint8_t)(blocks_to_follow & 0x7Fu);
  h.o[9] = (uint8_t)((response_class & 3u) << 6 | (type & 7u) << 3 | (status & 7u));
  return h;
}

void short_fields_init(struct short_fields *f){
  memset(f,0,sizeof *f);
  f->sap = 10;
  f->full_message = true;
}

static void put_short_common(hdr80 *h,struct short_fields const *f,unsigned dpf){
  h->o[0] = (uint8_t)((f->group ? 0x80u : 0u) | (f->response_requested ? 0x40u : 0u) | ((f->appended_blocks >> 4) & 3u) << 4 | dpf);
  h->o[1] = (uint8_t)((f->sap & 0xFu) << 4 | (f->appended_blocks & 0xFu));
  put_ids(h,f->destination,f->source);
}

hdr80 defined_short_header(struct short_fields const *f){
  hdr80 h = {{0}};
  put_short_common(&h,f,0xD);
  h.o[8] = (uint8_t)((f->defined_format & 0x3Fu) << 2 | (f->sarq ? 2u : 0u) | (f->full_message ? 1u : 0u));
  h.o[9] = (uint8_t)f->bit_padding;
  return h;
}

hdr80 raw_short_header(struct short_fields const *f){
  hdr80 h = {{0}};
  put_short_common(&h,f,0xE);
  h.o[8] = (uint8_t)((f->source_port & 7u) << 5 | (f->destination_port & 7u) << 2 | (f->sarq ? 2u : 0u) | (f->full_message ? 1u : 0u));
  h.o[9] = (uint8_t)f->bit_padding;
  return h;
}

hdr80 status_precoded_header(struct short_fields f){
  f.appended_blocks = 0;
  hdr80 h = {{0}};
  put_short_common(&h,&f,0xE);
  h.o[8] = (uint8_t)((f.source_port & 7u) << 5 | (f.destination_port & 7u) << 2 | ((f.status >> 8) & 3u));
  h.o[9] = (uint8_t)f.status;
  return h;
}

void udt_fields_init(struct udt_fields *f){
  memset(f,0,sizeof *f);
  f->appended_blocks = 1;
}

hdr80 udt_header(struct udt_fields const *f){
  hdr80 h = {{0}};
  h.o[0] = (uint8_t)((f->group ? 0x80u : 0u) | (f->response_requested ? 0x40u : 0u));
  h.o[1] = (uint8_t)((f->sap & 0xFu) << 4 | (f->format & 0xFu));
  put_ids(&h,f->destination,f->source);
  h.o[8] = (uint8_t)((f->pad_nibbles & 0x1Fu) << 3 | ((f->appended_blocks - 1u) & 3u));
  h.o[9] = (uint8_t)((f->supplementary ? 0x80u : 0u) | (f->protect ? 0x40u : 0u) | (f->opcode & 0x3Fu));
  return h;
}

hdr80 proprietary_header(uint8_t sap,uint8_t mfid,uint8_t const vendor[8]){
  hdr80 h = {{0}};
  h.o[0] = (uint8_t)((sap & 0xFu) << 4 | 0xFu);
  h.o[1] = mfid;
  memcpy(h.o + 2,vendor,8);
  return h;
}

hdr80 motorola_encryption_header(uint8_t sap,uint8_t algorithm,uint8_t key_id,uint32_t iv,uint8_t mfid){
  uint8_t const v[8] = {algorithm, key_id, 0x5A, 0xC3, (uint8_t)(iv >> 24), (uint8_t)(iv >> 16), (uint8_t)(iv >> 8), (uint8_t)iv};
  return proprietary_header(sap,mfid,v);
}

hdr80 hytera_encryption_header(uint8_t sap,uint8_t algorithm,uint8_t key_id,uint32_t iv){
  uint8_t const v[8] = {algorithm, key_id, (uint8_t)(iv >> 24), (uint8_t)(iv >> 16), (uint8_t)(iv >> 8), (uint8_t)iv, 0x3C, 0xA5};
  return proprietary_header(sap,0x68,v);
}

hdr80 mnis_header(uint8_t message_type,uint8_t application_type,uint16_t packet_number,uint8_t p0,uint8_t p1,uint8_t p2){
  uint8_t const v[8] = {0x00, message_type, application_type, (uint8_t)(packet_number >> 8), (uint8_t)packet_number, p0, p1, p2};
  return proprietary_header(1,0x10,v);
}

hdr80 csbk_bits(uint8_t opcode){
  hdr80 h = {{0}};
  h.o[0] = (uint8_t)(0x80u | (opcode & 0x3Fu));
  return h;
}

void with_crc(hdr80 const *h,uint16_t mask,uint8_t info96[96]){
  octets_to_bits(h->o,10,info96);
  put_bits(info96 + 80,(uint16_t)(t_crc_ccitt(info96,80) ^ mask),16);
}
void header_info(hdr80 const *h,uint8_t info96[96]){ with_crc(h,0xCCCC,info96); }
void usb_info(hdr80 const *h,uint8_t info96[96]){ with_crc(h,0x3333,info96); }

void full_lc_info(uint8_t const lc[9],uint8_t mask,uint8_t info96[96]){
  uint8_t full[12];
  memcpy(full,lc,9);
  dmr_rs129_encode(full,mask);
  octets_to_bits(full,12,info96);
}

// ---------------- Blocks ----------------

void confirmed_block(enum trate rate,unsigned serial,uint8_t const *data,size_t n,struct crc_rules const *rules,
                     uint8_t *out){
  unsigned const crc = t_crc9(data,n,serial & 0x7Fu,rate,rules);
  memmove(out + 2,data,n);
  out[0] = (uint8_t)((serial & 0x7Fu) << 1 | (crc >> 8));
  out[1] = (uint8_t)crc;
}

void block_coded(enum trate rate,uint8_t const *octets,uint8_t coded[196]){
  uint8_t bits[192];
  octets_to_bits(octets,t_block_octets(rate),bits);
  memset(coded,0,196);
  if(rate == T_HALF){
    dmr_bptc196_encode(bits,coded,NULL);
  } else if(rate == T_34){
    dmr_trellis34_encode(bits,coded);
  } else {
    // Rate 1: 96 bits in each half of the information field; bits 96-99 are not data
    for(int i=0; i < 96; i++){
      coded[i] = bits[i];
      coded[100 + i] = bits[96 + i];
    }
  }
}

// ---------------- Bursts ----------------

struct maker const Slot1 = {1, 5};

void tb_coded(struct tb *t,struct maker const *mk,enum dmr_data_type type,uint8_t const coded[196]){
  memset(t,0,sizeof *t);
  t->slot = (uint8_t)mk->slot;
  t->color_code = mk->color_code;
  t->type = type;
  t->kind = DMR_KIND_DATA;
  t->slot_type_valid = true;
  dmr_bptc196_to_burst(coded,t->bits);
  uint8_t st[20];
  dmr_golay20_encode_bits((uint32_t)((mk->color_code & 0xFu) << 4 | ((unsigned)type & 0xFu)),st);
  memcpy(t->bits + 98,st,10);
  memcpy(t->bits + 156,st + 10,10);
  for(int i=0; i < DMR_SYNC_DIBITS; i++){
    int const d = dmr_sync_dibit(DMR_SYNC_BS_DATA,i);
    t->bits[DMR_SYNC_OFFSET_BITS + 2 * i] = (uint8_t)(d >> 1);
    t->bits[DMR_SYNC_OFFSET_BITS + 2 * i + 1] = (uint8_t)(d & 1);
  }
}

void tb_bptc(struct tb *t,struct maker const *mk,enum dmr_data_type type,uint8_t const info96[96]){
  uint8_t coded[196];
  dmr_bptc196_encode(info96,coded,NULL);
  tb_coded(t,mk,type,coded);
}

void tb_header(struct tb *t,struct maker const *mk,hdr80 const *h){
  uint8_t info[96];
  header_info(h,info);
  tb_bptc(t,mk,DMR_DT_DATA_HEADER,info);
}

void tb_block(struct tb *t,struct maker const *mk,enum trate rate,uint8_t const *octets){
  uint8_t coded[196];
  block_coded(rate,octets,coded);
  tb_coded(t,mk,t_block_type(rate),coded);
}

// The idle message (TS 102 361-1 annex D), as the C++ cases' idleInfo()
void tb_idle(struct tb *t,struct maker const *mk){
  static uint8_t const idle[12] = {0xFF, 0x83, 0xDF, 0x17, 0x32, 0x09, 0x4E, 0xD1, 0xE7, 0xCD, 0x8A, 0x91};
  uint8_t info[96];
  octets_to_bits(idle,12,info);
  tb_bptc(t,mk,DMR_DT_IDLE,info);
}

// A voice burst: only its kind matters to the data assembler
void tb_voice(struct tb *t,struct maker const *mk,enum dmr_kind kind){
  memset(t,0,sizeof *t);
  t->slot = (uint8_t)mk->slot;
  t->color_code = mk->color_code;
  t->type = DMR_DT_RESERVED15;
  t->kind = kind;
  t->slot_type_valid = false;
}

static void tbs_free(void *p){
  struct tbs *l = p;
  free(l->v);
  free(l);
}
struct tbs *tbs_new(void){
  struct tbs *l = calloc(1,sizeof *l);
  assert(l != NULL);
  return arena_keep(l,tbs_free);
}
static void tbs_reserve(struct tbs *l,int n){
  if(n <= l->cap)
    return;
  int cap = l->cap ? l->cap : 8;
  while(cap < n)
    cap *= 2;
  l->v = realloc(l->v,(size_t)cap * sizeof *l->v);
  assert(l->v != NULL);
  l->cap = cap;
}
void tbs_push(struct tbs *l,struct tb const *t){ tbs_insert(l,l->n,t); }
void tbs_insert(struct tbs *l,int at,struct tb const *t){
  struct tb copy = *t;
  tbs_reserve(l,l->n + 1);
  memmove(l->v + at + 1,l->v + at,(size_t)(l->n - at) * sizeof *l->v);
  l->v[at] = copy;
  l->n++;
}
void tbs_resize(struct tbs *l,int n){
  assert(n <= l->n);
  l->n = n;
}

void as_sink_burst(struct tb const *t,uint64_t period,struct dmr_burst *b){
  dmr_burst_init(b);
  b->dibit_clock = 1000 + period * 288u + (t->slot == 2 ? 144u : 0u);
  b->timestamp_us = b->dibit_clock * 1000000ull / 4800u;
  b->slot = t->slot;
  b->mode = DMR_STATION_BS;
  b->sync = t->kind == DMR_KIND_DATA ? DMR_SYNC_BS_DATA : t->kind == DMR_KIND_VOICE_A ? DMR_SYNC_BS_VOICE : DMR_SYNC_NONE;
  b->kind = t->kind;
  b->sync_correlation = 24.0f;
  b->confirmed = true;
  b->color_code = t->color_code;
  b->slot_type_valid = t->slot_type_valid;
  b->data_type = t->type;
  memcpy(b->bits,t->bits,sizeof b->bits);
  for(int i=0; i < DMR_BURST_BITS; i++)
    b->confidence[i] = 1.0f;
}

// ---------------- Packets ----------------

struct spec *spec_new(bool confirmed,enum trate rate,uint8_t const *payload,size_t n){
  struct spec *s = tmalloc(sizeof *s);
  s->confirmed = confirmed;
  s->rate = rate;
  s->sap = 4;
  s->destination = 0x00C0FE;
  s->source = 0x2F9B21;
  s->full_message = true;
  oct_add(&s->payload,payload,n);
  return s;
}

struct built *built_new(void){ return tmalloc(sizeof(struct built)); }

void build_packet(struct built *b,struct spec const *s,struct crc_rules const *rules){
  memset(b,0,sizeof *b);
  b->rate = s->rate;
  b->confirmed = s->confirmed;
  size_t const per_block = t_block_octets(s->rate) - (s->confirmed ? 2u : 0u);
  size_t const count = (s->payload.n + 4 + per_block - 1) / per_block;
  assert(count <= DMR_DATA_MAX_BLOCKS);
  b->pad = (unsigned)(count * per_block - 4 - s->payload.n);

  oct_cat(&b->data,&s->payload);
  oct_resize(&b->data,s->payload.n + b->pad);
  t_crc32(b->data.v,b->data.n,rules,b->crc);
  oct_add(&b->data,b->crc,4);

  b->nblocks = (int)count;
  b->block_len = t_block_octets(s->rate);
  for(size_t i=0; i < count; i++){
    uint8_t const *part = b->data.v + i * per_block;
    if(s->confirmed)
      confirmed_block(s->rate,s->first_serial + (unsigned)i,part,per_block,rules,b->blocks[i]);
    else
      memcpy(b->blocks[i],part,per_block);
  }

  struct pkt_fields f;
  pkt_fields_init(&f);
  f.group = s->group;
  f.response_requested = s->response_requested;
  f.sap = s->sap;
  f.destination = s->destination;
  f.source = s->source;
  f.blocks_to_follow = (unsigned)count + (s->has_second ? 1u : 0u);
  f.pad_octets = b->pad;
  f.full_message = s->full_message;
  f.fragment_seq = s->fragment_seq;
  f.send_seq = s->send_seq;
  b->header = s->confirmed ? confirmed_header(&f) : unconfirmed_header(&f);
  b->has_second = s->has_second;
  b->second = s->second;
}

void build_short_packet(struct built *b,struct spec const *s,struct short_fields f,bool defined,
                        struct crc_rules const *rules){
  build_packet(b,s,rules);
  f.group = s->group;
  f.response_requested = s->confirmed;
  f.destination = s->destination;
  f.source = s->source;
  f.appended_blocks = (unsigned)b->nblocks;
  f.bit_padding = 8u * b->pad;
  b->header = defined ? defined_short_header(&f) : raw_short_header(&f);
}

void tbs_packet(struct tbs *l,struct maker const *mk,struct built const *b){
  struct tb t;
  tb_header(&t,mk,&b->header);
  tbs_push(l,&t);
  if(b->has_second){
    tb_header(&t,mk,&b->second);
    tbs_push(l,&t);
  }
  for(int i=0; i < b->nblocks; i++){
    tb_block(&t,mk,b->rate,b->blocks[i]);
    tbs_push(l,&t);
  }
}

// ---------------- Collector ----------------

#define GROW(arr,n,cap) do { if((n) == (cap)){ (cap) = (cap) ? 2 * (cap) : 4; \
      (arr) = realloc((arr),(size_t)(cap) * sizeof *(arr)); assert((arr) != NULL); } } while(0)

static void on_header(void *arg,struct dmr_data_header const *h){
  struct col *c = arg;
  GROW(c->h,c->nh,c->ch);
  c->h[c->nh++] = *h;
}
static void on_packet(void *arg,struct dmr_data_packet const *p){
  struct col *c = arg;
  GROW(c->p,c->np,c->cp);
  struct got *g = &c->p[c->np++];
  g->p = *p;
  g->has_app = p->app != NULL;
  if(p->app != NULL)
    g->app = *p->app;
  g->p.app = NULL;  // it pointed into the assembler
}
static void on_usbd(void *arg,struct dmr_usbd const *u){
  struct col *c = arg;
  GROW(c->u,c->nu,c->cu);
  c->u[c->nu++] = *u;
}

static void col_free(void *p){
  struct col *c = p;
  dmr_data_destroy(c->a);
  free(c->h);
  free(c->p);
  free(c->u);
  free(c);
}

struct col *col_new(struct dmr_data_config const *config){
  struct col *c = calloc(1,sizeof *c);
  assert(c != NULL);
  struct dmr_data_handlers h = {.arg = c, .on_header = on_header, .on_packet = on_packet, .on_usbd = on_usbd};
  c->a = dmr_data_create(&h,config);
  assert(c->a != NULL);
  dmr_msg_init(&c->dec,NULL);
  arena_keep(c,col_free);
  return c;
}

void col_burst(struct col *c,struct dmr_burst const *b){
  dmr_msg_decode(&c->dec,&c->msgs,b);
  dmr_data_on_burst(c->a,b,&c->msgs);
}
void col_feed_at(struct col *c,struct tb const *t,uint64_t period){
  struct dmr_burst b;
  as_sink_burst(t,period,&b);
  col_burst(c,&b);
}
void col_feed(struct col *c,struct tb const *t){ col_feed_at(c,t,c->period++); }
void col_feed_all(struct col *c,struct tbs const *l){
  for(int i=0; i < l->n; i++)
    col_feed(c,&l->v[i]);
}
void col_skip(struct col *c,uint64_t periods){ c->period += periods; }
void col_flush(struct col *c){ dmr_data_flush(c->a); }
struct dmr_data_stats const *col_stats(struct col const *c){ return dmr_data_get_stats(c->a,1); }

struct dmr_data_packet *packet_of(struct tbs const *l){
  struct col *c = col_new(NULL);
  col_feed_all(c,l);
  col_flush(c);
  struct dmr_data_packet *p = tmalloc(sizeof *p);
  if(c->np == 1)
    *p = c->p[0].p;
  return p;
}

struct dmr_data_packet *packet_of_built(struct built const *b){
  struct tbs *l = tbs_new();
  tbs_packet(l,&Slot1,b);
  return packet_of(l);
}

struct spec *spec_of(uint8_t sap,oct const *payload,bool confirmed,enum trate rate){
  struct spec *s = spec_new(confirmed,rate,payload->v,payload->n);
  s->sap = sap;
  s->destination = K_DESTINATION;
  s->source = K_SOURCE;
  return s;
}

struct dmr_data_packet *packet_of_sap(uint8_t sap,oct const *payload,bool confirmed,enum trate rate){
  struct built *b = built_new();
  build_packet(b,spec_of(sap,payload,confirmed,rate),NULL);
  return packet_of_built(b);
}

struct dmr_data_packet *mnis_packet_of(uint8_t application_type,oct const *message){
  oct *rest = oct_new();
  oct_add(rest,message->v + 3,message->n - 3);
  struct spec *s = spec_of(9,rest,true,T_34);
  s->has_second = true;
  s->second = mnis_header(0x01,application_type,0x0102,message->v[0],message->v[1],message->v[2]);
  struct built *b = built_new();
  build_packet(b,s,NULL);
  return packet_of_built(b);
}

struct dmr_data_packet *hytera_packet_of(oct const *payload,uint8_t header_sap){
  struct spec *s = spec_of(9,payload,true,T_34);
  s->has_second = true;
  s->second = hytera_encryption_header(header_sap,0x00,0,0);
  struct built *b = built_new();
  build_packet(b,s,NULL);
  return packet_of_built(b);
}

struct dmr_data_message *classify(struct dmr_data_packet const *p,struct dmr_data_classify_trace *trace){
  struct dmr_data_message *m = tmalloc(sizeof *m);
  if(trace != NULL)
    memset(trace,0,sizeof *trace);
  dmr_data_classify(m,p,trace);
  return m;
}

// ---------------- IPv4 / UDP / ICMP ----------------

uint16_t ones_checksum(uint8_t const *p,size_t n,uint32_t sum){
  for(size_t i=0; i + 1 < n; i += 2)
    sum += (uint32_t)(p[i] << 8 | p[i+1]);
  if(n % 2 != 0)
    sum += (uint32_t)(p[n-1] << 8);
  while(sum >> 16)
    sum = (sum & 0xFFFFu) + (sum >> 16);
  return (uint16_t)~sum;
}

void ip_datagram(oct *out,uint8_t protocol,oct const *body){
  size_t const start = out->n;
  OCT_ADD(out,0x45,0x00);
  oct_be16(out,(uint32_t)(20 + body->n));
  OCT_ADD(out,0x00,0x07,0x00,0x00,0x40,protocol,0x00,0x00);
  oct_be32(out,K_SOURCE_ADDRESS);
  oct_be32(out,K_DESTINATION_ADDRESS);
  uint16_t const sum = ones_checksum(out->v + start,20,0);
  out->v[start + 10] = (uint8_t)(sum >> 8);
  out->v[start + 11] = (uint8_t)sum;
  oct_cat(out,body);
}

void udp_datagram(oct *out,uint16_t sport,uint16_t dport,oct const *payload,bool checksum){
  oct *udp = oct_new();
  oct_be16(udp,sport);
  oct_be16(udp,dport);
  oct_be16(udp,(uint32_t)(8 + payload->n));
  oct_be16(udp,0);
  oct_cat(udp,payload);
  if(checksum){
    oct *pseudo = oct_new();
    oct_be32(pseudo,K_SOURCE_ADDRESS);
    oct_be32(pseudo,K_DESTINATION_ADDRESS);
    oct_be16(pseudo,17);
    oct_be16(pseudo,(uint32_t)udp->n);
    oct_cat(pseudo,udp);
    uint16_t sum = ones_checksum(pseudo->v,pseudo->n,0);
    if(sum == 0)
      sum = 0xFFFF;
    udp->v[6] = (uint8_t)(sum >> 8);
    udp->v[7] = (uint8_t)sum;
  }
  ip_datagram(out,17,udp);
}

void icmp_datagram(oct *out,uint8_t type,uint8_t code,oct const *rest){
  oct *icmp = oct_new();
  OCT_ADD(icmp,type,code,0x00,0x00);
  oct_cat(icmp,rest);
  uint16_t const sum = ones_checksum(icmp->v,icmp->n,0);
  icmp->v[2] = (uint8_t)(sum >> 8);
  icmp->v[3] = (uint8_t)sum;
  ip_datagram(out,1,icmp);
}

// ---------------- LRRP, ARS, TMS ----------------

void lrrp(oct *out,uint8_t type,oct const *tokens){
  oct_put(out,type);
  oct_put(out,(uint8_t)tokens->n);
  oct_cat(out,tokens);
}

uint32_t lrrp_latitude(double degrees){
  uint32_t const magnitude = (uint32_t)llround(fabs(degrees) / 180.0 * 4294967295.0);
  return (degrees < 0 ? 0x80000000u : 0u) | (magnitude & 0x7FFFFFFFu);
}

uint32_t lrrp_longitude(double degrees){
  return (uint32_t)(int32_t)llround(degrees / 360.0 * 4294967295.0);
}

void lrrp_request_id(oct *out,uint8_t const *id,size_t n){
  oct_put(out,0x22);
  oct_put(out,(uint8_t)n);
  oct_add(out,id,n);
}

void lrrp_time(oct *out,unsigned year,unsigned month,unsigned day,unsigned hour,unsigned minute,unsigned second){
  uint64_t const v = ((uint64_t)year << 26) | ((uint64_t)month << 22) | ((uint64_t)day << 17) | ((uint64_t)hour << 12)
    | ((uint64_t)minute << 6) | second;
  OCT_ADD(out,0x34,(uint8_t)(v >> 32),(uint8_t)(v >> 24),(uint8_t)(v >> 16),(uint8_t)(v >> 8),(uint8_t)v);
}

void lrrp_point(oct *out,uint8_t id,double latitude,double longitude){
  oct_put(out,id);
  oct_be32(out,lrrp_latitude(latitude));
  oct_be32(out,lrrp_longitude(longitude));
}

void length_prefixed(oct *out,oct const *rest){
  oct_be16(out,(uint32_t)rest->n);
  oct_cat(out,rest);
}

static void sized(oct *out,char const *text){
  oct_put(out,(uint8_t)strlen(text));
  oct_str(out,text);
}

void ars_registration(oct *out,bool initial,char const *device,char const *user,char const *password,uint8_t type){
  oct *rest = oct_new();
  OCT_ADD(rest,(uint8_t)(0xF0 | type),(uint8_t)(initial ? 0x20 : 0x00));
  sized(rest,device);
  sized(rest,user);
  sized(rest,password);
  length_prefixed(out,rest);
}

void tms_text(oct *out,u16ch const *text,uint8_t sequence,bool ack_required){
  oct *rest = oct_new();
  OCT_ADD(rest,(uint8_t)(ack_required ? 0xE0 : 0xA0),0x00,(uint8_t)(0x80 | (sequence & 0x1F)),0x04,0x0D,0x00,0x0A,0x00);
  oct_utf16(rest,text,true);
  length_prefixed(out,rest);
}

// ---------------- Hytera ----------------

void hytera_token(oct *out,uint16_t opcode,uint8_t const *content,size_t n){
  oct_be16(out,opcode);
  oct_be16(out,(uint32_t)n);
  oct_add(out,content,n);
}

void hytera_id(oct *out,uint16_t opcode,uint32_t id){
  uint8_t const c[4] = {(uint8_t)(id >> 24), (uint8_t)(id >> 16), (uint8_t)(id >> 8), (uint8_t)id};
  hytera_token(out,opcode,c,4);
}

void hytera_sms(oct *out,uint16_t encoding,oct const *payload){
  OCT_ADD(out,0x02,0x01,0x00,0x48,0x12,0x34);
  hytera_id(out,0x0001,77);
  hytera_id(out,0x0002,K_SOURCE);
  hytera_id(out,0x0003,K_DESTINATION);
  uint8_t const e[2] = {(uint8_t)(encoding >> 8), (uint8_t)encoding};
  hytera_token(out,0x0101,e,2);
  hytera_token(out,0x0102,payload->v,payload->n);
}

void hytera_rrs(oct *out,uint32_t destination){
  OCT_ADD(out,0x02,0x00,0x11);
  hytera_id(out,0x0003,destination);
  OCT_ADD(out,0x07,0x03);
}

// ---------------- Short data and UDT ----------------

void half_rate_blocks(struct tbs *l,oct const *body){
  struct tb t;
  for(size_t at = 0; at + 12 <= body->n; at += 12){
    tb_block(&t,&Slot1,T_HALF,body->v + at);
    tbs_push(l,&t);
  }
}

void short_data_bursts(struct tbs *l,bool defined,unsigned format,oct const *data,size_t bits,uint8_t sap){
  size_t const blocks = (data->n + 4 + 11) / 12;
  oct *body = oct_new();
  oct_cat(body,data);
  oct_resize(body,blocks * 12 - 4);
  uint8_t crc[4];
  t_crc32(body->v,body->n,NULL,crc);
  oct *all = oct_new();
  oct_cat(all,body);
  oct_add(all,crc,4);

  struct short_fields f;
  short_fields_init(&f);
  f.appended_blocks = (unsigned)blocks;
  f.sap = sap;
  f.source = K_SOURCE;
  f.destination = K_DESTINATION;
  f.bit_padding = (unsigned)(8 * body->n - bits);
  f.defined_format = format;
  hdr80 const h = defined ? defined_short_header(&f) : raw_short_header(&f);
  struct tb t;
  tb_header(&t,&Slot1,&h);
  tbs_push(l,&t);
  half_rate_blocks(l,all);
}

void udt_bursts(struct tbs *l,unsigned format,oct const *data,size_t bits,bool supplementary){
  size_t const blocks = (data->n + 2 + 11) / 12;
  oct *body = oct_new();
  oct_cat(body,data);
  oct_resize(body,blocks * 12 - 2);
  uint8_t *body_bits = tmalloc(8 * body->n);
  octets_to_bits(body->v,body->n,body_bits);
  uint16_t const crc = t_crc_ccitt(body_bits,(int)(8 * body->n));
  oct *all = oct_new();
  oct_cat(all,body);
  oct_put(all,(uint8_t)(crc >> 8));
  oct_put(all,(uint8_t)crc);

  struct udt_fields f;
  udt_fields_init(&f);
  f.source = K_SOURCE;
  f.destination = K_DESTINATION;
  f.format = format;
  f.appended_blocks = (unsigned)blocks;
  f.pad_nibbles = (unsigned)((8 * body->n - bits) / 4);
  f.supplementary = supplementary;
  f.opcode = 0x0A;
  hdr80 const h = udt_header(&f);
  struct tb t;
  tb_header(&t,&Slot1,&h);
  tbs_push(l,&t);
  half_rate_blocks(l,all);
}
