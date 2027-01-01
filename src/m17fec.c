// M17 channel coding and link setup data (see m17fec.h)
// Copyright 2026, Chris Hanson
#include <assert.h>
#include <math.h>
#include <string.h>

#include "dfec.h"
#include "m17fec.h"

// Theory of operation
//
// Written from the M17 specification, version 2.2.0 (M17 Project, 2026; GNU FDL), sections 2 to 4 and
// its appendices. A frame is a sync burst of 8 symbols and a payload of 184; the dibit of a symbol
// is 01 for +3, 00 for +1, 10 for -1 and 11 for -3, so its first bit is its sign and its second says
// whether it is an outer symbol. The soft value of the first is the level itself, of the second
// 2 - |level|, clamped as nxdnframe.c clamps them so that one wild symbol cannot outweigh a path.
//   The payload's 368 bits are randomized on the air (each XORed with a fixed 368-bit sequence, msb
// of its first byte first) and interleaved: type 3 bit i is sent as type 4 bit (45 i + 92 i^2) mod 368.
// m17_payload_soft() undoes both.
//   The link setup frame (240 bits), a stream frame's frame number and payload (144), and a packet
// frame's 206 bits are each coded with the rate 1/2 convolutional code of constraint length 5,
// G1 = 1 + D^3 + D^4 and G2 = 1 + D + D^2 + D^4, G1's bit first, from the all-zero state with 4 zero
// flush bits, then punctured: P1 (61 entries, 46 kept) for the link setup frame, P2 (11 of 12) for
// stream frames, P3 (7 of 8) for packet frames. The decoder is a soft Viterbi over the 16 states, a
// punctured bit taken as 0 (no information), its traceback from state 0 where the flush bits leave
// the encoder. The decoded bits are encoded again to count the bits the channel changed, the only
// measure of a stream frame's damage: its payload has no CRC.
//   A stream frame's first 96 bits are its link information channel: 48 bits (40 of the link setup
// frame, a 3-bit counter saying which 40, 5 reserved) in four Golay(24,12) words, 12 data bits, 11
// check bits and an even parity bit, generator 0xC75: the code golay24_decode() decodes (dfec.c),
// whose word layout is the same.
//
// The link setup data (section 4.1): DST and SRC addresses (base 40, the first character least
// significant), TYPE, 14 bytes of META, and the CRC over the 28 bytes before it. The META field is
// text, a GNSS position or extended callsigns, as TYPE's encryption subtype says when there is no
// encryption.

int8_t const M17_sync[M17_KINDS][M17_SYNC_SYMBOLS] = {
  [M17_KIND_LSF]    = { +3, +3, +3, +3, -3, -3, +3, -3 }, // 0x55F7
  [M17_KIND_STREAM] = { -3, -3, -3, -3, +3, +3, -3, +3 }, // 0xFF5D
  [M17_KIND_PACKET] = { +3, -3, +3, +3, -3, -3, -3, -3 }, // 0x75FF
  [M17_KIND_BERT]   = { -3, +3, -3, -3, +3, +3, +3, +3 }, // 0xDF55
  [M17_KIND_EOT]    = { +3, +3, +3, +3, +3, +3, -3, +3 }, // 0x555D
};

char const *m17_kind_name(enum m17_kind kind){
  switch(kind){
  case M17_KIND_LSF: return "LSF";
  case M17_KIND_STREAM: return "stream";
  case M17_KIND_PACKET: return "packet";
  case M17_KIND_BERT: return "BERT";
  case M17_KIND_EOT: return "EoT";
  case M17_KINDS: break;
  }
  return "?";
}

static uint8_t const Randomizer[M17_PAYLOAD_BITS / 8] = {
  0xD6, 0xB5, 0xE2, 0x30, 0x82, 0xFF, 0x84, 0x62, 0xBA, 0x4E, 0x96, 0x90, 0xD8, 0x98, 0xDD, 0x5D,
  0x0C, 0xC8, 0x52, 0x43, 0x91, 0x1D, 0xF8, 0x6E, 0x68, 0x2F, 0x35, 0xDA, 0x14, 0xEA, 0xCD, 0x76,
  0x19, 0x8D, 0xD5, 0x80, 0xD1, 0x33, 0x87, 0x13, 0x57, 0x18, 0x2D, 0x29, 0x78, 0xC3,
};

uint16_t m17_crc(uint8_t const *data,size_t n){
  assert(data != NULL || n == 0);
  uint16_t crc = 0xFFFF;
  for(size_t i=0; i < n; i++){
    crc ^= (uint16_t)(data[i] << 8);
    for(int b=0; b < 8; b++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x5935) : (uint16_t)(crc << 1);
  }
  return crc;
}

static inline float clampf(float v,float lo,float hi){ return v < lo ? lo : hi < v ? hi : v; }

void m17_payload_soft(float soft[M17_PAYLOAD_BITS],float const symbols[M17_PAYLOAD_SYMBOLS]){
  assert(soft != NULL && symbols != NULL);
  float air[M17_PAYLOAD_BITS];
  for(int i=0; i < M17_PAYLOAD_SYMBOLS; i++){
    float const v = symbols[i];
    air[2*i] = clampf(v,-2.0f,2.0f);
    air[2*i+1] = clampf(2.0f - fabsf(v),-1.0f,1.0f);
  }
  for(int i=0; i < M17_PAYLOAD_BITS; i++)
    if((Randomizer[i / 8] >> (7 - i % 8)) & 1)
      air[i] = -air[i];
  for(int i=0; i < M17_PAYLOAD_BITS; i++){
    int const k = (int)((45L * i + 92L * i * i) % M17_PAYLOAD_BITS);
    soft[i] = air[k];
  }
}

// ---------------- the convolutional code ----------------

// The puncture patterns: 1 kept, 0 not sent
static uint8_t const P1[61] = {
  1, 1,0,1,1, 1,0,1,1, 1,0,1,1, 1,0,1,1, 1,0,1,1, 1,0,1,1, 1,0,1,1, 1,0,1,1,
  1,0,1,1, 1,0,1,1, 1,0,1,1, 1,0,1,1, 1,0,1,1, 1,0,1,1, 1,0,1,1,
};
static uint8_t const P2[12] = { 1,1,1,1,1,1,1,1,1,1,1,0 };
static uint8_t const P3[8] = { 1,1,1,1,1,1,1,0 };

enum { Max_steps = 244 };  // the link setup frame's 240 bits and 4 flush bits

// The state is the last four input bits, the latest in bit 3
static inline int g1(int state,int u){ return u ^ ((state >> 1) & 1) ^ (state & 1); }
static inline int g2(int state,int u){ return u ^ ((state >> 3) & 1) ^ ((state >> 2) & 1) ^ (state & 1); }

// 'steps' input bits (the flush bits included) from 2 * steps soft values, G1's first, 0 where punctured.
// out[] gets the steps - 4 data bits, one a byte
static void viterbi(uint8_t *out,float const *pairs,int steps){
  assert(steps > 4 && steps <= Max_steps);
  uint16_t decisions[Max_steps]; // bit s: the predecessor of state s had a 1 as its oldest bit
  float metric[16],next[16];
  for(int s=0; s < 16; s++)
    metric[s] = s == 0 ? 0.0f : -1e30f;
  for(int t=0; t < steps; t++){
    float const a = pairs[2*t], b = pairs[2*t+1];
    uint16_t d = 0;
    for(int ns=0; ns < 16; ns++){
      int const u = ns >> 3;
      int const p0 = (ns & 7) << 1, p1 = p0 | 1;
      // A soft value is positive for a 0 bit: the branch's score is the agreement
      float const m0 = metric[p0] + (g1(p0,u) ? -a : a) + (g2(p0,u) ? -b : b);
      float const m1 = metric[p1] + (g1(p1,u) ? -a : a) + (g2(p1,u) ? -b : b);
      if(m1 > m0){
	next[ns] = m1;
	d |= (uint16_t)(1u << ns);
      } else
	next[ns] = m0;
    }
    decisions[t] = d;
    memcpy(metric,next,sizeof metric);
  }
  int state = 0;
  for(int t=steps-1; t >= 0; t--){
    if(t < steps - 4)
      out[t] = (uint8_t)(state >> 3);
    state = ((state & 7) << 1) | ((decisions[t] >> state) & 1);
  }
}

// The soft values of the punctured stream, 'n' of them, into pairs for 'steps' steps
static void depuncture(float *pairs,int steps,float const *soft,int n,uint8_t const *pattern,int period){
  int k = 0;
  for(int i=0; i < 2 * steps; i++)
    pairs[i] = pattern[i % period] && k < n ? soft[k++] : 0.0f;
  assert(k == n);
}

// The type 3 bits that disagree with 'bits' (steps - 4 of them) encoded again and punctured
static int count_errors(uint8_t const *bits,int steps,float const *soft,int n,uint8_t const *pattern,int period){
  int state = 0,k = 0,errors = 0;
  for(int t=0; t < steps; t++){
    int const u = t < steps - 4 ? bits[t] : 0;
    int const out[2] = { g1(state,u), g2(state,u) };
    for(int j=0; j < 2; j++){
      if(!pattern[(2*t + j) % period] || k >= n)
	continue;
      float const s = soft[k++];
      if((s < 0) != (out[j] != 0))
	errors++;
    }
    state = (u << 3) | (state >> 1);
  }
  return errors;
}

static void pack(uint8_t *out,uint8_t const *bits,int n){
  memset(out,0,(size_t)(n + 7) / 8);
  for(int i=0; i < n; i++)
    if(bits[i])
      out[i / 8] |= (uint8_t)(0x80 >> (i % 8));
}

// Decodes n soft values to (steps - 4) bits and packs them
static void decode(uint8_t *out,float const *soft,int n,int steps,uint8_t const *pattern,int period,int *errors){
  float pairs[2 * Max_steps];
  uint8_t bits[Max_steps];
  depuncture(pairs,steps,soft,n,pattern,period);
  viterbi(bits,pairs,steps);
  pack(out,bits,steps - 4);
  if(errors != NULL)
    *errors = count_errors(bits,steps,soft,n,pattern,period);
}

bool m17_decode_lsf(uint8_t lsf[M17_LSF_BYTES],float const soft[M17_PAYLOAD_BITS],int *errors){
  assert(lsf != NULL && soft != NULL);
  decode(lsf,soft,M17_PAYLOAD_BITS,8 * M17_LSF_BYTES + 4,P1,61,errors);
  return m17_crc(lsf,M17_LSF_BYTES) == 0; // the CRC over the data and the CRC itself leaves 0
}

void m17_decode_stream(uint8_t out[M17_STREAM_BYTES],float const soft[M17_PAYLOAD_BITS],int *errors){
  assert(out != NULL && soft != NULL);
  decode(out,soft + M17_LICH_BITS,M17_PAYLOAD_BITS - M17_LICH_BITS,8 * M17_STREAM_BYTES + 4,P2,12,errors);
}

void m17_decode_packet(uint8_t out[M17_PACKET_CHUNK + 1],float const soft[M17_PAYLOAD_BITS],int *errors){
  assert(out != NULL && soft != NULL);
  decode(out,soft,M17_PAYLOAD_BITS,8 * M17_PACKET_CHUNK + 6 + 4,P3,8,errors);
}

void m17_decode_lich(struct m17_lich *lich,float const soft[M17_PAYLOAD_BITS]){
  assert(lich != NULL && soft != NULL);
  memset(lich,0,sizeof *lich);
  lich->valid = true;
  uint8_t bits[48];
  for(int w=0; w < 4; w++){
    uint8_t word[24];
    for(int i=0; i < 24; i++)
      word[i] = soft[24*w + i] < 0 ? 1 : 0;
    int const fixed = golay24_decode(word);
    if(fixed < 0)
      lich->valid = false;
    else
      lich->corrected += fixed;
    memcpy(bits + 12*w,word,12);
  }
  uint8_t bytes[6];
  pack(bytes,bits,48);
  memcpy(lich->chunk,bytes,M17_LICH_CHUNK);
  lich->counter = bytes[5] >> 5;
  if(lich->counter >= M17_LICH_CHUNKS)
    lich->valid = false;
}

// ---------------- the link setup data ----------------

static char const Alphabet[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-/.";
static uint64_t const Forty9 = 262144000000000ULL;   // 40^9: the first value that is not a callsign
static uint64_t const Hash_last = 0xF46108FFFFFFULL; // '#' and a callsign up to here
static uint64_t const Broadcast = 0xFFFFFFFFFFFFULL;

uint64_t m17_address_value(uint8_t const a[6]){
  uint64_t v = 0;
  for(int i=0; i < 6; i++)
    v = v << 8 | a[i];
  return v;
}

static void base40(char *out,uint64_t v){
  int k = 0;
  while(v != 0 && k < 9){
    out[k++] = Alphabet[v % 40];
    v /= 40;
  }
  out[k] = '\0';
}

char *m17_address_text(char *out,uint8_t const address[6]){
  assert(out != NULL && address != NULL);
  uint64_t const v = m17_address_value(address);
  if(v == Broadcast)
    strcpy(out,"@ALL");
  else if(v != 0 && v < Forty9)
    base40(out,v);
  else if(v > Forty9 && v <= Hash_last){
    out[0] = '#';
    base40(out + 1,v - Forty9);
  } else {
    // 0 and 40^9 are reserved; the rest is the extended range, not defined
    static char const Hex[] = "0123456789ABCDEF";
    out[0] = '?';
    for(int i=0; i < 12; i++)
      out[1 + i] = Hex[(v >> (44 - 4*i)) & 0xF];
    out[13] = '\0';
  }
  return out;
}

struct m17_type m17_type_of(uint8_t const lsf[M17_LSF_BYTES]){
  uint8_t const hi = lsf[12], lo = lsf[13];
  struct m17_type t = {
    .stream = (lo & 1) != 0,
    .data = (enum m17_data_type)((lo >> 1) & 3),
    .encryption = (enum m17_encryption)((lo >> 3) & 3),
    .subtype = (lo >> 5) & 3,
    .signed_stream = (hi & 0x08) != 0,
    .can = ((hi & 7) << 1) | (lo >> 7),
  };
  return t;
}

char const *m17_data_name(enum m17_data_type data){
  switch(data){
  case M17_DATA: return "data";
  case M17_DATA_VOICE: return "voice";
  case M17_DATA_VOICE_DATA: return "voice+data";
  case M17_DATA_RESERVED: break;
  }
  return "reserved";
}

char const *m17_encryption_name(struct m17_type t){
  static char const *const Scrambler[4] = { "scrambler-8", "scrambler-16", "scrambler-24", "scrambler-reserved" };
  static char const *const Aes[4] = { "aes-128", "aes-192", "aes-256", "aes-reserved" };
  switch(t.encryption){
  case M17_ENCRYPTION_NONE: return NULL;
  case M17_ENCRYPTION_SCRAMBLER: return Scrambler[t.subtype & 3];
  case M17_ENCRYPTION_AES: return Aes[t.subtype & 3];
  case M17_ENCRYPTION_OTHER: break;
  }
  return "reserved";
}

enum m17_meta_type m17_meta_type(struct m17_type t){
  return t.encryption == M17_ENCRYPTION_NONE ? (enum m17_meta_type)(t.subtype & 3) : M17_META_RESERVED;
}

void m17_lich_reset(struct m17_lich_lsf *a){
  assert(a != NULL);
  memset(a,0,sizeof *a);
}

bool m17_lich_add(struct m17_lich_lsf *a,struct m17_lich const *lich){
  assert(a != NULL && lich != NULL);
  if(!lich->valid || lich->counter < 0 || lich->counter >= M17_LICH_CHUNKS)
    return false;
  memcpy(a->lsf + M17_LICH_CHUNK * lich->counter,lich->chunk,M17_LICH_CHUNK);
  a->have |= (uint8_t)(1 << lich->counter);
  return a->have == (1 << M17_LICH_CHUNKS) - 1 && m17_crc(a->lsf,M17_LSF_BYTES) == 0;
}

void m17_text_reset(struct m17_text *t){
  memset(t,0,sizeof *t);
}

bool m17_text_add(struct m17_text *t,uint8_t const meta[M17_META_BYTES]){
  assert(t != NULL && meta != NULL);
  uint8_t const need = meta[0] >> 4, block = meta[0] & 0xF;
  // The block a one-bit map, and among the message's blocks (1, 3, 7 or 15)
  if(need == 0 || (need & (need + 1)) != 0 || block == 0 || (block & (block - 1)) != 0 || (block & need) == 0)
    return false;
  if(need != t->need){
    // Another message (or the first)
    m17_text_reset(t);
    t->need = need;
  }
  int const index = __builtin_ctz(block);
  if((t->have & block) != 0 && memcmp(t->blocks[index],meta + 1,M17_TEXT_BLOCK) != 0){
    // A block held, changed: another message, whose other blocks are still to come
    uint8_t const n = t->need;
    m17_text_reset(t);
    t->need = n;
  }
  bool const complete = (t->have & t->need) == t->need;
  bool const changed = (t->have & block) == 0;
  memcpy(t->blocks[index],meta + 1,M17_TEXT_BLOCK);
  t->have |= block;
  return (t->have & t->need) == t->need && (!complete || changed);
}

void m17_text_get(struct m17_text const *t,char out[M17_TEXT_MAX + 1]){
  assert(t != NULL && out != NULL);
  int n = 0;
  if(t->need != 0 && (t->have & t->need) == t->need){
    for(int b=0; b < 4 && (t->need >> b) & 1; b++)
      for(int i=0; i < M17_TEXT_BLOCK; i++)
	out[n++] = (char)t->blocks[b][i];
  }
  // Padding (spaces, or NULs from some senders) dropped
  while(n > 0 && (out[n-1] == ' ' || out[n-1] == '\0'))
    n--;
  out[n] = '\0';
}

static int32_t signed24(uint8_t const *p){
  int32_t v = (int32_t)((uint32_t)p[0] << 16 | (uint32_t)p[1] << 8 | p[2]);
  return v & 0x800000 ? v - 0x1000000 : v;
}

bool m17_gnss_parse(struct m17_gnss *g,uint8_t const m[M17_META_BYTES]){
  assert(g != NULL && m != NULL);
  memset(g,0,sizeof *g);
  g->source = m[0] >> 4;
  g->station = m[0] & 0xF;
  int const validity = m[1] >> 4;
  g->position_valid = (validity & 8) != 0;
  g->altitude_valid = (validity & 4) != 0;
  g->velocity_valid = (validity & 2) != 0;
  g->radius_valid = (validity & 1) != 0;
  g->radius = 1 << ((m[1] >> 1) & 7);
  g->bearing = (m[1] & 1) << 8 | m[2];
  int32_t const lat = signed24(m + 3), lon = signed24(m + 6);
  g->latitude = lat * 90.0 / 8388607.0;
  g->longitude = lon * 180.0 / 8388607.0;
  g->altitude = ((unsigned)m[9] << 8 | m[10]) * 0.5 - 500.0;
  g->speed = ((unsigned)m[11] << 4 | m[12] >> 4) * 0.5;
  if(g->position_valid && (lat < -8388607 || lon < -8388607))
    g->position_valid = false; // -2^23 is never sent
  if(g->velocity_valid && g->bearing > 359)
    g->velocity_valid = false;
  return g->position_valid || g->altitude_valid || g->velocity_valid || g->radius_valid;
}

void m17_packet_reset(struct m17_packet *p){
  assert(p != NULL);
  p->length = 0;
  p->next = 0;
}

enum m17_packet_state m17_packet_add(struct m17_packet *p,uint8_t const frame[M17_PACKET_CHUNK + 1]){
  assert(p != NULL && frame != NULL);
  bool const eof = (frame[M17_PACKET_CHUNK] & 0x80) != 0;
  int const counter = (frame[M17_PACKET_CHUNK] >> 2) & 0x1F;
  if(p->next < 0 || (!eof && counter != p->next) || (eof && (counter < 1 || counter > M17_PACKET_CHUNK))
     || p->length + M17_PACKET_CHUNK > M17_PACKET_MAX){
    // (a frame 0 starts a packet afresh)
    bool const restart = !eof && counter == 0;
    m17_packet_reset(p);
    if(!restart){
      p->next = -1;
      return M17_PACKET_BAD;
    }
  }
  int const n = eof ? counter : M17_PACKET_CHUNK;
  memcpy(p->data + p->length,frame,(size_t)n);
  p->length += n;
  if(!eof){
    p->next++;
    return M17_PACKET_MORE;
  }
  p->next = -1;
  if(p->length < 2 || m17_crc(p->data,(size_t)p->length) != 0)
    return M17_PACKET_BAD;
  p->length -= 2;
  return M17_PACKET_DONE;
}

long m17_packet_protocol(uint8_t const *d,int length,int *used){
  assert(d != NULL && used != NULL);
  *used = 0;
  if(length < 1)
    return -1;
  int n;
  long v;
  if(d[0] < 0x80){
    *used = 1;
    return d[0];
  } else if((d[0] & 0xE0) == 0xC0){
    n = 2;
    v = d[0] & 0x1F;
  } else if((d[0] & 0xF0) == 0xE0){
    n = 3;
    v = d[0] & 0x0F;
  } else if((d[0] & 0xF8) == 0xF0){
    n = 4;
    v = d[0] & 0x07;
  } else
    return -1;
  if(length < n)
    return -1;
  for(int i=1; i < n; i++){
    if((d[i] & 0xC0) != 0x80)
      return -1;
    v = v << 6 | (d[i] & 0x3F);
  }
  static long const Least[5] = { 0, 0, 0x80, 0x800, 0x10000 };
  if(v < Least[n])
    return -1; // overlong
  *used = n;
  return v;
}
