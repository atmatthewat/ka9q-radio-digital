// A DMR transmitter for the receiver tests (see dmrgen.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "digital.h"
#include "dmrfec.h"
#include "dmrmsg.h"
#include "dmrgen.h"

static uint32_t Seed = 1;
void dmrgen_seed(uint32_t seed){
  Seed = seed != 0 ? seed : 1;
}
uint32_t dmrgen_random(void){ // xorshift32
  Seed ^= Seed << 13;
  Seed ^= Seed >> 17;
  Seed ^= Seed << 5;
  return Seed;
}

static void put_bits(uint8_t *dst,uint32_t value,int n){
  for(int i=0; i < n; i++)
    dst[i] = (value >> (n - 1 - i)) & 1;
}
static void put_sync(uint8_t *bits,enum dmr_sync sync){
  for(int i=0; i < DMR_SYNC_DIBITS; i++)
    put_bits(bits + DMR_SYNC_OFFSET_BITS + 2 * i,(uint32_t)dmr_sync_dibit(sync,i),2);
}
static void data_burst(struct dmrgen_station const *st,enum dmr_data_type type,uint8_t const info[96],uint8_t *bits){
  uint8_t coded[196],slot_type[20];
  memset(bits,0,DMR_BURST_BITS);
  dmr_bptc196_encode(info,coded,NULL);
  dmr_bptc196_to_burst(coded,bits);
  dmr_golay20_encode_bits((uint32_t)st->cc << 4 | (uint32_t)type,slot_type);
  memcpy(bits + 98,slot_type,10);
  memcpy(bits + 156,slot_type + 10,10);
  put_sync(bits,st->mobile ? DMR_SYNC_MS_DATA : DMR_SYNC_BS_DATA);
}
void dmrgen_idle(struct dmrgen_station const *st,uint8_t bits[DMR_BURST_BITS]){
  uint8_t info[96];
  for(int i=0; i < 96; i++)
    info[i] = dmrgen_random() >> 31;
  data_burst(st,DMR_DT_IDLE,info,bits);
}
static void lc_octets(struct dmrgen_station const *st,uint8_t lc[9]){
  uint8_t const o[9] = { 0, 0, 0, st->group >> 16, st->group >> 8, st->group, st->source >> 16, st->source >> 8, st->source };
  memcpy(lc,o,9);
}
void dmrgen_lc(struct dmrgen_station const *st,enum dmr_data_type type,uint8_t bits[DMR_BURST_BITS]){
  uint8_t lc[12],info[96];
  lc_octets(st,lc);
  dmr_rs129_encode(lc,type == DMR_DT_TERMINATOR_LC ? 0x99 : 0x96);
  for(int i=0; i < 12; i++)
    put_bits(info + 8 * i,lc[i],8);
  data_burst(st,type,info,bits);
}

// An AMBE+2 frame that needs no correction: a frame of silence, its unprotected bits (those whose
// change the decoder does not see) at random
static void voice_frame(uint8_t *frame72){
  static uint8_t const silence[9] = { 0xB9, 0xE8, 0x81, 0x52, 0x61, 0x73, 0x00, 0x2A, 0x6B };
  static bool unprotected[72],known;
  uint8_t bits[72];
  for(int i=0; i < 9; i++)
    put_bits(bits + 8 * i,silence[i],8);
  if(!known){
    for(int i=-1; i < 72; i++){
      struct dmr_voice_frame f;
      memcpy(f.bytes,silence,sizeof f.bytes);
      if(i >= 0)
        f.bytes[i / 8] ^= 0x80 >> i % 8;
      dmr_voice_frame_decode(&f);
      if(i < 0)
        assert(f.fec_errors == 0);
      else
        unprotected[i] = f.fec_errors == 0;
    }
    known = true;
  }
  for(int i=0; i < 72; i++)
    frame72[i] = unprotected[i] ? dmrgen_random() >> 31 : bits[i];
}
void dmrgen_voice(struct dmrgen_station const *st,int position,uint8_t bits[DMR_BURST_BITS]){
  uint8_t voice[216];
  for(int k=0; k < 3; k++)
    voice_frame(voice + 72 * k);
  memcpy(bits,voice,108);
  memcpy(bits + 156,voice + 108,108);
  if(position == 0){
    put_sync(bits,st->mobile ? DMR_SYNC_MS_VOICE : DMR_SYNC_BS_VOICE);
    return;
  }
  static enum dmr_lcss const lcss[6] = { 0, DMR_LCSS_FIRST, DMR_LCSS_CONTINUATION, DMR_LCSS_CONTINUATION, DMR_LCSS_LAST, DMR_LCSS_SINGLE };
  uint8_t emb[16],coded[128],info[77],lc[9];
  dmr_qr16_encode_bits((uint32_t)st->cc << 3 | (uint32_t)lcss[position],emb);
  memcpy(bits + 108,emb,8);
  memcpy(bits + 148,emb + 8,8);
  lc_octets(st,lc);
  for(int i=0; i < 9; i++)
    put_bits(info + 8 * i,lc[i],8);
  dmr_elc_checksum_append(info);
  dmr_bptc128_encode(info,coded);
  if(position < 5)
    memcpy(bits + 116,coded + 32 * (position - 1),32);
  else
    memset(bits + 116,0,32); // the null message
}

void dmrgen_init(struct dmrgen *g,struct dmrgen_station const *st){
  memset(g,0,sizeof *g);
  g->station = *st;
}
void dmrgen_free(struct dmrgen *g){
  free(g->symbols);
  memset(g,0,sizeof *g);
}
static void put_dibits(struct dmrgen *g,uint8_t const *bits,int ndibits){
  if(g->nsymbols + ndibits > g->capacity){
    g->capacity = 2 * (g->nsymbols + ndibits);
    g->symbols = realloc(g->symbols,(size_t)g->capacity * sizeof *g->symbols);
    assert(g->symbols != NULL);
  }
  for(int i=0; i < ndibits; i++) // 01 +3, 00 +1, 10 -1, 11 -3
    g->symbols[g->nsymbols++] = bits == NULL ? 0.0f : (bits[2 * i] ? -1.0f : 1.0f) * (bits[2 * i + 1] ? 3.0f : 1.0f);
}
void dmrgen_period(struct dmrgen *g,uint8_t const *bits){
  if(g->station.mobile)
    put_dibits(g,NULL,DMR_CACH_DIBITS);
  else {
    uint8_t tact[7],payload[17],cach[24];
    put_bits(tact,dmr_tact_encode((uint32_t)g->slot << 2),7);
    for(int i=0; i < 17; i++)
      payload[i] = dmrgen_random() >> 31;
    dmr_cach_join(tact,payload,cach);
    put_dibits(g,cach,DMR_CACH_DIBITS);
  }
  put_dibits(g,bits,DMR_BURST_DIBITS);
  g->slot ^= 1;
}
// The other timeslot's period
static void other(struct dmrgen *g){
  uint8_t bits[DMR_BURST_BITS];
  dmrgen_idle(&g->station,bits);
  dmrgen_period(g,g->station.mobile ? NULL : bits);
}
void dmrgen_idles(struct dmrgen *g,int periods){
  while(periods-- > 0)
    other(g);
}
void dmrgen_call(struct dmrgen *g,int headers,int superframes,int terminators){
  if(g->slot != 0)
    other(g);
  int const bursts = headers + 6 * superframes + terminators;
  for(int i=0; i < bursts; i++){
    uint8_t bits[DMR_BURST_BITS];
    if(i < headers)
      dmrgen_lc(&g->station,DMR_DT_VOICE_LC_HEADER,bits);
    else if(i < headers + 6 * superframes)
      dmrgen_voice(&g->station,(i - headers) % 6,bits);
    else
      dmrgen_lc(&g->station,DMR_DT_TERMINATOR_LC,bits);
    dmrgen_period(g,bits);
    other(g);
  }
}

void dmrgen_carrier(struct dmrgen const *g,float complex *iq,int n,int at,double amplitude,double offset,bool inverted){
  // Symbols as impulses through the root raised cosine make the frequency; at the symbols, after the
  // receiver's like filter, it is 648 Hz a step
  struct realfilter rrc;
  int const ok = init_rrc_realfilter(&rrc,DMRGEN_SAMPRATE,DMR_SYMBOL_RATE,0.2,8);
  assert(ok == 0);
  (void)ok;
  int const delay = 8 * DMRGEN_SPS;
  double phase = 0;
  for(int i=0; i < g->nsymbols * DMRGEN_SPS + delay; i++){
    int const k = i / DMRGEN_SPS;
    float const in = i % DMRGEN_SPS == 0 && k < g->nsymbols ? DMRGEN_SPS * g->symbols[k] : 0.0f;
    double const hz = 648.0 * realfilter_sample(&rrc,in);
    phase += 2 * M_PI * ((inverted ? -hz : hz) + offset) / DMRGEN_SAMPRATE;
    phase = fmod(phase,2 * M_PI);
    int const symbol = (i - delay + DMRGEN_SPS / 2) / DMRGEN_SPS; // the one on the air
    int const to = at + i - delay;
    if(i >= delay && to >= 0 && to < n && symbol < g->nsymbols && g->symbols[symbol] != 0.0f)
      iq[to] += (float)amplitude * cexp(I * phase);
  }
  free_realfilter(&rrc);
}
void dmrgen_noise(float complex *iq,int n,double power){
  for(int i=0; i < n; i++){
    double const u = (dmrgen_random() + 1.0) / 4294967297.0,v = dmrgen_random() / 4294967296.0;
    iq[i] += sqrt(-power * log(u)) * cexp(I * 2 * M_PI * v);
  }
}
