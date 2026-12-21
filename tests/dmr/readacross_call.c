// The 2026-12-05 read-across, call tracker: a Hytera XPT site's voice LCs carry 16-bit addresses
// (trunk-recorder-pro), and the MI is a superframe's, stepped every superframe, a hidden IV naming the
// next one (GopherTrunk, DSD-FME). Constructed bursts, as call/rule.c
// -DOLD: built against the revision before
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrcall.h"

static int Failures;
static void check(bool ok,char const *what){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  if(!ok)
    Failures++;
}

enum { MAXF = 512 };
static uint32_t Mi[MAXF],Dest[MAXF],Src[MAXF];
static bool Enc[MAXF];
static int N;
static void voice(void *arg,char const *system,char const *site,struct dmr_voice_record const *r){
  (void)arg; (void)system; (void)site;
  if(N < MAXF){
    Mi[N] = r->message_indicator;
    Dest[N] = r->destination_id;
    Src[N] = r->source_id;
    Enc[N] = dmr_voice_record_encrypted(r);
    N++;
  }
}
static struct dmr_call_tracker T;
static struct dmr_channel Ch = { "SYS", "SITE", "ch1", 453425000, 0, 0 };
static uint64_t Now;
static int Pos;
static void reset(bool xpt){
  struct dmr_call_config c;
  dmr_call_config_init(&c);
#ifndef OLD
  c.xpt_addresses = xpt;
#else
  (void)xpt;
#endif
  dmr_call_init(&T,&c);
  dmr_call_set_voice_sink(&T,voice,NULL);
  N = 0;
  Now = 1000000000;
  Pos = 0;
}
static void burst_base(struct dmr_burst *b){
  dmr_burst_init(b);
  b->timestamp_us = Now;
  b->slot = 1;
  b->mode = DMR_STATION_BS;
}
static void header(uint8_t const lc9[9]){
  struct dmr_burst b;
  burst_base(&b);
  b.sync = DMR_SYNC_BS_DATA;
  b.kind = DMR_KIND_DATA;
  b.slot_type_valid = true;
  b.data_type = DMR_DT_VOICE_LC_HEADER;
  static struct dmr_burst_messages m;
  memset(&m,0,sizeof m);
  m.slot = 1;
  m.superframe_position = -1;
  m.has_data = true;
  m.data.data_type = DMR_DT_VOICE_LC_HEADER;
  m.data.status = DMR_DATA_VALID;
  m.data.has_lc = true;
  dmr_lc_parse(&m.data.lc,lc9);
  m.data.lc_uncorrected = true;
  dmr_call_on_burst(&T,&Ch,&b,&m);
  Now += 60000;
  Pos = 0;
}
static void pi_header(uint32_t mi){
  struct dmr_burst b;
  burst_base(&b);
  b.sync = DMR_SYNC_BS_DATA;
  b.kind = DMR_KIND_DATA;
  b.slot_type_valid = true;
  b.data_type = DMR_DT_PI_HEADER;
  static struct dmr_burst_messages m;
  memset(&m,0,sizeof m);
  m.slot = 1;
  m.superframe_position = -1;
  m.has_data = true;
  m.data.data_type = DMR_DT_PI_HEADER;
  m.data.status = DMR_DATA_VALID;
  m.data.has_pi = true;
  m.data.pi.algorithm_id = 0x21;
  m.data.pi.key_id = 5;
  m.data.pi.mi = mi;
  dmr_call_on_burst(&T,&Ch,&b,&m);
  Now += 60000;
  Pos = 0;
}
// One voice burst; at F, encryption parameters when params, a hidden IV when iv != 0
static void voice_burst(bool params,uint32_t iv){
  struct dmr_burst b;
  burst_base(&b);
  b.kind = (enum dmr_kind)(DMR_KIND_VOICE_A + Pos);
  if(Pos == 0)
    b.sync = DMR_SYNC_BS_VOICE;
  else
    b.emb_valid = true;
  static struct dmr_burst_messages m;
  memset(&m,0,sizeof m);
  m.slot = 1;
  m.has_voice = true;
  m.superframe_position = Pos;
  if(Pos == 5 && params){
    m.has_single_burst = true;
    m.single_burst.kind = DMR_SB_ENCRYPTION_PARAMETERS;
    m.single_burst.algorithm_id = 0x21;
    m.single_burst.key_id = 7;
  }
  if(Pos == 5 && iv != 0){
    m.has_hidden_iv = true;
    m.hidden_iv.iv = iv;
  }
  dmr_call_on_burst(&T,&Ch,&b,&m);
  Now += 60000;
  Pos = (Pos + 1) % 6;
}
static void superframe(bool params,uint32_t iv){
  for(int i=0; i < 6; i++)
    voice_burst(params,iv);
}
static uint32_t step(uint32_t mi){ // x^32 + x^4 + x^2 + 1, 32 shifts
  uint64_t l = mi;
  for(int i=0; i < 32; i++)
    l = (l << 1) | (((l >> 31) ^ (l >> 3) ^ (l >> 1)) & 1);
  return (uint32_t)l;
}
static uint32_t unstep(uint32_t mi){
  uint32_t l = mi;
  for(int i=0; i < 32; i++)
    l = (l >> 1) | (((l ^ (l >> 2) ^ (l >> 4)) & 1) << 31);
  return l;
}
// Frames [from, from + n) all encrypted with this MI
static bool frames_mi(int from,int n,uint32_t mi){
  for(int i=from; i < from + n; i++)
    if(i >= N || !Enc[i] || Mi[i] != mi)
      return false;
  return true;
}
static void show(int superframes){
  for(int s=0; s < superframes && s * 18 < N; s++)
    printf("     superframe %d: A %08x  E %08x  F %08x\n",s + 1,Mi[s * 18],Mi[s * 18 + 12],Mi[s * 18 + 15]);
}

static void xpt(void){
  // FID 0x68 FLCO 0: free/priority repeater 0x51, talkgroup 149, hash 0x7A, source 5006
  uint8_t const lc9[9] = {0x00,0x68,0x00,0x51,0x00,0x95,0x7A,0x13,0x8E};
  for(int on=0; on <= 1; on++){
    reset(on);
    header(lc9);
    superframe(false,0);
    dmr_call_flush(&T);
    printf("     xpt_addresses %d: tg %u source %u\n",on,N > 0 ? Dest[0] : 0,N > 0 ? Src[0] : 0);
    if(on)
      check(N == 18 && Dest[0] == 149 && Src[0] == 5006,"XPT site: FID 0x68 group voice read as TG 149 / RID 5006");
    else
      check(N == 18 && Dest[0] == 0x510095 && Src[0] == 0x7A138E,"other Hytera sites: 24 bits as before");
  }
  uint8_t const std9[9] = {0x00,0x00,0x00,0x51,0x00,0x95,0x7A,0x13,0x8E};
  reset(true);
  header(std9);
  superframe(false,0);
  dmr_call_flush(&T);
  check(N == 18 && Dest[0] == 149 && Src[0] == 5006,"XPT site: FID 0x00 group voice too");
}

static void mi_steps(void){
  uint32_t const x = 0x3b77735f;
  reset(false);
  pi_header(x);
  superframe(false,0);
  superframe(false,0);
  superframe(false,0);
  dmr_call_flush(&T);
  show(3);
  check(frames_mi(0,18,x) && frames_mi(18,18,step(x)) && frames_mi(36,18,step(step(x))),
        "PI header, no hidden IV: the MI steps every superframe");

  // A hidden IV that is not the prediction, at the first superframe's burst F: the next superframe's
  uint32_t const y = 0x12345678;
  reset(false);
  pi_header(x);
  superframe(false,y);
  superframe(false,0);
  superframe(false,0);
  dmr_call_flush(&T);
  show(3);
  check(frames_mi(0,18,x),"burst F's frames keep their own superframe's MI");
  check(frames_mi(18,18,y) && frames_mi(36,18,step(y)),"the hidden IV is the next superframe's, then stepped");

  // Late entry: no PI header; burst F says encrypted and carries the IV z
  uint32_t const z = 0x0badf00d;
  reset(false);
  superframe(true,z);
  superframe(true,0);
  dmr_call_flush(&T);
  show(2);
  check(frames_mi(15,3,unstep(z)) && frames_mi(18,18,z),"late entry: burst F gets the step back from the IV, the next superframe the IV");
}

int main(void){
  xpt();
  mi_steps();
  printf("%s\n",Failures == 0 ? "ALL PASS" : "FAILED");
  return Failures != 0;
}
