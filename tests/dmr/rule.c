// The call tracker's encryption rule, the last word wins (dmrcall.c), on constructed bursts: each case
// counts the frames labelled clear, encrypted and unconfirmed, frame by frame where it matters
// usage: rule (exit status 0: all pass)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dmrcall.h"

static char Labels[4096]; // one letter a frame: c clear, e encrypted, u unconfirmed
static uint32_t Dest[4096],Src[4096]; // each frame's destination and source
static int Nlabels;
static int Failures;

static void voice(void *arg,char const *system,char const *site,struct dmr_voice_record const *r){
  (void)arg; (void)system; (void)site;
  char l = !dmr_voice_record_encrypted(r) ? 'c' : (r->flags & DMR_VF_UNCONFIRMED) ? 'u' : 'e';
  if(Nlabels < (int)sizeof Labels - 1){
    Dest[Nlabels] = r->destination_id;
    Src[Nlabels] = r->source_id;
    Labels[Nlabels++] = l;
  }
  Labels[Nlabels] = '\0';
}

static struct dmr_call_tracker T;
static struct dmr_channel Ch = { "SYS", "SITE", "ch1", 453425000, 0, 0 };
static uint64_t Now;
static int Pos; // superframe position of the next voice burst

static uint32_t Allowed; // the talkgroup predicate allows only this one (0: no predicate)
static bool allow(void *arg,uint32_t destination,bool unit){ (void)arg; (void)unit; return destination == Allowed; }
static void reset(void){
  dmr_call_init(&T,NULL);
  if(Allowed != 0)
    dmr_call_set_talkgroup_predicate(&T,allow,NULL);
  dmr_call_set_voice_sink(&T,voice,NULL);
  Nlabels = 0;
  Labels[0] = '\0';
  Now = 1000000000;
  Pos = 0;
}

static bool Wide; // the next LCs are Capacity Plus wide-area voice LCs (8-bit talkgroup, 16-bit source)
static void lc_bytes(uint8_t out[9],uint32_t tg,uint32_t src,bool privacy){
  memset(out,0,9);
  if(Wide){
    out[0] = 0x04;
    out[1] = 0x10;
    out[2] = privacy ? 0x40 : 0x00;
    out[5] = (uint8_t)tg;
    out[7] = (uint8_t)(src >> 8); out[8] = (uint8_t)src;
    return;
  }
  out[0] = 0x00; // group voice channel user, PF 0
  out[1] = 0x00; // standard FID
  out[2] = privacy ? 0x40 : 0x00;
  out[3] = (uint8_t)(tg >> 16); out[4] = (uint8_t)(tg >> 8); out[5] = (uint8_t)tg;
  out[6] = (uint8_t)(src >> 16); out[7] = (uint8_t)(src >> 8); out[8] = (uint8_t)src;
}

static void data_burst(enum dmr_data_type type,uint32_t tg,uint32_t src,bool privacy,bool learned){
  struct dmr_burst b;
  dmr_burst_init(&b);
  b.timestamp_us = Now;
  b.slot = 1;
  b.mode = DMR_STATION_BS;
  b.sync = DMR_SYNC_BS_DATA;
  b.kind = DMR_KIND_DATA;
  b.slot_type_valid = true;
  b.data_type = type;
  static struct dmr_burst_messages m;
  memset(&m,0,sizeof m);
  m.slot = 1;
  m.superframe_position = -1;
  m.has_data = true;
  m.data.data_type = type;
  m.data.status = DMR_DATA_VALID;
  if(type == DMR_DT_PI_HEADER){
    m.data.has_pi = true;
    m.data.pi.algorithm_id = 0x21;
    m.data.pi.key_id = 5;
  } else if(type == DMR_DT_VOICE_LC_HEADER || type == DMR_DT_TERMINATOR_LC){
    uint8_t lc[9];
    lc_bytes(lc,tg,src,privacy);
    m.data.has_lc = true;
    dmr_lc_parse(&m.data.lc,lc);
    m.data.lc_uncorrected = true;
    m.data.learned_mask = learned;
  }
  dmr_call_on_burst(&T,&Ch,&b,&m);
  Now += 60000;
  Pos = 0;
}

// What a voice burst carries besides its voice
struct extra {
  int fec;               // corrections over the three frames
  bool emb_pi;
  bool has_lc;           // an embedded LC completes here (burst E)
  uint32_t tg,src;
  bool privacy;
  bool learned;
  int burst_f;           // 0 nothing, 1 null, 2 encryption parameters, 3 reverse channel (the other slot's)
  uint64_t skip_us;      // time before this burst beyond the 60 ms
};
static void voice_burst(struct extra const *x){
  Now += x->skip_us;
  struct dmr_burst b;
  dmr_burst_init(&b);
  b.timestamp_us = Now;
  b.slot = 1;
  b.mode = DMR_STATION_BS;
  b.kind = (enum dmr_kind)(DMR_KIND_VOICE_A + Pos);
  if(Pos == 0){
    b.sync = DMR_SYNC_BS_VOICE;
  } else {
    b.emb_valid = true;
    b.emb_pi = x->emb_pi;
  }
  static struct dmr_burst_messages m;
  memset(&m,0,sizeof m);
  m.slot = 1;
  m.has_voice = true;
  m.superframe_position = Pos;
  m.voice.frames[0].fec_errors = x->fec;
  if(x->has_lc){
    uint8_t lc[9];
    lc_bytes(lc,x->tg,x->src,x->privacy);
    m.has_embedded_lc = true;
    dmr_lc_parse(&m.embedded_lc.lc,lc);
    m.embedded_lc.learned_mask = x->learned;
  }
  if(Pos == 5 && x->burst_f != 0){
    m.has_single_burst = true;
    m.single_burst.kind = x->burst_f == 2 ? DMR_SB_ENCRYPTION_PARAMETERS : x->burst_f == 3 ? DMR_SB_REVERSE_CHANNEL : DMR_SB_NULL;
    m.single_burst.algorithm_id = 0x21;
    m.single_burst.key_id = 7;
  }
  dmr_call_on_burst(&T,&Ch,&b,&m);
  Now += 60000;
  Pos = (Pos + 1) % 6;
}

// One superframe A-F: the embedded LC at E (unless lc < 0), burst F as given
static void superframe(uint32_t tg,uint32_t src,int lc,int burst_f,bool emb_pi){
  for(int i=0; i < 6; i++){
    struct extra x = {0};
    x.emb_pi = emb_pi;
    if(i == 4 && lc >= 0){
      x.has_lc = true;
      x.tg = tg;
      x.src = src;
      x.privacy = lc == 1;
    }
    x.burst_f = burst_f;
    voice_burst(&x);
  }
}

static void expect(char const *name,char const *want){
  dmr_call_flush(&T);
  bool const ok = strcmp(Labels,want) == 0;
  printf("%s %s\n",ok ? "PASS" : "FAIL",name);
  if(!ok){
    printf("  want %s\n  got  %s\n",want,Labels);
    Failures++;
  }
}
// n copies of a letter
static char const *rep(char *buf,char l,int n){
  char *p = buf + strlen(buf);
  for(int i=0; i < n; i++)
    *p++ = l;
  *p = '\0';
  return buf;
}

int main(void){
  char w[4096];

  reset(); // a clear call: header, three superframes, burst F null
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,false,false);
  for(int i=0; i < 3; i++) superframe(3,1001,0,1,false);
  data_burst(DMR_DT_TERMINATOR_LC,3,1001,false,false);
  w[0] = 0; expect("clear call",rep(w,'c',54));

  reset(); // an encrypted call: the header's privacy bit
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,true,false);
  for(int i=0; i < 3; i++) superframe(3,1001,1,1,false);
  w[0] = 0; expect("encrypted by the header",rep(w,'e',54));

  reset(); // PI header then a clear-bit header: the parameters say encrypted until burst F says not
  data_burst(DMR_DT_PI_HEADER,0,0,false,false);
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,true,false);
  for(int i=0; i < 2; i++) superframe(3,1001,1,2,false);
  w[0] = 0; expect("PI header and privacy bit",rep(w,'e',36));

  reset(); // an encrypted call entered late at A: A-D decoded (no word yet), then encrypted from E
  for(int i=0; i < 3; i++) superframe(3,1001,1,1,false);
  w[0] = 0; rep(w,'c',12); expect("late entry, encrypted",rep(w,'e',42));

  reset(); // a clear call with one damaged LC saying encrypted: muted from that E to the next E
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,false,false);
  superframe(3,1001,0,1,false);
  superframe(3,1001,1,1,false);
  superframe(3,1001,0,1,false);
  w[0] = 0; rep(w,'c',18 + 12); rep(w,'e',18); expect("one LC says encrypted",rep(w,'c',6));

  reset(); // a clear call with one damaged burst F saying encrypted: muted from that F to the next F
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,false,false);
  superframe(3,1001,0,1,false);
  superframe(3,1001,0,2,false);
  superframe(3,1001,0,1,false);
  w[0] = 0; rep(w,'c',18 + 15); rep(w,'e',3 + 15); expect("one burst F says encrypted",rep(w,'c',3));

  reset(); // LCs without the privacy bit, burst F's parameters in every superframe: the LCs do not undo them
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,false,false);
  for(int i=0; i < 3; i++) superframe(3,1001,0,2,false);
  w[0] = 0; rep(w,'c',15); expect("burst F parameters, clear LCs",rep(w,'e',39));

  reset(); // EMB PI = 1 on a clear call says nothing
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,false,false);
  for(int i=0; i < 3; i++) superframe(3,1001,0,1,true);
  w[0] = 0; expect("EMB PI = 1 on a clear call",rep(w,'c',54));

  reset(); // an LC with a learned residual says encrypted but never clear
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,true,false);
  for(int i=0; i < 6; i++){
    struct extra x = {0};
    if(i == 4){ x.has_lc = true; x.tg = 3; x.src = 1001; x.privacy = false; x.learned = true; }
    voice_burst(&x);
  }
  w[0] = 0; expect("learned LC does not say clear",rep(w,'e',18));

  reset(); // noise: a late entry of one burst with a noisy voice, no identity: not clear
  { struct extra x = {0}; x.fec = 17; voice_burst(&x); }
  w[0] = 0; expect("noise late entry",rep(w,'u',3));

  reset(); // a weak but real late entry: clean enough voice is clear before the identity
  { struct extra x = {0}; x.fec = 7; voice_burst(&x); x.fec = 12; voice_burst(&x); }
  w[0] = 0; rep(w,'c',3); expect("weak late entry",rep(w,'u',3));

  reset(); // a new talker keeps the words: encrypted by burst F only, the new talker's clear LC does not undo it
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,false,false);
  superframe(3,1001,0,2,false);  // c x15, e x3
  superframe(3,2002,0,2,false);  // new talker at E: A-D encrypted; E carried (unconfirmed); F's parameters its own
  superframe(3,2002,0,1,false);  // A-E encrypted, F null: clear
  w[0] = 0; rep(w,'c',15); rep(w,'e',3 + 12); rep(w,'u',3); rep(w,'e',3 + 15); expect("new talker keeps the words",rep(w,'c',3));

  reset(); // an embedded LC assembled across a gap does not say clear
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,true,false);
  superframe(3,1001,1,1,false);
  for(int i=0; i < 6; i++){
    struct extra x = {0};
    if(i == 0) x.skip_us = 360000; // a superframe missing: a gap before A, the position still right
    if(i == 2){ x.has_lc = true; x.tg = 3; x.src = 1001; x.privacy = false; } // only 3 bursts since the gap
    voice_burst(&x);
  }
  superframe(3,1001,0,1,false); // a whole LC after the gap: clear from E
  w[0] = 0; rep(w,'e',18 + 18 + 12); expect("LC across a gap",rep(w,'c',6));

  reset(); // a clear new talker after an encrypted one: the LC that names it says clear at once
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,true,false);
  superframe(3,1001,1,1,false);  // e x18
  superframe(3,2002,0,1,false);  // A-D e; E names the new talker, clear: E and F clear
  superframe(3,2002,0,1,false);  // c x18
  w[0] = 0; rep(w,'e',18 + 12); expect("clear new talker after an encrypted one",rep(w,'c',6 + 18));

  reset(); // a reverse channel burst F is the other slot's: it does not undo burst F's parameters
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,false,false);
  superframe(3,1001,0,2,false);  // c x15, then F: encrypted
  superframe(3,1001,0,3,false);  // RC in F: still encrypted
  superframe(3,1001,0,1,false);  // null in F: clear again
  w[0] = 0; rep(w,'c',15); rep(w,'e',3 + 18 + 15); expect("reverse channel burst F says nothing",rep(w,'c',3));

  reset(); // the next transmission starts clear: an encrypted one, a terminator, a clear one
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1001,true,false);
  superframe(3,1001,1,1,false);
  data_burst(DMR_DT_TERMINATOR_LC,3,1001,true,false);
  data_burst(DMR_DT_VOICE_LC_HEADER,3,1002,false,false);
  superframe(3,1002,0,1,false);
  w[0] = 0; rep(w,'e',18); expect("next transmission",rep(w,'c',18));

  // Identity. A source-0 header for another talkgroup after a header: another transmission
  reset();
  data_burst(DMR_DT_VOICE_LC_HEADER,1,1001,false,false);
  data_burst(DMR_DT_VOICE_LC_HEADER,2,0,false,false);
  superframe(2,0,0,1,false);
  dmr_call_flush(&T);
  { bool ok = T.counters.transmissions == 2 && Nlabels == 18 && Dest[0] == 2 && Dest[17] == 2;
    printf("%s source-0 header to TG 2 after TG 1: %llu transmissions, frames under TG %u\n",ok ? "PASS" : "FAIL",
           (unsigned long long)T.counters.transmissions,Nlabels > 0 ? Dest[0] : 0); Failures += !ok; }
  // ... and a source-0 embedded LC for another talkgroup in a call with no terminator: a new talker
  reset();
  data_burst(DMR_DT_VOICE_LC_HEADER,1,1001,false,false);
  superframe(1,1001,0,1,false);
  superframe(2,0,0,1,false);
  dmr_call_flush(&T);
  { bool ok = T.counters.transmissions == 2 && Nlabels == 36 && Dest[0] == 1 && Dest[29] == 1 && Dest[30] == 2 && Dest[35] == 2;
    printf("%s source-0 embedded LC to TG 2 in a TG 1 call: %llu transmissions, frame 31 under TG %u\n",ok ? "PASS" : "FAIL",
           (unsigned long long)T.counters.transmissions,Nlabels > 30 ? Dest[30] : 0); Failures += !ok; }
  // Capacity Plus: a source-0 wide-area header, then one naming the radio, same talkgroup: one transmission
  reset();
  Wide = true;
  data_burst(DMR_DT_VOICE_LC_HEADER,1,0,false,false);
  data_burst(DMR_DT_VOICE_LC_HEADER,1,123,false,false);
  superframe(1,123,0,1,false);
  Wide = false;
  dmr_call_flush(&T);
  { bool ok = T.counters.transmissions == 1 && Nlabels == 18 && Dest[0] == 1 && Src[0] == 123;
    printf("%s Cap+ source-0 header then the radio's: %llu transmission(s), src %u\n",ok ? "PASS" : "FAIL",
           (unsigned long long)T.counters.transmissions,Nlabels > 0 ? Src[0] : 0); Failures += !ok; }
  // The recording filter, asked again on the full identity: wide-area TG 7, then the standard LC's TG 65543
  for(int k=0; k < 2; k++){
    Allowed = k == 0 ? 65543 : 7;
    reset();
    Wide = true;
    data_burst(DMR_DT_VOICE_LC_HEADER,7,123,false,false);
    Wide = false;
    data_burst(DMR_DT_VOICE_LC_HEADER,65543,123,false,false);
    superframe(65543,123,0,1,false);
    superframe(65543,123,0,1,false);
    dmr_call_flush(&T);
    bool const ok = k == 0 ? (Nlabels == 36 && Dest[0] == 65543 && T.counters.not_recorded == 0)
                           : (Nlabels == 0 && T.counters.not_recorded == 1);
    printf("%s filter allows only %u: %d records%s, not_recorded %llu\n",ok ? "PASS" : "FAIL",Allowed,Nlabels,
           Nlabels > 0 ? (Dest[0] == 65543 ? " under 65543" : " under another TG") : "",(unsigned long long)T.counters.not_recorded);
    Failures += !ok;
  }
  Allowed = 0;

  printf("%s: %d failure(s)\n",Failures == 0 ? "ALL PASS" : "FAILED",Failures);
  return Failures != 0;
}
