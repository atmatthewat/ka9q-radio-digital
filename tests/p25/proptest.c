// proptest: p25trunk.c's encryption rule, checked on random step sequences against an oracle that
// applies the rule itself, from the same messages.
//   The rule (the last word wins): a call starts clear unless the grant that starts it has the
//   service options' encryption bit; after that an encryption bit set in a grant, update or channel
//   user link control, or a header or encryption sync with any ALGID but 0x80, makes it encrypted;
//   only a header or encryption sync with ALGID 0x80 makes it clear again. A clear encryption bit
//   and a protected link control say nothing. Once a header or sync has said 0x80 the encryption
//   bit no longer counts, until another ALGID or a new talker (F_NEW_TALKER), as some radios set
//   it in clear calls (sdrtrunk issue 2392).
// Checked: every voice unit's label (CLEAR or ENCRYPTED, by the oracle after the unit's own word;
// NONE with no call) and its encrypted flag; every call's encrypted, alg_known, algid and keyid
// after every step; and that following never changes on voice channel words alone (it goes by the
// grants: c->grant_enc), with and without follow_encrypted.
//   proptest [sequences [first_seed]]
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "p25msg.h"
#include "p25p1msg.h"
#include "p25p1.h"
#include "p25trunk.h"

#define MS (1000000LL)
#define MAXID 4096

// ---- Messages as octets ----
static void put_field(uint8_t *b, int start, int len, uint32_t v){
  for(int i = 0; i < len; i++){
    int const bit = start + i;
    if((v >> (len - 1 - i)) & 1)
      b[bit / 8] |= 0x80 >> (bit % 8);
    else
      b[bit / 8] &= ~(0x80 >> (bit % 8));
  }
}
static uint64_t chan_freq(int ch){ return 851000000ULL + 12500ULL * ch; }

// ---- The oracle: the rule, per call ----
struct oracle {
  bool known;          // the call has been seen by the oracle
  bool enc;
  bool alg_known;
  uint8_t alg;
  uint16_t kid;
  bool clear_said;     // a header or sync said 0x80 since the talker keyed up: the bit does not count
  bool followed;       // as last reported
};

// What a step carried, for the oracle
struct word {
  int duid;            // -1: a control channel message
  bool decoded;
  struct p25_msg m;
  // control: a grant carrying service options, on this channel
  bool carries_svc;
  uint64_t freq;
};

struct run {
  struct p25_trunk *t;
  int64_t now;
  struct oracle o[MAXID];
  // events of the step under way
  struct p25_trunk_event ev[64];
  int nev;
  // results
  long violations, follow_violations;
  long labels, clear, enc;
  char seq[128];      // the scenario's labels, C or E
  int nseq;
  long consistency;   // test bookkeeping errors
  bool verbose;
  char const *name;
};

static void on_event(void *arg, struct p25_trunk_event const *e){
  struct run *r = arg;
  if(r->nev < 64)
    r->ev[r->nev++] = *e;
  else
    r->consistency++;
}

static void begin_step(struct run *r){
  r->nev = 0;
}

static bool channel_user(struct p25_msg const *m){
  if(m->protect)
    return false;
  switch(m->kind){
  case P25_LC_GRP_V_CH_USR:
  case P25_LC_MOT_GRG_V_CH_USR:
  case P25_LC_UU_V_CH_USR:
  case P25_LC_TEL_INT_V_CH_USR:
    return true;
  default:
    return false;
  }
}

// The step's word applied to the call on its channel
static void apply(struct oracle *o, struct word const *w){
  if(w == NULL || !w->decoded)
    return;
  if(w->duid < 0){
    if(w->carries_svc && (w->m.svc & P25_SVC_ENCRYPTED) && !o->clear_said)
      o->enc = true;
    return;
  }
  switch(w->duid){
  case P25_DUID_LDU1:
    if(channel_user(&w->m) && (w->m.svc & P25_SVC_ENCRYPTED) && !o->clear_said)
      o->enc = true; // a clear bit says nothing, nor does a protected link control
    break;
  case P25_DUID_HDU:
    if(w->m.mfid != P25_MFID_STD)
      break; // another manufacturer's header: not read
    // fall through
  case P25_DUID_LDU2:
    o->alg = w->m.algid;
    o->kid = w->m.kid;
    o->alg_known = true;
    o->enc = w->m.algid != 0x80;
    o->clear_said = w->m.algid == 0x80;
    break;
  default:
    break;
  }
}

static void say(struct run *r, char const *what, uint32_t id){
  if(r->verbose)
    printf("  %s: VIOLATION call %u: %s\n", r->name, id, what);
}

// After a step: new calls start clear, the step's word applies to the call now on its channel, then
// the label and every call's state are checked against the oracle
static void end_step(struct run *r, struct word const *w, int decision){
  struct p25_trunk_call calls[P25_TRUNK_MAX_CALLS];
  int const n = p25_trunk_calls(r->t, calls, P25_TRUNK_MAX_CALLS);
  uint32_t here = 0;
  if(w != NULL)
    for(int i = 0; i < n && i < P25_TRUNK_MAX_CALLS; i++)
      if(calls[i].freq_hz == w->freq && calls[i].slot == -1)
        here = calls[i].id;
  // Starts: a call starts clear
  for(int i = 0; i < r->nev; i++)
    if(r->ev[i].type == P25_TRUNK_CALL_START && r->ev[i].call_id != 0 && r->ev[i].call_id < MAXID){
      struct oracle *o = &r->o[r->ev[i].call_id];
      memset(o, 0, sizeof *o);
      o->known = true;
      o->followed = (r->ev[i].flags & P25_TRUNK_F_FOLLOW) != 0;
    }
  // A new talker: the encryption bit counts again, in the grant or link control that names the new
  // talker too, so the talker is named first (begin_call(), voice_ldu1(); since 2026-11-30, before
  // that a grant's bit was weighed against the talker before)
  for(int i = 0; i < r->nev; i++)
    if(r->ev[i].type == P25_TRUNK_CALL_TALKER && (r->ev[i].flags & P25_TRUNK_F_NEW_TALKER) && r->ev[i].call_id < MAXID)
      r->o[r->ev[i].call_id].clear_said = false;
  if(here != 0 && here < MAXID)
    apply(&r->o[here], w);
  // Following: never changed by a voice channel word
  bool const voice_step = w != NULL && w->duid >= 0;
  for(int i = 0; i < r->nev; i++){
    struct p25_trunk_event const *e = &r->ev[i];
    if(e->type != P25_TRUNK_CALL_UPDATE || e->call_id == 0 || e->call_id >= MAXID)
      continue;
    bool const f = (e->flags & P25_TRUNK_F_FOLLOW) != 0;
    if(voice_step && r->o[e->call_id].known && f != r->o[e->call_id].followed){
      r->follow_violations++;
      if(r->verbose)
        printf("  %s: VIOLATION call %u following changed on a voice channel word: %s\n", r->name, e->call_id, e->text);
    }
    r->o[e->call_id].followed = f;
  }
  // The label
  if(w != NULL && (w->duid == P25_DUID_LDU1 || w->duid == P25_DUID_LDU2)){
    struct p25_trunk_label const *l = p25_trunk_label(r->t);
    if((int)l->decision != decision)
      r->consistency++;
    if(here == 0){
      if(decision != P25_TRUNK_VOICE_NONE){
        r->violations++;
        say(r, "a label with no call on the channel", l->call_id);
      }
    } else if(here < MAXID){
      r->labels++;
      struct oracle const *o = &r->o[here];
      int const want = o->enc ? P25_TRUNK_VOICE_ENCRYPTED : P25_TRUNK_VOICE_CLEAR;
      if(decision == P25_TRUNK_VOICE_CLEAR)
        r->clear++;
      else if(decision == P25_TRUNK_VOICE_ENCRYPTED)
        r->enc++;
      if(r->nseq < (int)sizeof r->seq - 1)
        r->seq[r->nseq++] = decision == P25_TRUNK_VOICE_CLEAR ? 'C' : decision == P25_TRUNK_VOICE_ENCRYPTED ? 'E' : '-';
      if(decision != want || l->encrypted != o->enc || l->call_id != here){
        r->violations++;
        say(r, o->enc ? "unit not labelled ENCRYPTED" : "unit not labelled CLEAR", here);
      }
    }
  }
  // Every call's encryption as it stands
  for(int i = 0; i < n && i < P25_TRUNK_MAX_CALLS; i++){
    struct p25_trunk_call const *c = &calls[i];
    if(c->id >= MAXID)
      continue;
    struct oracle const *o = &r->o[c->id];
    if(!o->known){
      r->consistency++; // a call the oracle never saw start
      continue;
    }
    if(c->encrypted != o->enc || c->alg_known != o->alg_known || (o->alg_known && (c->algid != o->alg || c->keyid != o->kid))){
      r->violations++;
      say(r, "call state differs from the rule", c->id);
    }
  }
}

// ---- Steps ----
static void control(struct run *r, uint8_t const b[12], bool carries_svc, int ch){
  struct word w;
  memset(&w, 0, sizeof w);
  w.duid = -1;
  w.decoded = true;
  p25_decode_tsbk(&w.m, b);
  w.carries_svc = carries_svc;
  w.freq = ch >= 0 ? chan_freq(ch) : 0;
  begin_step(r);
  p25_trunk_control(r->t, &w.m, 0x38d, r->now);
  end_step(r, ch >= 0 ? &w : NULL, 0);
}
static void tsbk_start(uint8_t b[12], int opcode, int mfid){
  memset(b, 0, 12);
  put_field(b, 0, 1, 1);
  put_field(b, 2, 6, opcode);
  put_field(b, 8, 8, mfid);
}
static void plan(struct run *r){
  uint8_t b[12];
  tsbk_start(b, 0x3d, 0);
  put_field(b, 16, 4, 1); put_field(b, 20, 9, 100); put_field(b, 29, 1, 1); put_field(b, 30, 8, 180);
  put_field(b, 38, 10, 100); put_field(b, 48, 32, 851000000 / 5);
  control(r, b, false, -1);
}
static void grant(struct run *r, int svc, int ch, int tg, uint32_t src){
  uint8_t b[12];
  tsbk_start(b, 0x00, 0);
  put_field(b, 16, 8, svc); put_field(b, 24, 4, 1); put_field(b, 28, 12, ch); put_field(b, 40, 16, tg);
  put_field(b, 56, 24, src);
  control(r, b, true, ch);
}
static void explicit_update(struct run *r, int svc, int ch, int tg){
  uint8_t b[12];
  tsbk_start(b, 0x03, 0);
  put_field(b, 16, 8, svc); put_field(b, 32, 4, 1); put_field(b, 36, 12, ch); put_field(b, 48, 4, 1);
  put_field(b, 52, 12, ch); put_field(b, 64, 16, tg);
  control(r, b, true, ch);
}
static void update(struct run *r, int ch, int tg){
  uint8_t b[12];
  tsbk_start(b, 0x02, 0);
  put_field(b, 16, 4, 1); put_field(b, 20, 12, ch); put_field(b, 32, 16, tg);
  put_field(b, 48, 4, 1); put_field(b, 52, 12, ch); put_field(b, 64, 16, tg);
  control(r, b, false, ch);
}
static void uu_grant(struct run *r, int ch, uint32_t tgt, uint32_t src, bool upd){
  uint8_t b[12];
  tsbk_start(b, upd ? 0x06 : 0x04, 0);
  put_field(b, 16, 4, 1); put_field(b, 20, 12, ch); put_field(b, 32, 24, tgt); put_field(b, 56, 24, src);
  control(r, b, false, ch); // the single-block unit to unit forms carry no service options
}
static void patch_grant(struct run *r, int svc, int ch, int sg, uint32_t src){
  uint8_t b[12];
  tsbk_start(b, 0x02, 0x90);
  put_field(b, 16, 8, svc); put_field(b, 24, 4, 1); put_field(b, 28, 12, ch); put_field(b, 40, 16, sg);
  put_field(b, 56, 24, src);
  control(r, b, true, ch);
}
static void patch_add(struct run *r, int sg, int g1, int g2){
  uint8_t b[12];
  tsbk_start(b, 0x00, 0x90);
  put_field(b, 16, 16, sg); put_field(b, 32, 16, g1); put_field(b, 48, 16, g2);
  control(r, b, false, -1);
}

// One voice unit; bytes NULL if its word did not decode
static int voice(struct run *r, int ch, int duid, uint8_t const *bytes, int erasures){
  struct word w;
  memset(&w, 0, sizeof w);
  w.duid = duid;
  w.freq = chan_freq(ch);
  begin_step(r);
  if(bytes != NULL){
    switch(duid){
    case P25_DUID_LDU1: p25_decode_lc(&w.m, bytes, false); break;
    case P25_DUID_TDULC: p25_decode_lc(&w.m, bytes, true); break;
    case P25_DUID_LDU2: p25_decode_es(&w.m, bytes); break;
    case P25_DUID_HDU: p25_decode_hdu(&w.m, bytes); break;
    }
    w.decoded = true;
    p25_trunk_voice_word(r->t, w.freq, -1, &w.m, erasures, r->now);
  }
  int const d = p25_trunk_voice_unit(r->t, w.freq, -1, duid, r->now);
  end_step(r, &w, d);
  return d;
}
static int lc_group(struct run *r, int ch, int svc, int tg, uint32_t src, int erasures){
  uint8_t b[9] = {0};
  put_field(b, 2, 6, 0x00); put_field(b, 16, 8, svc); put_field(b, 32, 16, tg); put_field(b, 48, 24, src);
  return voice(r, ch, P25_DUID_LDU1, b, erasures);
}
static int lc_motgrg(struct run *r, int ch, int svc, int sg, uint32_t src){
  uint8_t b[9] = {0};
  put_field(b, 2, 6, 0x00); put_field(b, 8, 8, 0x90); put_field(b, 16, 8, svc); put_field(b, 32, 16, sg);
  put_field(b, 48, 24, src);
  return voice(r, ch, P25_DUID_LDU1, b, 0);
}
static int lc_uu(struct run *r, int ch, int svc, uint32_t tgt, uint32_t src){
  uint8_t b[9] = {0};
  put_field(b, 2, 6, 0x03); put_field(b, 16, 8, svc); put_field(b, 24, 24, tgt); put_field(b, 48, 24, src);
  return voice(r, ch, P25_DUID_LDU1, b, 0);
}
static int lc_protected(struct run *r, int ch){
  uint8_t b[9] = {0};
  put_field(b, 0, 1, 1); put_field(b, 16, 8, 0x40); put_field(b, 32, 16, 5);
  return voice(r, ch, P25_DUID_LDU1, b, 0);
}
static int lc_failed(struct run *r, int ch){ return voice(r, ch, P25_DUID_LDU1, NULL, 0); }
static int es(struct run *r, int ch, int alg, int kid){
  uint8_t b[12] = {0};
  for(int i = 0; i < 9; i++) b[i] = (uint8_t)(0x11 * (i + 1));
  put_field(b, 72, 8, alg); put_field(b, 80, 16, kid);
  return voice(r, ch, P25_DUID_LDU2, b, 0);
}
static int es_failed(struct run *r, int ch){ return voice(r, ch, P25_DUID_LDU2, NULL, 0); }
static void hdu(struct run *r, int ch, int tg, int alg, int kid, int mfid){
  uint8_t b[15] = {0};
  put_field(b, 72, 8, mfid); put_field(b, 80, 8, alg); put_field(b, 88, 16, kid); put_field(b, 104, 16, tg);
  voice(r, ch, P25_DUID_HDU, b, 0);
}
static void tdu(struct run *r, int ch){ voice(r, ch, P25_DUID_TDU, NULL, 0); }
static void tdulc(struct run *r, int ch){
  uint8_t b[9] = {0};
  put_field(b, 2, 6, 0x0f); put_field(b, 48, 24, 0xFFFFFD);
  voice(r, ch, P25_DUID_TDULC, b, 0);
}
static void tick(struct run *r){
  begin_step(r);
  p25_trunk_tick(r->t, r->now);
  end_step(r, NULL, 0);
}
static void advance(struct run *r, int64_t ms){
  // Ticks every 250 ms, as a daemon would
  int64_t const end = r->now + ms * MS;
  while(r->now + 250 * MS < end){
    r->now += 250 * MS;
    tick(r);
  }
  r->now = end;
}

static struct run *new_run(char const *name, bool verbose, bool follow_encrypted){
  struct run *r = calloc(1, sizeof *r);
  struct p25_trunk_config cfg;
  memset(&cfg, 0, sizeof cfg);
  cfg.follow_encrypted = follow_encrypted;
  r->t = create_p25_trunk(&cfg, on_event, r);
  r->now = 3600LL * 1000 * MS;
  r->name = name;
  r->verbose = verbose;
  plan(r);
  return r;
}
static void finish_run(struct run *r){
  advance(r, 5000); // everything times out
  delete_p25_trunk(r->t);
}

// ---- Random sequences ----
static uint64_t rng_state;
static uint32_t rnd(void){
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return (uint32_t)(rng_state >> 33);
}
static int pick(int n){ return (int)(rnd() % (uint32_t)n); }

static void random_sequence(struct run *r, int steps){
  static int const chans[] = { 10, 11 };
  static int const tgs[] = { 100, 101, 0xFF10 };
  static uint32_t const units[] = { 0x11, 0x22, 0x33 };
  static int const algs[] = { 0x84, 0x84, 0xAA, 0x68, 0x00 };
  if(pick(4) == 0){
    patch_add(r, 0xFF10, 100, 102);
    patch_add(r, 0xFF10, 100, 102);
  }
  for(int i = 0; i < steps; i++){
    int const ch = chans[pick(2)];
    int const tg = tgs[pick(8) == 0 ? 1 + pick(2) : 0];
    uint32_t const src = units[pick(3)];
    int const svc = (pick(2) ? 0x40 : 0x00) | (pick(4) == 0 ? 0x04 : 0);
    switch(pick(41)){
    case 0: case 1: grant(r, svc, ch, tg, src); break;
    case 2: update(r, ch, tg); break;
    case 3: uu_grant(r, ch, 0x44, src, pick(2)); break;
    case 4: patch_grant(r, svc, ch, 0xFF10, src); break;
    case 5: case 6: hdu(r, ch, pick(4) ? tg : 0, pick(2) ? 0x80 : algs[pick(5)], 0x1234, pick(10) ? 0 : 0x90); break;
    case 7: case 8: case 9: case 10: case 11: case 12: case 13: case 14:
      lc_group(r, ch, svc, tg, src, pick(5) == 0 ? 1 + pick(3) : 0); break;
    case 15: lc_uu(r, ch, svc, 0x44, src); break;
    case 16: lc_motgrg(r, ch, svc, 0xFF10, src); break;
    case 17: lc_protected(r, ch); break;
    case 18: case 19: lc_failed(r, ch); break;
    case 20: case 21: case 22: case 23: case 24: es(r, ch, 0x80, 0); break;
    case 25: case 26: case 27: case 28: es(r, ch, 0x84, 0x1234); break;
    case 29: es(r, ch, algs[pick(5)], pick(2) ? 0x1234 : 0x4c2a); break;
    case 30: case 31: es_failed(r, ch); break;
    case 32: tdu(r, ch); break;
    case 33: tdulc(r, ch); break;
    case 34: advance(r, 3100 + pick(1000)); break;
    case 35: tick(r); break;
    case 36: explicit_update(r, svc, ch, tg); break;
    default:
      // A run of voice on one call: LDU1, LDU2 alternating, with the service options bit sometimes wrong
      {
        int const len = 2 + pick(8);
        int const base_svc = pick(2) ? 0x40 : 0x00;
        int const alg = pick(3) ? 0x84 : 0x80;
        for(int k = 0; k < len; k++){
          r->now += 180 * MS;
          int const s = pick(6) == 0 ? (base_svc ^ 0x40) : base_svc;
          if(pick(8) == 0)
            lc_failed(r, ch);
          else
            lc_group(r, ch, s, tg, src, 0);
          r->now += 180 * MS;
          int const q = pick(8);
          if(q == 0)
            es_failed(r, ch);
          else
            es(r, ch, q == 1 ? (alg == 0x80 ? 0x84 : 0x80) : alg, alg == 0x80 ? 0 : 0x1234);
        }
      }
      break;
    }
    r->now += pick(400) * MS;
  }
}

// ---- Fixed scenarios: how each is labelled ----
// With 'want', the labels must be exactly those (C clear, E encrypted, in order)
static long scenario_failures;
static void scenario_want(char const *name, void (*drive)(struct run *), char const *want){
  struct run *r = new_run(name, false, true);
  drive(r);
  finish_run(r);
  r->seq[r->nseq] = '\0';
  bool const bad = want != NULL && strcmp(r->seq, want) != 0;
  long const v = r->violations + r->follow_violations + (bad ? 1 : 0);
  scenario_failures += v + r->consistency;
  printf("%-58s clear=%-3ld encrypted=%-3ld violations=%ld%s", name, r->clear, r->enc, v, r->consistency ? " (bookkeeping errors)" : "");
  if(want != NULL)
    printf(" labels %s%s%s", r->seq, bad ? ", want " : "", bad ? want : "");
  printf("\n");
  free(r);
}
static void scenario(char const *name, void (*drive)(struct run *), bool verbose){
  (void)verbose;
  scenario_want(name, drive, NULL);
}
#define STEP(r) ((r)->now += 180 * MS)

static void s_clear_grant(struct run *r){
  grant(r, 0x00, 10, 100, 0x11);
  for(int i = 0; i < 4; i++){ STEP(r); lc_group(r, 10, 0x00, 100, 0x11, 0); STEP(r); es(r, 10, 0x80, 0); }
  STEP(r); tdu(r, 10);
}
static void s_clear_header(struct run *r){
  hdu(r, 10, 100, 0x80, 0, 0);
  for(int i = 0; i < 4; i++){ STEP(r); lc_group(r, 10, 0x00, 100, 0x11, 0); STEP(r); es(r, 10, 0x80, 0); }
  STEP(r); tdu(r, 10);
}
static void s_clear_late(struct run *r){
  for(int i = 0; i < 4; i++){ STEP(r); lc_group(r, 10, 0x00, 100, 0x11, 0); STEP(r); es(r, 10, 0x80, 0); }
  STEP(r); tdu(r, 10);
}
static void s_update_only(struct run *r){
  update(r, 10, 100);
  STEP(r); es(r, 10, 0x80, 0);
  for(int i = 0; i < 4; i++){ STEP(r); lc_group(r, 10, 0x00, 100, 0x11, 0); STEP(r); es(r, 10, 0x80, 0); }
  STEP(r); tdu(r, 10);
}
static void s_clear_lone_bad_sync(struct run *r){
  grant(r, 0x00, 10, 100, 0x11);
  STEP(r); lc_group(r, 10, 0x00, 100, 0x11, 0); STEP(r); es(r, 10, 0x68, 0x4c2a); // encrypted until the next sync
  for(int i = 0; i < 3; i++){ STEP(r); lc_group(r, 10, 0x00, 100, 0x11, 0); STEP(r); es(r, 10, 0x80, 0); }
  STEP(r); tdu(r, 10);
}
static void s_clear_after_enc_talker(struct run *r){
  grant(r, 0x40, 10, 100, 0x11);
  for(int i = 0; i < 2; i++){ STEP(r); lc_group(r, 10, 0x40, 100, 0x11, 0); STEP(r); es(r, 10, 0x84, 0x1234); }
  // Another talker, clear, in the same call: clear from its first clear sync
  for(int i = 0; i < 4; i++){ STEP(r); lc_group(r, 10, 0x00, 100, 0x22, 0); STEP(r); es(r, 10, 0x80, 0); }
  STEP(r); tdu(r, 10);
}
static void s_clear_after_enc_header(struct run *r){
  hdu(r, 10, 100, 0x84, 0x1234, 0);
  for(int i = 0; i < 2; i++){ STEP(r); lc_group(r, 10, 0x40, 100, 0x11, 0); STEP(r); es(r, 10, 0x84, 0x1234); }
  STEP(r); tdu(r, 10);
  // the channel's next call, clear
  r->now += 300 * MS; grant(r, 0x00, 10, 100, 0x22);
  for(int i = 0; i < 3; i++){ STEP(r); lc_group(r, 10, 0x00, 100, 0x22, 0); STEP(r); es(r, 10, 0x80, 0); }
  STEP(r); tdu(r, 10);
}
static void s_enc_no_bit(struct run *r){
  // An encrypted call whose grant and link control never set the encryption bit: clear until its sync
  grant(r, 0x00, 10, 100, 0x11);
  for(int i = 0; i < 3; i++){ STEP(r); lc_group(r, 10, 0x00, 100, 0x11, 0); STEP(r); es(r, 10, 0x84, 0x1234); }
  STEP(r); tdu(r, 10);
}
static void s_protected(struct run *r){
  grant(r, 0x00, 10, 100, 0x11);
  for(int i = 0; i < 3; i++){ STEP(r); lc_protected(r, 10); STEP(r); es(r, 10, 0x80, 0); }
  STEP(r); tdu(r, 10);
}
static void s_clear_said(struct run *r){
  // A header saying clear, then link control with the encryption bit (some radios set it in clear
  // calls): clear. A new talker with the bit, no header: encrypted until a sync says clear
  hdu(r, 10, 100, 0x80, 0, 0);
  for(int i = 0; i < 3; i++){ STEP(r); lc_group(r, 10, 0x40, 100, 0x11, 0); STEP(r); es(r, 10, 0x80, 0); }
  STEP(r); lc_group(r, 10, 0x40, 100, 0x22, 0);
  STEP(r); lc_group(r, 10, 0x40, 100, 0x22, 0);
  STEP(r); es(r, 10, 0x80, 0);
  STEP(r); lc_group(r, 10, 0x40, 100, 0x22, 0);
  STEP(r); tdu(r, 10);
  // the channel's next call, by link control with the bit
  r->now += 300 * MS; lc_group(r, 10, 0x40, 100, 0x33, 0);
  STEP(r); es(r, 10, 0x80, 0);
  STEP(r); lc_group(r, 10, 0x40, 100, 0x33, 0);
}
static void s_enc_svc_only(struct run *r){
  grant(r, 0x40, 10, 100, 0x11);
  for(int i = 0; i < 3; i++){ STEP(r); lc_group(r, 10, 0x40, 100, 0x11, 0); STEP(r); es_failed(r, 10); }
  STEP(r); tdu(r, 10);
}

int main(int argc, char **argv){
  long const nseq = argc > 1 ? atol(argv[1]) : 200000;
  long const first = argc > 2 ? atol(argv[2]) : 1;
  long viol = 0, fviol = 0, labels = 0, clear = 0, enc = 0, cons = 0, failing = 0;
  long first_failing = -1;
  for(long s = first; s < first + nseq; s++){
    rng_state = (uint64_t)s * 0x9E3779B97F4A7C15ULL + 1;
    struct run *r = new_run("random", false, (s & 1) != 0);
    random_sequence(r, 40 + pick(80));
    finish_run(r);
    viol += r->violations;
    fviol += r->follow_violations;
    labels += r->labels;
    clear += r->clear;
    enc += r->enc;
    cons += r->consistency;
    if(r->violations + r->follow_violations > 0){
      failing++;
      if(first_failing < 0)
        first_failing = s;
    }
    free(r);
  }
  printf("random sequences %ld (seeds %ld..%ld): labels=%ld clear=%ld encrypted=%ld\n", nseq, first,
         first + nseq - 1, labels, clear, enc);
  printf("  property violations: %ld in %ld sequences (first seed %ld)\n", viol + fviol, failing, first_failing);
  printf("  of which: labels or call state against the rule %ld, following changed by a voice channel word %ld\n", viol, fviol);
  printf("  bookkeeping errors: %ld\n", cons);
  if(first_failing >= 0){
    rng_state = (uint64_t)first_failing * 0x9E3779B97F4A7C15ULL + 1;
    struct run *r = new_run("first failing", true, (first_failing & 1) != 0);
    random_sequence(r, 40 + pick(80));
    finish_run(r);
    free(r);
  }
  printf("\nscenarios (units labelled)\n");
  scenario("clear grant, clear LC and syncs", s_clear_grant, false);
  scenario("clear header, clear LC and syncs", s_clear_header, false);
  scenario("late entry, clear LC and syncs", s_clear_late, false);
  scenario("grant update only (no svc), clear sync first", s_update_only, false);
  scenario("clear call, one miscorrected sync (0x68)", s_clear_lone_bad_sync, false);
  scenario("encrypted talker, then clear talker (clear sync)", s_clear_after_enc_talker, false);
  scenario("encrypted call (header), then a clear call on the channel", s_clear_after_enc_header, false);
  scenario("encrypted, no encryption bit anywhere (sync only)", s_enc_no_bit, false);
  scenario("protected link control, clear syncs", s_protected, false);
  scenario("encrypted on service options only, syncs fail", s_enc_svc_only, false);
  scenario_want("clear said, then the bit; new talker; new call", s_clear_said, "CCCCCCEECCECC");
  printf("scenario failures: %ld\n", scenario_failures);
  return viol || fviol || cons || scenario_failures ? 1 : 0;
}
