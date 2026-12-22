// test_trunk: nxdntrunk.c, scenario by scenario. Messages are built as the parser gives them
// (struct nxdn_msg), frames as the framer delivers them
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nxdntrunk.h"

static int failures = 0, checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } while(0)

#define MS (1000000LL)
#define S (1000000000LL)

// ---------------- events ----------------
enum { Max_events = 512 };
static struct nxdn_trunk_event events[Max_events];
static int nevents;
static bool verbose;
static void handler(void *arg,struct nxdn_trunk_event const *e){
  (void)arg;
  if(verbose)
    printf("    [%lld ms] %s\n",(long long)(e->time / MS),e->text);
  if(nevents < Max_events)
    events[nevents++] = *e;
}
static void clear_events(void){ nevents = 0; }
static int count(enum nxdn_trunk_event_type type){
  int n = 0;
  for(int i=0; i < nevents; i++)
    n += events[i].type == type;
  return n;
}
static struct nxdn_trunk_event const *last(enum nxdn_trunk_event_type type){
  for(int i=nevents - 1; i >= 0; i--)
    if(events[i].type == type)
      return &events[i];
  return NULL;
}

// ---------------- messages ----------------
static uint32_t local_location(uint32_t system,uint32_t site){ return (1u << 22) | (system << 5) | site; }
static struct nxdn_msg site_info(bool dfa,uint8_t step,uint8_t base,uint32_t location){
  struct nxdn_msg m;
  memset(&m,0,sizeof m);
  m.type = NXDN_MSG_SITE_INFO;
  m.rf = NXDN_RF_CONTROL;
  m.has_location = true;
  m.location = location;
  m.access = (struct nxdn_access){ true, dfa, step, base };
  m.control[0] = (struct nxdn_chan){ .valid = true, .dfa = dfa, .number = dfa ? 40000 : 72 };
  m.services = 0xBBC0;
  return m;
}
static struct nxdn_call call_fields(uint8_t type,uint16_t src,uint16_t dst,uint8_t mode){
  return (struct nxdn_call){ .valid = true, .call_type = type, .mode = mode, .has_source = true, .source = src, .destination = dst };
}
static struct nxdn_msg vgrant(uint16_t src,uint16_t tg,bool dfa,uint16_t chan){
  struct nxdn_msg m;
  memset(&m,0,sizeof m);
  m.type = dfa ? NXDN_MSG_VCALL_ASSGN_DUP : NXDN_MSG_VCALL_ASSGN;
  m.rf = NXDN_RF_CONTROL;
  m.call = call_fields(NXDN_CALL_CONFERENCE,src,tg,2);
  m.channel = (struct nxdn_chan){ .valid = true, .dfa = dfa, .number = chan, .rate = dfa ? 9600 : 0 };
  m.call_timer = 4;
  return m;
}
static struct nxdn_msg vcall_msg(uint16_t src,uint16_t tg,uint8_t cipher,uint8_t key){
  struct nxdn_msg m;
  memset(&m,0,sizeof m);
  m.type = NXDN_MSG_VCALL;
  m.rf = NXDN_RF_TRAFFIC;
  m.call = call_fields(NXDN_CALL_CONFERENCE,src,tg,2);
  m.has_cipher = true;
  m.cipher = cipher;
  m.key_id = key;
  return m;
}
static struct nxdn_msg simple(enum nxdn_msg_type type,uint16_t src,uint16_t tg){
  struct nxdn_msg m;
  memset(&m,0,sizeof m);
  m.type = type;
  m.rf = NXDN_RF_TRAFFIC;
  m.call = call_fields(NXDN_CALL_CONFERENCE,src,tg,2);
  return m;
}

// ---------------- frames ----------------
static uint64_t frame_number = 100;
static int frame(struct nxdn_trunk *t,uint64_t hz,enum nxdn_kind kind,bool voice,struct nxdn_msg const *a,struct nxdn_msg const *b,int64_t now){
  struct nxdn_trunk_frame f;
  memset(&f,0,sizeof f);
  f.kind = kind;
  f.number = frame_number++;
  f.voice[0] = f.voice[1] = voice;
  if(a != NULL)
    f.msgs[f.nmsgs++] = a;
  if(b != NULL)
    f.msgs[f.nmsgs++] = b;
  return nxdn_trunk_traffic(t,hz,&f,now);
}
static int voice(struct nxdn_trunk *t,uint64_t hz,int64_t now){ return frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,NULL,NULL,now); }
static int header(struct nxdn_trunk *t,uint64_t hz,struct nxdn_msg const *v,int64_t now){ return frame(t,hz,NXDN_KIND_SACCH_SINGLE,false,v,v,now); }

static struct nxdn_trunk_channel const Table[] = { { 677, 851012500 }, { 678, 851512500 }, { 72, 852262500 } };
static struct nxdn_trunk *make(struct nxdn_trunk_config *c){
  struct nxdn_trunk_config d;
  if(c == NULL){
    memset(&d,0,sizeof d);
    d.ran = -1;
    c = &d;
  }
  if(c->channels == NULL){
    c->channels = Table;
    c->nchannels = 3;
  }
  clear_events();
  return create_nxdn_trunk(c,handler,NULL);
}
static void site(struct nxdn_trunk *t,int64_t now){
  struct nxdn_msg m = site_info(false,0,0,local_location(85,1));
  nxdn_trunk_control(t,&m,now);
}

// ---------------- scenarios ----------------

// A grant by channel number, its call heard, repeated grants, the end
static void channel_numbers(void){
  printf("channel numbers\n");
  struct nxdn_trunk *t = make(NULL);
  site(t,0);
  CHECK(count(NXDN_TRUNK_CONTROL) == 1 && count(NXDN_TRUNK_SITE) == 1,"control and site events");
  CHECK(nxdn_trunk_ran(t) == 1 && nxdn_trunk_access(t) != NULL && !nxdn_trunk_access(t)->dfa,"RAN 1 learned, channel numbers");
  CHECK(nxdn_trunk_site(t)->control_hz[0] == 852262500,"control channel 72 from the table");
  struct nxdn_msg g = vgrant(4660,200,false,677);
  nxdn_trunk_control(t,&g,100 * MS);
  struct nxdn_trunk_event const *e = last(NXDN_TRUNK_CALL_START);
  CHECK(e != NULL && (e->flags & NXDN_TRUNK_F_FOLLOW) && e->freq_hz == 851012500 && e->destination == 200 && e->source == 4660
	&& e->rate == 9600 && !(e->flags & NXDN_TRUNK_F_FULL_RATE),"START followed on 851.0125 MHz, 9600 EHR");
  uint32_t const id = e ? e->call_id : 0;
  clear_events();
  nxdn_trunk_control(t,&g,600 * MS);
  CHECK(count(NXDN_TRUNK_CALL_START) == 0 && last(NXDN_TRUNK_CALL_UPDATE) && (last(NXDN_TRUNK_CALL_UPDATE)->flags & NXDN_TRUNK_F_GRANT)
	&& last(NXDN_TRUNK_CALL_UPDATE)->call_id == id,"a repeated grant refreshes the call");
  struct nxdn_msg v = vcall_msg(4660,200,0,0);
  CHECK(header(t,851012500,&v,700 * MS) == NXDN_TRUNK_VOICE_CLEAR,"header: clear");
  CHECK(nxdn_trunk_label(t)->call_id == id && nxdn_trunk_label(t)->enc_known,"the label names the call");
  for(int i=0; i < 8; i++)
    CHECK(voice(t,851012500,(740 + 40 * i) * MS) == NXDN_TRUNK_VOICE_CLEAR,"voice clear");
  struct nxdn_msg rel = simple(NXDN_MSG_TX_REL,4660,200);
  frame(t,851012500,NXDN_KIND_SACCH_SINGLE,false,&rel,&rel,1100 * MS);
  struct nxdn_trunk_call calls[4];
  CHECK(nxdn_trunk_calls(t,calls,4) == 1 && !calls[0].in_transmission,"TX_REL ends the transmission, not the call");
  clear_events();
  nxdn_trunk_tick(t,5 * S);
  e = last(NXDN_TRUNK_CALL_END);
  CHECK(e != NULL && e->end_reason == NXDN_TRUNK_END_TIMEOUT && e->call_id == id,"no grant and no frame for 3 s: END timeout");
  delete_nxdn_trunk(t);
}

// A grant by frequency (DFA), on 6.5.36's base and step, and on a system's own
static void dfa(void){
  printf("directly assigned frequencies\n");
  struct nxdn_trunk *t = make(NULL);
  struct nxdn_msg s = site_info(true,2,1,local_location(85,1));
  nxdn_trunk_control(t,&s,0);
  CHECK(nxdn_trunk_access(t) && nxdn_trunk_access(t)->dfa,"DFA site");
  struct nxdn_msg g = vgrant(1,300,true,40006);
  nxdn_trunk_control(t,&g,10 * MS);
  struct nxdn_trunk_event const *e = last(NXDN_TRUNK_CALL_START);
  CHECK(e != NULL && e->freq_hz == 150007500 && (e->flags & NXDN_TRUNK_F_FOLLOW) && e->chan.dfa,"1-A 6.5.45's example: 150.0075 MHz, followed");
  CHECK(e != NULL && strstr(e->text,"150.007500 MHz") != NULL,"text: %s",e ? e->text : "");
  delete_nxdn_trunk(t);

  struct nxdn_trunk_config c;
  memset(&c,0,sizeof c);
  c.ran = -1;
  c.dfa_base_hz = 450000000;
  c.dfa_step_hz = 6250;
  t = make(&c);
  s = site_info(true,0,7,local_location(85,1)); // the system's own step and base
  nxdn_trunk_control(t,&s,0);
  g = vgrant(1,300,true,100);
  nxdn_trunk_control(t,&g,10 * MS);
  e = last(NXDN_TRUNK_CALL_START);
  CHECK(e != NULL && e->freq_hz == 450625000,"the system's own base and step from the configuration: %llu",e ? (unsigned long long)e->freq_hz : 0ULL);
  delete_nxdn_trunk(t);
}

// Grants that cannot be placed
static void unplaced(void){
  printf("grants that cannot be placed\n");
  struct nxdn_trunk *t = make(NULL);
  struct nxdn_msg g = vgrant(4660,200,false,677);
  g.channel.valid = false; // as the parser leaves it with no SITE_INFO read
  nxdn_trunk_control(t,&g,0);
  CHECK(count(NXDN_TRUNK_CALL_START) == 0 && count(NXDN_TRUNK_OTHER) == 1 && strstr(last(NXDN_TRUNK_OTHER)->text,"no SITE_INFO") != NULL,
	"a grant before SITE_INFO: logged, no call");
  site(t,10 * MS);
  g = vgrant(4660,201,false,999);
  nxdn_trunk_control(t,&g,20 * MS);
  struct nxdn_trunk_event const *e = last(NXDN_TRUNK_CALL_START);
  CHECK(e != NULL && !(e->flags & NXDN_TRUNK_F_FOLLOW) && e->why_not == NXDN_TRUNK_NOT_CHANNEL && strstr(e->text,"chan 999") != NULL,
	"channel 999 not in the table: logged with its call, not followed (%s)",e ? e->text : "");
  delete_nxdn_trunk(t);

  struct nxdn_trunk_config c;
  memset(&c,0,sizeof c);
  c.ran = -1;
  c.base_hz = 450000000;
  c.step_hz = 12500;
  t = make(&c);
  site(t,0);
  g = vgrant(4660,201,false,999);
  nxdn_trunk_control(t,&g,20 * MS);
  e = last(NXDN_TRUNK_CALL_START);
  CHECK(e != NULL && e->freq_hz == 450000000ULL + 999 * 12500ULL && (e->flags & NXDN_TRUNK_F_FOLLOW),"or the configuration's rule");
  e = last(NXDN_TRUNK_CALL_START);
  g = vgrant(4660,202,false,677);
  nxdn_trunk_control(t,&g,30 * MS);
  CHECK(last(NXDN_TRUNK_CALL_START)->freq_hz == 851012500,"the table before the rule");
  delete_nxdn_trunk(t);
}

// A call whose header and grant were missed: voice first, identity from the SACCH, the grant later
static void missed_header(void){
  printf("missed headers\n");
  struct nxdn_trunk *t = make(NULL);
  site(t,0);
  int64_t now = 100 * MS;
  CHECK(voice(t,851012500,now - 40 * MS) == NXDN_TRUNK_VOICE_NONE,"one frame of voice with no call: may be noise, not heard");
  CHECK(voice(t,851012500,now) == NXDN_TRUNK_VOICE_CLEAR,"the next: a call, clear, as the rule has it");
  struct nxdn_trunk_event const *e = last(NXDN_TRUNK_CALL_START);
  CHECK(e != NULL && (e->flags & NXDN_TRUNK_F_TRAFFIC) && (e->flags & NXDN_TRUNK_F_FOLLOW) && e->destination == 0,"START from the traffic channel");
  uint32_t const id = e ? e->call_id : 0;
  for(int i=1; i < 3; i++)
    voice(t,851012500,now + 40 * i * MS);
  struct nxdn_msg v = vcall_msg(4660,200,0,0);
  clear_events();
  CHECK(frame(t,851012500,NXDN_KIND_SACCH_SUPERFRAME,true,&v,NULL,now + 120 * MS) == NXDN_TRUNK_VOICE_CLEAR,"SACCH VCALL: clear");
  CHECK(nxdn_trunk_label(t)->destination == 200 && nxdn_trunk_label(t)->source == 4660,"identity from the SACCH");
  CHECK(count(NXDN_TRUNK_CALL_TALKER) == 1,"TALKER");
  struct nxdn_msg g = vgrant(4660,200,false,677);
  clear_events();
  nxdn_trunk_control(t,&g,now + 200 * MS);
  struct nxdn_trunk_call calls[4];
  CHECK(count(NXDN_TRUNK_CALL_START) == 0 && nxdn_trunk_calls(t,calls,4) == 1 && calls[0].id == id && calls[0].chan.valid,
	"the grant names the call already heard: one call");
  delete_nxdn_trunk(t);

  // an encrypted transmission whose header was missed: clear until the SACCH's VCALL, encrypted from it
  t = make(NULL);
  site(t,0);
  g = vgrant(4660,200,false,677);
  nxdn_trunk_control(t,&g,0);
  CHECK(voice(t,851012500,40 * MS) == NXDN_TRUNK_VOICE_CLEAR,"late entry, nothing said yet: clear");
  struct nxdn_msg a = vcall_msg(4660,200,NXDN_CIPHER_AES,9);
  CHECK(frame(t,851012500,NXDN_KIND_SACCH_SUPERFRAME,true,&a,NULL,80 * MS) == NXDN_TRUNK_VOICE_ENCRYPTED,"the SACCH VCALL says AES: encrypted from its frame");
  CHECK(nxdn_trunk_label(t)->cipher == NXDN_CIPHER_AES && nxdn_trunk_label(t)->key_id == 9,"cipher and key in the label");
  CHECK(voice(t,851012500,120 * MS) == NXDN_TRUNK_VOICE_ENCRYPTED,"and after it");
  delete_nxdn_trunk(t);
}

// Encrypted calls: let go, remembered against the repeated grant, a new talker looked at afresh
static void encrypted(void){
  printf("encrypted calls\n");
  struct nxdn_trunk *t = make(NULL);
  site(t,0);
  struct nxdn_msg g = vgrant(4660,200,false,677);
  nxdn_trunk_control(t,&g,0);
  CHECK(last(NXDN_TRUNK_CALL_START) && (last(NXDN_TRUNK_CALL_START)->flags & NXDN_TRUNK_F_FOLLOW),"every wanted call is followed: no grant says encrypted");
  struct nxdn_msg v = vcall_msg(4660,200,NXDN_CIPHER_DES,3);
  clear_events();
  CHECK(header(t,851012500,&v,100 * MS) == NXDN_TRUNK_VOICE_ENCRYPTED,"header VCALL DES: encrypted");
  struct nxdn_trunk_event const *e = last(NXDN_TRUNK_CALL_UPDATE);
  CHECK(e != NULL && !(e->flags & NXDN_TRUNK_F_FOLLOW) && e->why_not == NXDN_TRUNK_NOT_ENCRYPTED && (e->flags & NXDN_TRUNK_F_ENCRYPTED),
	"CALL_UPDATE: let go");
  uint32_t const id = e ? e->call_id : 0;
  // the channel is let go; the control channel goes on repeating the grant
  for(int i=1; i <= 4; i++){
    clear_events();
    nxdn_trunk_control(t,&g,i * 500 * MS);
    e = last(NXDN_TRUNK_CALL_UPDATE);
    CHECK(e && e->call_id == id && !(e->flags & NXDN_TRUNK_F_FOLLOW),"repeated grant %d: still not followed",i);
  }
  clear_events();
  nxdn_trunk_tick(t,5100 * MS); // 3 s after the last grant: the call ends
  CHECK(last(NXDN_TRUNK_CALL_END) != NULL,"the call times out");
  nxdn_trunk_control(t,&g,6 * S); // its grant again, within the memory
  e = last(NXDN_TRUNK_CALL_START);
  CHECK(e != NULL && e->call_id != id && !(e->flags & NXDN_TRUNK_F_FOLLOW) && (e->flags & NXDN_TRUNK_F_REMEMBERED),
	"the same grant moments later: remembered, not followed (%s)",e ? e->text : "");
  struct nxdn_msg g1 = vgrant(1234,200,false,677);
  clear_events();
  nxdn_trunk_control(t,&g1,6050 * MS);
  e = last(NXDN_TRUNK_CALL_UPDATE);
  CHECK(e != NULL && (e->flags & NXDN_TRUNK_F_FOLLOW),"a grant naming another source for it: looked at afresh, followed (%s)",e ? e->text : "");
  nxdn_trunk_control(t,&g,6060 * MS);
  struct nxdn_msg g2 = vgrant(4660,200,false,678);
  clear_events();
  nxdn_trunk_control(t,&g2,6100 * MS);
  e = last(NXDN_TRUNK_CALL_UPDATE);
  CHECK(e != NULL && (e->flags & NXDN_TRUNK_F_MOVED) && (e->flags & NXDN_TRUNK_F_FOLLOW) && !(e->flags & NXDN_TRUNK_F_REMEMBERED),
	"moved to another channel: looked at afresh, followed (%s)",e ? e->text : "");
  clear_events();
  nxdn_trunk_tick(t,20 * S);
  nxdn_trunk_control(t,&g,21 * S);
  e = last(NXDN_TRUNK_CALL_START);
  CHECK(e != NULL && (e->flags & NXDN_TRUNK_F_FOLLOW),"the memory lapses %d s after the last grant",(int)(NXDN_TRUNK_ENCRYPTED_MEMORY / S));
  delete_nxdn_trunk(t);

  // follow_encrypted: followed, still labelled encrypted
  struct nxdn_trunk_config c;
  memset(&c,0,sizeof c);
  c.ran = -1;
  c.follow_encrypted = true;
  t = make(&c);
  site(t,0);
  nxdn_trunk_control(t,&g,0);
  CHECK(header(t,851012500,&v,100 * MS) == NXDN_TRUNK_VOICE_ENCRYPTED,"follow_encrypted: voice still not decoded");
  struct nxdn_trunk_call calls[2];
  CHECK(nxdn_trunk_calls(t,calls,2) == 1 && calls[0].followed,"follow_encrypted: followed");
  delete_nxdn_trunk(t);

  // the last word wins, both ways, within one transmission; VCALL_IV says encrypted; key 0 says nothing
  t = make(NULL);
  site(t,0);
  nxdn_trunk_control(t,&g,0);
  struct nxdn_msg clear = vcall_msg(4660,200,0,0);
  struct nxdn_msg aes0 = vcall_msg(4660,200,NXDN_CIPHER_AES,0);
  header(t,851012500,&clear,40 * MS);
  CHECK(frame(t,851012500,NXDN_KIND_SACCH_SUPERFRAME,true,&aes0,NULL,80 * MS) == NXDN_TRUNK_VOICE_ENCRYPTED,"AES with key 0: encrypted");
  CHECK(frame(t,851012500,NXDN_KIND_SACCH_SUPERFRAME,true,&clear,NULL,120 * MS) == NXDN_TRUNK_VOICE_CLEAR,"then a clear VCALL: clear again");
  struct nxdn_msg iv = simple(NXDN_MSG_VCALL_IV,4660,200);
  iv.has_iv = true;
  CHECK(frame(t,851012500,NXDN_KIND_SACCH_SINGLE,false,&clear,&iv,160 * MS) == NXDN_TRUNK_VOICE_ENCRYPTED,"VCALL_IV: encrypted");
  delete_nxdn_trunk(t);
}

// Where transmissions begin and end, and the encryption with them
static void transmissions(void){
  printf("transmissions\n");
  struct nxdn_trunk *t = make(NULL);
  site(t,0);
  struct nxdn_msg g = vgrant(4660,200,false,677);
  struct nxdn_msg enc = vcall_msg(4660,200,NXDN_CIPHER_AES,1);
  struct nxdn_trunk_config c;
  memset(&c,0,sizeof c);
  c.ran = -1;
  c.follow_encrypted = true; // keep the channel to watch what follows
  delete_nxdn_trunk(t);
  t = make(&c);
  site(t,0);
  nxdn_trunk_control(t,&g,0);
  int64_t now = 40 * MS;
  header(t,851012500,&enc,now);
  CHECK(voice(t,851012500,now += 40 * MS) == NXDN_TRUNK_VOICE_ENCRYPTED,"encrypted transmission");
  struct nxdn_msg rel = simple(NXDN_MSG_TX_REL,4660,200);
  frame(t,851012500,NXDN_KIND_SACCH_SINGLE,false,&rel,&rel,now += 40 * MS);
  CHECK(voice(t,851012500,now += 200 * MS) == NXDN_TRUNK_VOICE_CLEAR,"after TX_REL the next transmission starts clear");
  // intermittent operation at 9600 bps (1-B 4.1.2.1): idle frames alternate with the voice frames
  header(t,851012500,&enc,now += 40 * MS);
  bool still = true;
  for(int i=0; i < 8; i++){
    CHECK(frame(t,851012500,NXDN_KIND_SACCH_IDLE,false,NULL,NULL,now += 40 * MS) == NXDN_TRUNK_VOICE_ENCRYPTED,"an idle frame is labelled with its transmission");
    still = still && voice(t,851012500,now += 40 * MS) == NXDN_TRUNK_VOICE_ENCRYPTED;
  }
  CHECK(still,"idle frames end no transmission: the voice between them stays encrypted");
  // late entry: a VCALL completed by an idle frame's SACCH quarter labels the voice after it
  nxdn_trunk_signal_lost(t,851012500,now += 40 * MS);
  CHECK(voice(t,851012500,now += 40 * MS) == NXDN_TRUNK_VOICE_CLEAR,"late entry starts clear");
  frame(t,851012500,NXDN_KIND_SACCH_IDLE,false,&enc,NULL,now += 40 * MS);
  CHECK(voice(t,851012500,now += 40 * MS) == NXDN_TRUNK_VOICE_ENCRYPTED,"a VCALL from idle frames' SACCH says encrypted");
  struct nxdn_msg clr = vcall_msg(4660,200,NXDN_CIPHER_NONE,0);
  frame(t,851012500,NXDN_KIND_SACCH_IDLE,false,&clr,NULL,now += 40 * MS);
  CHECK(voice(t,851012500,now += 40 * MS) == NXDN_TRUNK_VOICE_CLEAR,"and the last word wins there too");
  header(t,851012500,&enc,now += 40 * MS);
  nxdn_trunk_signal_lost(t,851012500,now += 40 * MS);
  CHECK(voice(t,851012500,now += 40 * MS) == NXDN_TRUNK_VOICE_CLEAR,"and the loss of the frame lock");
  header(t,851012500,&enc,now += 40 * MS);
  voice(t,851012500,now += 40 * MS);
  frame_number += 3; // three frames lost: the same transmission
  CHECK(voice(t,851012500,now += 160 * MS) == NXDN_TRUNK_VOICE_ENCRYPTED,"three frames missing: still the same transmission");
  frame_number += 8; // eight lost
  CHECK(voice(t,851012500,now += 360 * MS) == NXDN_TRUNK_VOICE_CLEAR,"more than five missing: another");
  header(t,851012500,&enc,now += 40 * MS);
  CHECK(voice(t,851012500,now += NXDN_TRUNK_TX_GAP + 10 * MS) == NXDN_TRUNK_VOICE_CLEAR,"no frame for a second: another");
  // a header always begins a transmission
  header(t,851012500,&enc,now += 40 * MS);
  struct nxdn_msg clear = vcall_msg(4660,200,0,0);
  CHECK(header(t,851012500,&clear,now += 40 * MS) == NXDN_TRUNK_VOICE_CLEAR,"a header begins afresh");
  delete_nxdn_trunk(t);
}

// Who is talking: the VCALL beats the grant; another talker begins a transmission
static void identity(void){
  printf("identity\n");
  struct nxdn_trunk *t = make(NULL);
  site(t,0);
  struct nxdn_msg g = vgrant(4660,200,false,677);
  nxdn_trunk_control(t,&g,0);
  struct nxdn_msg v = vcall_msg(1234,200,0,0);
  clear_events();
  header(t,851012500,&v,40 * MS);
  struct nxdn_trunk_event const *e = last(NXDN_TRUNK_CALL_TALKER);
  CHECK(e != NULL && e->source == 1234 && e->prev_source == 4660,"the VCALL's source replaces the grant's");
  nxdn_trunk_control(t,&g,500 * MS);
  CHECK(nxdn_trunk_label(t)->source == 1234,"label");
  struct nxdn_trunk_call calls[2];
  nxdn_trunk_calls(t,calls,2);
  CHECK(calls[0].source == 1234 && calls[0].grant_source == 4660,"a repeated grant does not put the grant's source back");
  voice(t,851012500,520 * MS);
  CHECK(nxdn_trunk_label(t)->source == 1234,"voice labelled with the talker");
  // another talker mid-transmission (header missed): a transmission of its own, looked at afresh
  struct nxdn_msg enc = vcall_msg(1234,200,NXDN_CIPHER_SCRAMBLE,1);
  frame(t,851012500,NXDN_KIND_SACCH_SUPERFRAME,true,&enc,NULL,560 * MS);
  CHECK(nxdn_trunk_label(t)->decision == NXDN_TRUNK_VOICE_ENCRYPTED,"scramble is encrypted");
  struct nxdn_msg other = simple(NXDN_MSG_VCALL,777,200);
  clear_events();
  CHECK(frame(t,851012500,NXDN_KIND_SACCH_SUPERFRAME,true,&other,NULL,600 * MS) == NXDN_TRUNK_VOICE_CLEAR,
	"another talker's VCALL without a cipher field... begins a new transmission: clear");
  e = last(NXDN_TRUNK_CALL_TALKER);
  CHECK(e != NULL && (e->flags & NXDN_TRUNK_F_NEW_TALKER) && e->source == 777,"TALKER with F_NEW_TALKER");
  // a VCALL naming another group on the channel: another call
  struct nxdn_msg tg = vcall_msg(5,999,0,0);
  clear_events();
  header(t,851012500,&tg,700 * MS);
  CHECK(last(NXDN_TRUNK_CALL_END) && last(NXDN_TRUNK_CALL_END)->end_reason == NXDN_TRUNK_END_VCALL && last(NXDN_TRUNK_CALL_START)
	&& last(NXDN_TRUNK_CALL_START)->destination == 999,"a VCALL for another group ends the call: END vcall, START");
  delete_nxdn_trunk(t);
}

// A part of a Kenwood talker alias, as the SACCH gives it
static struct nxdn_msg alias_part(char const *text,bool with_sum,int k){
  uint8_t all[16] = {0};
  unsigned sum = 0;
  for(size_t i=0; i < strlen(text) && i < 14; i++){
    all[i] = (uint8_t)text[i];
    sum += all[i];
  }
  if(with_sum){
    all[14] = (uint8_t)(sum >> 8);
    all[15] = (uint8_t)sum;
  }
  uint8_t o[9] = { 0x3F, 0x68, 0x82, 0x04, (uint8_t)(((k + 1) << 4) | 4) };
  memcpy(o + 5,all + 4 * k,4);
  struct nxdn_msg m;
  nxdn_msg_parse(&m,o,9,NXDN_RF_TRAFFIC,NXDN_CARRIER_SACCH,NULL);
  return m;
}

// Talker aliases: parts before the talker is known, once per radio, other talkers, a talker back,
// the same radio in a new call
static void aliases(void){
  printf("talker aliases\n");
  struct nxdn_trunk *t = make(NULL);
  site(t,0);
  uint64_t const hz = 851012500;
  int64_t now = 0;
  struct nxdn_msg p[4], q[4];
  for(int k=0; k < 4; k++){
    p[k] = alias_part("MEDIC 4",true,k);
    q[k] = alias_part("E12",false,k);
  }
  // late entry: the parts come before a VCALL names the talker, and wait for it
  clear_events();
  for(int k=0; k < 4; k++)
    frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&p[k],NULL,now += 40 * MS);
  CHECK(count(NXDN_TRUNK_CALL_ALIAS) == 0,"no alias before the talker is known");
  struct nxdn_msg v = vcall_msg(4660,200,0,0);
  frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&v,NULL,now += 40 * MS);
  struct nxdn_trunk_event const *e = last(NXDN_TRUNK_CALL_TALKER);
  CHECK(e != NULL && e->source == 4660 && strcmp(e->alias,"MEDIC 4") == 0 && (e->flags & NXDN_TRUNK_F_ALIAS_VERIFIED)
	&& strstr(e->text,"alias \"MEDIC 4\"") != NULL,"the waiting parts become the talker's alias, in the TALKER event: %s",
	e != NULL ? e->text : "none");
  CHECK(count(NXDN_TRUNK_CALL_ALIAS) == 0,"and no CALL_ALIAS beside it");
  struct nxdn_trunk_call calls[NXDN_TRUNK_MAX_CALLS];
  int n = nxdn_trunk_calls(t,calls,NXDN_TRUNK_MAX_CALLS);
  CHECK(n == 1 && strcmp(calls[0].alias,"MEDIC 4") == 0 && calls[0].alias_verified,"the call's alias");
  clear_events();
  for(int k=0; k < 4; k++)
    frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&p[k],NULL,now += 40 * MS);
  CHECK(nevents == 0,"the same alias again: nothing (%d events)",nevents);
  // another talker: no alias, until its own four come in one transmission (no sum)
  struct nxdn_msg rel = simple(NXDN_MSG_TX_REL,4660,200);
  frame(t,hz,NXDN_KIND_SACCH_SINGLE,false,&rel,&rel,now += 40 * MS);
  struct nxdn_msg h = vcall_msg(5000,200,0,0);
  clear_events();
  header(t,hz,&h,now += 200 * MS);
  e = last(NXDN_TRUNK_CALL_TALKER);
  CHECK(e != NULL && e->source == 5000 && e->alias[0] == '\0' && strstr(e->text,"alias") == NULL,"another talker: no alias");
  frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&q[0],NULL,now += 40 * MS);
  frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&q[1],NULL,now += 40 * MS);
  rel = simple(NXDN_MSG_TX_REL,5000,200);
  frame(t,hz,NXDN_KIND_SACCH_SINGLE,false,&rel,&rel,now += 40 * MS);
  header(t,hz,&h,now += 200 * MS);
  clear_events();
  frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&q[2],NULL,now += 40 * MS);
  frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&q[3],NULL,now += 40 * MS);
  CHECK(count(NXDN_TRUNK_CALL_ALIAS) == 0,"without a sum, parts of two transmissions are not one alias");
  frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&q[0],NULL,now += 40 * MS);
  frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&q[1],NULL,now += 40 * MS);
  e = last(NXDN_TRUNK_CALL_ALIAS);
  CHECK(e != NULL && e->source == 5000 && strcmp(e->alias,"E12") == 0 && !(e->flags & NXDN_TRUNK_F_ALIAS_VERIFIED)
	&& strstr(e->text,"(no sum)") != NULL,"all four in one: CALL_ALIAS %s",e != NULL ? e->text : "none");
  // the first talker back: its alias is known at once
  frame(t,hz,NXDN_KIND_SACCH_SINGLE,false,&rel,&rel,now += 40 * MS);
  clear_events();
  header(t,hz,&v,now += 200 * MS);
  e = last(NXDN_TRUNK_CALL_TALKER);
  CHECK(e != NULL && e->source == 4660 && strcmp(e->alias,"MEDIC 4") == 0 && count(NXDN_TRUNK_CALL_ALIAS) == 0,
	"a talker back: its alias, in the TALKER event");
  // the same radio, a new call on another channel granted by its source: CALL_ALIAS on the first frame
  struct nxdn_msg disc = simple(NXDN_MSG_DISC,4660,200);
  frame(t,hz,NXDN_KIND_SACCH_SINGLE,false,&disc,&disc,now += 40 * MS);
  struct nxdn_msg g = vgrant(4660,300,false,678);
  nxdn_trunk_control(t,&g,now += 100 * MS);
  e = last(NXDN_TRUNK_CALL_START);
  CHECK(e != NULL && e->destination == 300 && e->alias[0] == '\0',"START from the grant: no alias yet");
  clear_events();
  struct nxdn_msg v2 = vcall_msg(4660,300,0,0);
  header(t,851512500,&v2,now += 40 * MS);
  int said = 0;
  for(int i=0; i < nevents; i++)
    said += events[i].destination == 300 && strcmp(events[i].alias,"MEDIC 4") == 0;
  CHECK(said == 1 && count(NXDN_TRUNK_CALL_TALKER) == 0,
	"the grant named the talker: the first frame's one event carries the alias known for it (%d)",said);
  // and when nothing else changes, CALL_ALIAS says it
  rel = simple(NXDN_MSG_TX_REL,4660,300);
  frame(t,851512500,NXDN_KIND_SACCH_SINGLE,false,&rel,&rel,now += 40 * MS);
  struct nxdn_msg x[4];
  for(int k=0; k < 4; k++)
    x[k] = alias_part("ENGINE 9",true,k);
  header(t,851512500,&v2,now += 200 * MS);
  clear_events();
  for(int k=0; k < 4; k++)
    frame(t,851512500,NXDN_KIND_SACCH_SUPERFRAME,true,&x[k],NULL,now += 40 * MS);
  e = last(NXDN_TRUNK_CALL_ALIAS);
  CHECK(nevents == 1 && e != NULL && strcmp(e->alias,"ENGINE 9") == 0,"a changed alias alone: one CALL_ALIAS (%d events)",nevents);
  // parts with a sum add up across transmissions and calls
  struct nxdn_msg r[4];
  for(int k=0; k < 4; k++)
    r[k] = alias_part("TRUCK 22",true,k);
  frame(t,851512500,NXDN_KIND_SACCH_SINGLE,false,&rel,&rel,now += 40 * MS);
  clear_events();
  header(t,851512500,&v2,now += 200 * MS);
  CHECK(count(NXDN_TRUNK_CALL_ALIAS) == 0,"the same talker's next transmission: its alias is not said again");
  clear_events();
  frame(t,851512500,NXDN_KIND_SACCH_SUPERFRAME,true,&r[0],NULL,now += 40 * MS);
  frame(t,851512500,NXDN_KIND_SACCH_SUPERFRAME,true,&r[1],NULL,now += 40 * MS);
  disc = simple(NXDN_MSG_DISC,4660,300);
  frame(t,851512500,NXDN_KIND_SACCH_SINGLE,false,&disc,&disc,now += 40 * MS);
  header(t,hz,&v,now += 200 * MS);
  frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&r[2],NULL,now += 40 * MS);
  frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&r[3],NULL,now += 40 * MS);
  e = last(NXDN_TRUNK_CALL_ALIAS);
  CHECK(e != NULL && strcmp(e->alias,"TRUCK 22") == 0 && (e->flags & NXDN_TRUNK_F_ALIAS_VERIFIED),
	"with a sum, two parts in one call and two in the next make the new alias");
  // parts no VCALL ever claims are dropped at the transmission's end
  rel = simple(NXDN_MSG_TX_REL,4660,200);
  frame(t,hz,NXDN_KIND_SACCH_SINGLE,false,&rel,&rel,now += 40 * MS);
  disc = simple(NXDN_MSG_DISC,4660,200);
  frame(t,hz,NXDN_KIND_SACCH_SINGLE,false,&disc,&disc,now += 40 * MS);
  struct nxdn_msg u[4];
  for(int k=0; k < 4; k++)
    u[k] = alias_part("NOBODY",true,k);
  clear_events();
  for(int k=0; k < 4; k++)
    frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&u[k],NULL,now += 40 * MS);
  nxdn_trunk_signal_lost(t,hz,now += 40 * MS);
  struct nxdn_msg w = vcall_msg(6000,200,0,0);
  frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&w,NULL,now += 40 * MS);
  bool nobody = false;
  for(int i=0; i < nevents; i++)
    nobody = nobody || strstr(events[i].alias,"NOBODY") != NULL;
  CHECK(!nobody,"parts of a transmission whose talker never came are not given to the next one's");
  delete_nxdn_trunk(t);
}

// Ends: DISC, another grant for the channel; moves
static void ends_and_moves(void){
  printf("ends and moves\n");
  struct nxdn_trunk *t = make(NULL);
  site(t,0);
  struct nxdn_msg g = vgrant(4660,200,false,677);
  nxdn_trunk_control(t,&g,0);
  struct nxdn_msg disc = simple(NXDN_MSG_DISC,4660,200);
  clear_events();
  frame(t,851012500,NXDN_KIND_SACCH_SINGLE,false,&disc,&disc,40 * MS);
  CHECK(last(NXDN_TRUNK_CALL_END) && last(NXDN_TRUNK_CALL_END)->end_reason == NXDN_TRUNK_END_DISC,"DISC on the traffic channel");
  nxdn_trunk_control(t,&g,100 * MS);
  disc.rf = NXDN_RF_CONTROL;
  clear_events();
  nxdn_trunk_control(t,&disc,200 * MS);
  CHECK(last(NXDN_TRUNK_CALL_END) && last(NXDN_TRUNK_CALL_END)->end_reason == NXDN_TRUNK_END_DISC,"DISC on the control channel naming the call");
  nxdn_trunk_control(t,&g,300 * MS);
  struct nxdn_msg g2 = vgrant(55,201,false,677);
  clear_events();
  nxdn_trunk_control(t,&g2,400 * MS);
  CHECK(last(NXDN_TRUNK_CALL_END) && last(NXDN_TRUNK_CALL_END)->end_reason == NXDN_TRUNK_END_NEW_CALL && last(NXDN_TRUNK_CALL_START)
	&& last(NXDN_TRUNK_CALL_START)->destination == 201,"a grant for another call on the channel: END new call, START");
  uint32_t const id = last(NXDN_TRUNK_CALL_START)->call_id;
  // granted again on another channel within the move window: one call
  struct nxdn_msg g3 = vgrant(55,201,false,678);
  clear_events();
  nxdn_trunk_control(t,&g3,900 * MS);
  struct nxdn_trunk_event const *e = last(NXDN_TRUNK_CALL_UPDATE);
  CHECK(count(NXDN_TRUNK_CALL_START) == 0 && e != NULL && (e->flags & NXDN_TRUNK_F_MOVED) && e->call_id == id && e->freq_hz == 851512500,
	"moved to channel 678: the same call");
  struct nxdn_trunk_call calls[4];
  CHECK(nxdn_trunk_calls(t,calls,4) == 1,"and only one");
  // beyond the window: another call (the first is still there until it times out)
  clear_events();
  nxdn_trunk_control(t,&g2,900 * MS + NXDN_TRUNK_MOVE_WINDOW + 100 * MS);
  e = last(NXDN_TRUNK_CALL_START);
  CHECK(e != NULL && e->call_id != id && e->freq_hz == 851012500,"granted elsewhere after the window: another call");
  delete_nxdn_trunk(t);
}

// What moves a call to another channel, and what doesn't: only a grant changed before anything was heard. After
// sdrtrunk (GPL-3, Copyright Dennis Sheirer), NXDNTrafficChannelManager.java and its tests
static void moves(void){
  printf("moves\n");
  struct nxdn_trunk *t = make(NULL);
  site(t,0);
  struct nxdn_msg const a = vgrant(55,201,false,677);
  struct nxdn_msg b = vgrant(55,201,false,678);
  nxdn_trunk_control(t,&a,0);
  // a duplicate assignment tells latecomers of a call: it moves none
  b.type = NXDN_MSG_VCALL_ASSGN_DUP;
  clear_events();
  nxdn_trunk_control(t,&b,200 * MS);
  struct nxdn_trunk_call calls[4];
  CHECK(count(NXDN_TRUNK_CALL_START) == 1 && last(NXDN_TRUNK_CALL_UPDATE) == NULL && nxdn_trunk_calls(t,calls,4) == 2,
	"a duplicate assignment on another channel: a call of its own, the first stays");
  nxdn_trunk_tick(t,20 * S);
  // nor does another radio's grant
  nxdn_trunk_control(t,&a,30 * S);
  struct nxdn_msg const other = vgrant(56,201,false,678);
  clear_events();
  nxdn_trunk_control(t,&other,30 * S + 200 * MS);
  CHECK(count(NXDN_TRUNK_CALL_START) == 1 && nxdn_trunk_calls(t,calls,4) == 2,"another radio's grant for the group: another call");
  nxdn_trunk_tick(t,50 * S);
  // nor one for a call that has been granted for some time
  b.type = NXDN_MSG_VCALL_ASSGN;
  for(int i=0; i <= 8; i++)
    nxdn_trunk_control(t,&a,60 * S + i * 250 * MS);
  clear_events();
  nxdn_trunk_control(t,&b,62 * S + 200 * MS);
  CHECK(count(NXDN_TRUNK_CALL_START) == 1 && nxdn_trunk_calls(t,calls,4) == 2,"a call granted for 2 s, then on another channel: another call");
  nxdn_trunk_tick(t,80 * S);
  // One talkgroup on two channels at once, both heard and both granted again and again: two calls, each on its own
  nxdn_trunk_control(t,&a,90 * S);
  struct nxdn_msg const va = vcall_msg(55,201,NXDN_CIPHER_NONE,0),vb = vcall_msg(55,201,NXDN_CIPHER_NONE,0);
  header(t,851012500,&va,90 * S + 100 * MS);
  nxdn_trunk_control(t,&b,90 * S + 200 * MS);
  header(t,851512500,&vb,90 * S + 300 * MS);
  clear_events();
  for(int i=2; i <= 20; i++){
    int64_t const now = 90 * S + i * 250 * MS;
    nxdn_trunk_control(t,i % 2 ? &a : &b,now);
    frame(t,851012500,NXDN_KIND_SACCH_SUPERFRAME,true,NULL,NULL,now + 40 * MS);
    frame(t,851512500,NXDN_KIND_SACCH_SUPERFRAME,true,NULL,NULL,now + 80 * MS);
  }
  bool moved = false;
  for(int i=0; i < nevents; i++)
    moved |= (events[i].flags & NXDN_TRUNK_F_MOVED) != 0;
  CHECK(!moved && count(NXDN_TRUNK_CALL_START) == 0 && count(NXDN_TRUNK_CALL_END) == 0 && nxdn_trunk_calls(t,calls,4) == 2,
	"one talkgroup on two channels, both heard: two calls, neither moved (%d starts, %d ends)",count(NXDN_TRUNK_CALL_START),count(NXDN_TRUNK_CALL_END));
  delete_nxdn_trunk(t);
}

// A conversation: the control channel goes on repeating the grant, or a duplicate of it, naming the radio that began
// it, while the traffic channel carries each talker and repeats TX_REL between them. From sdrtrunk's tests,
// after a 4800 bps site in Australia (its issue 2989)
static void conversation(void){
  printf("conversation\n");
  struct nxdn_trunk_config c;
  memset(&c,0,sizeof c);
  c.ran = -1;
  c.follow_encrypted = true;
  struct nxdn_trunk *t = make(&c);
  site(t,0);
  struct nxdn_msg const g = vgrant(1143,102,false,677);
  struct nxdn_msg dup = g;
  dup.type = NXDN_MSG_VCALL_ASSGN_DUP;
  struct nxdn_msg const v1 = vcall_msg(1143,102,NXDN_CIPHER_SCRAMBLE,3),v2 = vcall_msg(1596,102,NXDN_CIPHER_SCRAMBLE,3);
  struct nxdn_msg const rel1 = simple(NXDN_MSG_TX_REL,1143,102);
  clear_events();
  nxdn_trunk_control(t,&g,0);
  int64_t now = 100 * MS;
  header(t,851012500,&v1,now);
  for(; now <= 3000 * MS; now += 240 * MS){
    frame(t,851012500,NXDN_KIND_SACCH_SUPERFRAME,true,&v1,NULL,now);
    nxdn_trunk_control(t,&g,now + 80 * MS);
  }
  for(; now <= 9000 * MS; now += 240 * MS){ // hang time
    frame(t,851012500,NXDN_KIND_SACCH_SINGLE,false,&rel1,&rel1,now);
    nxdn_trunk_control(t,&dup,now + 80 * MS);
  }
  CHECK(count(NXDN_TRUNK_CALL_START) == 1 && count(NXDN_TRUNK_CALL_END) == 0 && count(NXDN_TRUNK_CALL_TALKER) == 0,
	"6 s of hang time, the grant and its duplicates repeated: still the one call");
  header(t,851012500,&v2,now);
  for(; now <= 12000 * MS; now += 240 * MS){
    frame(t,851012500,NXDN_KIND_SACCH_SUPERFRAME,true,&v2,NULL,now);
    nxdn_trunk_control(t,&g,now + 80 * MS);
  }
  struct nxdn_trunk_call calls[2];
  CHECK(count(NXDN_TRUNK_CALL_START) == 1 && count(NXDN_TRUNK_CALL_TALKER) == 1 && last(NXDN_TRUNK_CALL_TALKER)->source == 1596
	&& nxdn_trunk_calls(t,calls,2) == 1 && calls[0].source == 1596 && calls[0].encrypted,
	"1596 answers while the grant still names 1143: one change of talker, none back; still encrypted");
  delete_nxdn_trunk(t);
}

// What noise makes of a false frame lock: one frame that names nobody
static void lone_frames(void){
  printf("lone frames\n");
  struct nxdn_trunk *t = make(NULL);
  site(t,0);
  uint64_t const hz = 851012500;
  enum nxdn_kind const kinds[] = { NXDN_KIND_SACCH_SUPERFRAME, NXDN_KIND_SACCH_SINGLE, NXDN_KIND_SACCH_IDLE };
  struct nxdn_msg unknown;
  memset(&unknown,0,sizeof unknown);
  unknown.rf = NXDN_RF_TRAFFIC;
  clear_events();
  int64_t now = 0;
  for(int k=0; k < 6; k++){
    now += 600 * S;
    CHECK(frame(t,hz,kinds[k % 3],k % 3 == 0,k < 3 ? NULL : &unknown,NULL,now) == NXDN_TRUNK_VOICE_NONE,"a lone frame (%s): no voice",nxdn_kind_name(kinds[k % 3]));
    if(k % 2 == 0) // the lock lost, or just nothing more
      nxdn_trunk_signal_lost(t,hz,now + 400 * MS);
    nxdn_trunk_tick(t,now + 10 * S);
  }
  CHECK(count(NXDN_TRUNK_CALL_START) == 0 && count(NXDN_TRUNK_CALL_END) == 0,"and no call");
  // after the end of a call, too
  now += 600 * S;
  struct nxdn_msg const v = vcall_msg(4660,200,0,0),disc = simple(NXDN_MSG_DISC,4660,200);
  header(t,hz,&v,now);
  CHECK(count(NXDN_TRUNK_CALL_START) == 1 && last(NXDN_TRUNK_CALL_START)->destination == 200,"a header with its VCALL starts a call at once");
  frame(t,hz,NXDN_KIND_SACCH_SINGLE,false,&disc,&disc,now + 200 * MS);
  voice(t,hz,now + 240 * MS);
  nxdn_trunk_tick(t,now + 10 * S);
  CHECK(count(NXDN_TRUNK_CALL_START) == 1 && count(NXDN_TRUNK_CALL_END) == 1,"a frame after its DISC starts no other");
  // two in a row are a transmission, on whichever channel; one on each of two channels is not
  clear_events();
  now += 600 * S;
  voice(t,hz,now);
  voice(t,851512500,now + 40 * MS);
  CHECK(nevents == 0,"one frame on each of two channels: none");
  CHECK(voice(t,hz,now + 80 * MS) == NXDN_TRUNK_VOICE_CLEAR && count(NXDN_TRUNK_CALL_START) == 1,"the next on the first: a call");
  nxdn_trunk_signal_lost(t,851512500,now + 100 * MS);
  CHECK(voice(t,851512500,now + 120 * MS) == NXDN_TRUNK_VOICE_NONE,"on the second after its lock was lost: a first again");
  CHECK(voice(t,851512500,now + 160 * MS) == NXDN_TRUNK_VOICE_CLEAR && count(NXDN_TRUNK_CALL_START) == 2,"and its next: a call");
  // a gap inside a call costs nothing: the call is there
  nxdn_trunk_signal_lost(t,hz,now + 200 * MS);
  CHECK(voice(t,hz,now + 1000 * MS) == NXDN_TRUNK_VOICE_CLEAR,"the first frame after a gap in a call is heard");
  delete_nxdn_trunk(t);
}

static void policy(void){
  printf("policy\n");
  uint16_t const allow[] = { 200, 201 }, deny[] = { 201 };
  struct nxdn_trunk_config c;
  memset(&c,0,sizeof c);
  c.ran = -1;
  c.allow = allow;
  c.nallow = 2;
  c.deny = deny;
  c.ndeny = 1;
  c.ignore_private = true;
  c.max_calls = 1;
  struct nxdn_trunk *t = make(&c);
  site(t,0);
  struct nxdn_msg g = vgrant(1,202,false,677);
  nxdn_trunk_control(t,&g,0);
  CHECK(last(NXDN_TRUNK_CALL_START)->why_not == NXDN_TRUNK_NOT_GROUP,"not in the allow list");
  g = vgrant(1,201,false,678);
  nxdn_trunk_control(t,&g,0);
  CHECK(last(NXDN_TRUNK_CALL_START)->why_not == NXDN_TRUNK_NOT_GROUP,"in the deny list");
  g = vgrant(1,200,false,72);
  nxdn_trunk_control(t,&g,0);
  CHECK(last(NXDN_TRUNK_CALL_START)->why_not == NXDN_TRUNK_FOLLOWED,"allowed");
  delete_nxdn_trunk(t);

  memset(&c,0,sizeof c);
  c.ran = -1;
  c.ignore_private = true;
  c.max_calls = 1;
  t = make(&c);
  site(t,0);
  g = vgrant(1,200,false,677);
  g.call.call_type = NXDN_CALL_INDIVIDUAL;
  nxdn_trunk_control(t,&g,0);
  CHECK(last(NXDN_TRUNK_CALL_START)->why_not == NXDN_TRUNK_NOT_PRIVATE && last(NXDN_TRUNK_CALL_START)->call_type == NXDN_TRUNK_UNIT,"private ignored");
  g = vgrant(1,300,false,678);
  nxdn_trunk_control(t,&g,0);
  CHECK(last(NXDN_TRUNK_CALL_START)->why_not == NXDN_TRUNK_FOLLOWED,"first group call");
  g = vgrant(1,301,false,72);
  nxdn_trunk_control(t,&g,0);
  CHECK(last(NXDN_TRUNK_CALL_START)->why_not == NXDN_TRUNK_NOT_MAX_CALLS,"max_calls 1");
  g = vgrant(1,300,false,678);
  nxdn_trunk_control(t,&g,100 * MS);
  struct nxdn_trunk_call calls[4];
  int n = nxdn_trunk_calls(t,calls,4);
  bool kept = false;
  for(int i=0; i < n; i++)
    kept = kept || (calls[i].destination == 300 && calls[i].followed);
  CHECK(kept,"the call already followed keeps its channel");
  delete_nxdn_trunk(t);

  // data calls only with follow_data
  t = make(NULL);
  site(t,0);
  g = vgrant(1,300,false,677);
  g.type = NXDN_MSG_DCALL_ASSGN;
  nxdn_trunk_control(t,&g,0);
  CHECK(last(NXDN_TRUNK_CALL_START)->why_not == NXDN_TRUNK_NOT_DATA && last(NXDN_TRUNK_CALL_START)->call_type == NXDN_TRUNK_DATA,"data not followed");
  delete_nxdn_trunk(t);
  memset(&c,0,sizeof c);
  c.ran = -1;
  c.follow_data = true;
  t = make(&c);
  site(t,0);
  nxdn_trunk_control(t,&g,0);
  CHECK(last(NXDN_TRUNK_CALL_START)->why_not == NXDN_TRUNK_FOLLOWED,"follow_data");
  delete_nxdn_trunk(t);

  // full table
  t = make(NULL);
  struct nxdn_msg s = site_info(true,2,1,local_location(85,1));
  nxdn_trunk_control(t,&s,0);
  for(int i=0; i <= NXDN_TRUNK_MAX_CALLS; i++){
    g = vgrant(1,(uint16_t)(1000 + i),true,(uint16_t)(40000 + i));
    nxdn_trunk_control(t,&g,0);
  }
  struct nxdn_trunk_event const *e = last(NXDN_TRUNK_CALL_START);
  CHECK(e != NULL && e->why_not == NXDN_TRUNK_NOT_TABLE_FULL && e->call_id == 0,"table full: START with call 0");
  delete_nxdn_trunk(t);
}

static void site_and_control(void){
  printf("site and control\n");
  struct nxdn_trunk_config c;
  memset(&c,0,sizeof c);
  c.ran = 7;
  struct nxdn_trunk *t = make(&c);
  CHECK(nxdn_trunk_ran(t) == 7 && nxdn_trunk_access(t) == NULL,"configured RAN, access not known");
  struct nxdn_msg s = site_info(false,0,0,local_location(85,65));
  nxdn_trunk_control(t,&s,0);
  CHECK(nxdn_trunk_ran(t) == 7 && nxdn_trunk_site(t)->ran == 1,"the configured RAN stands; the site's is 65 mod 64 = 1");
  clear_events();
  nxdn_trunk_control(t,&s,100 * MS);
  CHECK(count(NXDN_TRUNK_SITE) == 0,"an unchanged SITE_INFO is not reported");
  struct nxdn_msg adj;
  memset(&adj,0,sizeof adj);
  adj.type = NXDN_MSG_ADJ_SITE_INFO;
  adj.nadjacent = 2;
  adj.adjacent[0] = (struct nxdn_adjacent){ local_location(85,2), 1, { .valid = true, .number = 677 } };
  adj.adjacent[1] = (struct nxdn_adjacent){ local_location(85,3), 2, { .valid = true, .number = 678 } };
  nxdn_trunk_control(t,&adj,200 * MS);
  CHECK(count(NXDN_TRUNK_SITE) == 2 && nxdn_trunk_site(t)->nadjacent == 2 && nxdn_trunk_site(t)->adjacent[1].control_hz == 851512500,"neighbours");
  clear_events();
  nxdn_trunk_tick(t,10 * S);
  CHECK(count(NXDN_TRUNK_CONTROL) == 0,"control still up at 10 s");
  nxdn_trunk_tick(t,16 * S);
  CHECK(last(NXDN_TRUNK_CONTROL) && (last(NXDN_TRUNK_CONTROL)->flags & NXDN_TRUNK_F_LOST),"control lost after 15 s");
  clear_events();
  nxdn_trunk_control(t,&s,17 * S);
  CHECK(last(NXDN_TRUNK_CONTROL) && !(last(NXDN_TRUNK_CONTROL)->flags & NXDN_TRUNK_F_LOST),"and acquired again");
  // a call on the control channel (composite control channel): its frames are traffic there
  voice(t,852262500,18 * S - 40 * MS);
  CHECK(voice(t,852262500,18 * S) == NXDN_TRUNK_VOICE_CLEAR,"a call on the composite control channel");
  // the control offset is seeded into granted channels
  nxdn_trunk_set_control(t,852262500,-312.5f);
  struct nxdn_msg g = vgrant(1,200,false,677);
  clear_events();
  nxdn_trunk_control(t,&g,18 * S);
  CHECK(last(NXDN_TRUNK_CALL_START) && (last(NXDN_TRUNK_CALL_START)->flags & NXDN_TRUNK_F_SEED) && last(NXDN_TRUNK_CALL_START)->seed_offset_hz == -312.5f,"seed");
  delete_nxdn_trunk(t);
}

static uint64_t rnd_state;
static uint32_t RND(void){
  rnd_state = rnd_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return (uint32_t)(rnd_state >> 33);
}
// Random messages and frames in any order: nothing breaks, every END follows a START, labels name live calls
static void random_sequences(int trials){
  printf("random sequences (%d)\n",trials);
  rnd_state = 12345;
  for(int trial=0; trial < trials; trial++){
    struct nxdn_trunk_config c;
    memset(&c,0,sizeof c);
    c.ran = -1;
    c.follow_encrypted = RND() & 1;
    c.max_calls = (int)(RND() % 4);
    struct nxdn_trunk *t = make(&c);
    int64_t now = 0;
    uint32_t started[4096] = {0};
    int nstarted = 0;
    bool ok = true;
    for(int step=0; step < 400; step++){
      now += (int64_t)(RND() % 400) * MS;
      uint64_t const hz = (RND() & 1) ? 851012500 : 851512500;
      uint16_t const tg = (uint16_t)(200 + RND() % 3), src = (uint16_t)(1 + RND() % 3);
      int const what = (int)(RND() % 10);
      int before = nevents;
      if(what == 0){
	struct nxdn_msg s = site_info(RND() & 1,2,1,local_location(85,1));
	nxdn_trunk_control(t,&s,now);
      } else if(what == 1){
	struct nxdn_msg g = vgrant(src,tg,RND() & 1,(RND() & 1) ? 677 : 678);
	if(RND() % 5 == 0)
	  g.channel.valid = false;
	nxdn_trunk_control(t,&g,now);
      } else if(what == 2){
	struct nxdn_msg v = vcall_msg(src,tg,(uint8_t)(RND() % 4),(uint8_t)RND());
	header(t,hz,&v,now);
      } else if(what == 3){
	struct nxdn_msg v = vcall_msg(src,tg,(uint8_t)(RND() % 4),(uint8_t)RND());
	frame(t,hz,NXDN_KIND_SACCH_SUPERFRAME,true,&v,NULL,now);
      } else if(what == 4){
	int const d = voice(t,hz,now);
	struct nxdn_trunk_label const *l = nxdn_trunk_label(t);
	struct nxdn_trunk_call calls[NXDN_TRUNK_MAX_CALLS];
	int const n = nxdn_trunk_calls(t,calls,NXDN_TRUNK_MAX_CALLS);
	bool live = false;
	for(int i=0; i < n; i++)
	  live = live || (calls[i].id == l->call_id && calls[i].freq_hz == hz);
	ok = ok && (d == NXDN_TRUNK_VOICE_NONE ? l->call_id == 0 : live) && (d == NXDN_TRUNK_VOICE_ENCRYPTED) == l->encrypted;
      } else if(what == 5){
	struct nxdn_msg m = simple((RND() & 1) ? NXDN_MSG_TX_REL : NXDN_MSG_DISC,src,tg);
	frame(t,hz,NXDN_KIND_SACCH_SINGLE,false,&m,NULL,now);
      } else if(what == 6)
	nxdn_trunk_signal_lost(t,hz,now);
      else if(what == 7)
	frame(t,hz,NXDN_KIND_SACCH_IDLE,false,NULL,NULL,now);
      else if(what == 8){
	// a part of one of a few aliases, some with a sum
	static char const *names[] = { "UNIT 1", "UNIT 2", "ENGINE 3" };
	struct nxdn_msg a = alias_part(names[RND() % 3],RND() & 1,(int)(RND() % 4));
	frame(t,hz,(RND() & 1) ? NXDN_KIND_SACCH_SUPERFRAME : NXDN_KIND_SACCH_IDLE,false,&a,NULL,now);
      } else
	nxdn_trunk_tick(t,now);
      for(int i=before; i < nevents; i++){
	struct nxdn_trunk_event const *e = &events[i];
	if(e->type == NXDN_TRUNK_CALL_START && e->call_id != 0 && nstarted < 4096)
	  started[nstarted++] = e->call_id;
	if(e->type == NXDN_TRUNK_CALL_START || e->type == NXDN_TRUNK_CALL_END || e->type == NXDN_TRUNK_CALL_UPDATE
	   || e->type == NXDN_TRUNK_CALL_TALKER || e->type == NXDN_TRUNK_CALL_ALIAS)
	  ok = ok && strlen(e->alias) < NXDN_ALIAS_TEXT && (e->alias[0] == '\0' || e->source != 0)
	    && (e->type != NXDN_TRUNK_CALL_ALIAS || e->alias[0] != '\0');
	if(e->type == NXDN_TRUNK_CALL_END || e->type == NXDN_TRUNK_CALL_UPDATE || e->type == NXDN_TRUNK_CALL_TALKER
	   || e->type == NXDN_TRUNK_CALL_ALIAS){
	  bool found = false;
	  for(int k=0; k < nstarted; k++)
	    found = found || started[k] == e->call_id;
	  ok = ok && found;
	}
	if(e->type == NXDN_TRUNK_CALL_START && c.max_calls > 0){
	  struct nxdn_trunk_call calls[NXDN_TRUNK_MAX_CALLS];
	  int const n = nxdn_trunk_calls(t,calls,NXDN_TRUNK_MAX_CALLS);
	  int followed = 0;
	  for(int k=0; k < n; k++)
	    followed += calls[k].followed;
	  ok = ok && followed <= c.max_calls;
	}
	if(e->flags & NXDN_TRUNK_F_FOLLOW)
	  ok = ok && e->freq_hz != 0 && (c.follow_encrypted || !(e->flags & NXDN_TRUNK_F_ENCRYPTED));
      }
      if(nevents > Max_events - 64)
	clear_events();
    }
    CHECK(ok,"random trial %d",trial);
    delete_nxdn_trunk(t);
  }
}

int main(int argc,char **argv){
  verbose = argc > 1 && strcmp(argv[1],"-v") == 0;
  channel_numbers();
  dfa();
  unplaced();
  missed_header();
  encrypted();
  transmissions();
  identity();
  ends_and_moves();
  moves();
  conversation();
  lone_frames();
  policy();
  site_and_control();
  aliases();
  random_sequences(argc > 2 ? atoi(argv[2]) : 2000);
  printf("%s: %d checks, %d failed\n",failures ? "FAILED" : "ALL PASS",checks,failures);
  return failures != 0;
}
