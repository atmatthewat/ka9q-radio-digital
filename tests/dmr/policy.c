// dmrd's following policy (-g, -x, -m, rest channels) driven directly: dmrd.c included, its main renamed.
// The radiod asked is a stand-in that answers but makes no channel (../fakeradiod.c), so they stay pending.
// Checks, besides the filters: a call on a channel dmrd already follows (a Capacity Plus call takes the
// rest channel) is filtered and counted like any other (review S1), and only channels dmrd made are
// recorded, a decoder already on a channel radiod carries being left alone (S5)
// Copyright 2026, Matthew Kaufman, KA6SQG
#define main dmrd_main
#include "dmrd.c"
#undef main
#include "fakeradiod.h"
static int Bad;
static void callg(char const *label,uint64_t hz,uint32_t tg,int bits,bool attached,bool rest,bool group){
  struct dmr_follow f;
  memset(&f,0,sizeof f);
  f.frequency_hz = hz; f.lcn = 1; f.timeslot = 1; f.group = group; f.talkgroup = tg; f.talkgroup_bits = (uint8_t)bits;
  f.attached = attached; f.rest = rest; f.repeating = true;
  snprintf(f.what,sizeof f.what,"%s",label);
  printf("-- %s\n",label);
  follow("test",0,&f);
}
static void call(char const *label,uint64_t hz,uint32_t tg,int bits,bool attached,bool rest){ callg(label,hz,tg,bits,attached,rest,true); }
static uint32_t ssrc_of(int radio,uint64_t hz){ return chanctl_ssrc(Radios[radio].ctl,(double)hz,&Radios[radio].format); }
// want_purpose -1: not recorded; want_state: chanctl's
static void expect(char const *what,int radio,uint64_t hz,int want_purpose,int want_state,int want_calls){
  uint32_t const ssrc = ssrc_of(radio,hz);
  int const asked = find_asked(ssrc);
#ifdef OLD
  int const purpose = asked >= 0 ? (int)Asked[asked].purpose : -1;
#else
  int const purpose = asked >= 0 ? (int)Asked[asked].purpose[0] : -1; // the calls here are on TS1
#endif
  int const state = (int)chanctl_state(Radios[radio].ctl,ssrc,NULL,NULL);
  int const calls = calls_followed(-1);
  bool const ok = purpose == want_purpose && state == want_state && calls == want_calls;
  printf("%s %s: purpose %d state %d calls %d\n",ok ? "ok  " : "FAIL",what,purpose,state,calls);
  Bad += !ok;
}
static void setup_format(struct chanctl_format *format,char *iface,size_t len){
  memset(format,0,sizeof *format);
  format->samprate = 19200; format->channels = 2; format->encoding = F32LE;
  format->demod_type = LINEAR_DEMOD; format->low = -6250; format->high = 6250;
  resolve_mcast("239.26.1.32",&format->data,DEFAULT_RTP_PORT,iface,len,0);
}
int main(void){
  App_path = "policy";
  setlinebuf(stdout);
  char iface[256];
  Radios[0].ctl = fakeradiod_handle(fakeradiod_start("239.26.1.31","239.26.1.32",true));
  setup_format(&Radios[0].format,iface,sizeof iface);
  Radios[0].have_format = true;
  Nradios = 1;
  int const P = CHANCTL_PENDING, N = CHANCTL_NONE;
  // The filters
  call("1: TG 3, no filter: follow",453975000,3,24,false,false);
  expect("1",0,453975000,ASKED_CALL,P,1);
  call("2: its repeat: no new line",453975000,3,24,false,false);
  Ndeny = parse_ranges(Deny,Ndeny,"3");
  call("3: TG 3 on another repeater, -x 3: refused",460137500,3,24,false,false);
  expect("3",0,460137500,-1,N,1);
  call("4: its repeat within 30 s: no new line",460137500,3,24,false,false);
  Nallow = parse_ranges(Allow,Nallow,"1000-1001");
  call("5: Cap+ 8-bit TG 232 (low bits of 1000), -g 1000-1001: follow",455000000,232,8,false,false);
  expect("5",0,455000000,ASKED_CALL,P,2);
  call("6: Cap+ 8-bit TG 7, -g 1000-1001: refused",455100000,7,8,false,false);
  expect("6",0,455100000,-1,N,2);
  call("7: TG not known, -g set: follow",455200000,0,0,false,false);
  expect("7",0,455200000,ASKED_CALL,P,3);
  Max_calls = 3;
  call("8: TG 1000 with -m 3 and 3 followed: refused",455300000,1000,24,false,false);
  expect("8",0,455300000,-1,N,3);
  call("9: rest channel with the limit reached: follow",455400000,0,0,false,true);
  expect("9 (the rest channel not counted)",0,455400000,ASKED_REST,P,3);
  call("10: a static channel radiod carries (attached, never asked): nothing",453425000,3,24,true,false);
  expect("10",0,453425000,-1,N,3);
  Max_calls = 0;
  callg("11: unit call, -g set: follow",455500000,1234,24,false,false,false);
  expect("11",0,455500000,ASKED_CALL,P,4);

  // S1: a call on the rest channel dmrd follows
  Nallow = 0;
  Max_calls = 5;
  call("12: TG 3 (-x 3) starts on the rest channel of 9: refused, no longer kept by its voice",455400000,3,8,true,false);
  expect("12",0,455400000,ASKED_UNWANTED,P,4);
  call("13: TG 9 then starts there: followed and counted",455400000,9,8,true,false);
  expect("13",0,455400000,ASKED_CALL,P,5);
  call("14: its repeat with the limit reached: still followed (it counts itself once)",455400000,9,8,true,false);
  expect("14",0,455400000,ASKED_CALL,P,5);
  call("15: TG 20 on a new repeater, -m 5 with 5 followed: refused",456000000,20,24,false,false);
  expect("15",0,456000000,-1,N,5);
  call("16: the call on 9 is over, it is the rest channel again: not counted",455400000,0,0,true,true);
  expect("16",0,455400000,ASKED_REST,P,4);
  call("17: TG 20 again: followed",456000000,20,24,false,false);
  expect("17",0,456000000,ASKED_CALL,P,5);

  // S5: a channel radiod carries, announced before its decoder has attached
  Max_calls = 0;
  struct sockaddr_storage ctl2;
  resolve_mcast("239.26.1.33",&ctl2,DEFAULT_STAT_PORT,iface,sizeof iface,0);
  setup_format(&Radios[1].format,iface,sizeof iface);
  struct fakeradiod * const second = fakeradiod_start("239.26.1.33","239.26.1.32",true);
  fakeradiod_add(second,457975,457975000,&Radios[1].format,NULL,0); // radiod's own
  Radios[1].ctl = fakeradiod_handle(second);
  Radios[1].have_format = true;
  Radios[0].have_format = false; // only the second radiod now
  Nradios = 2;
  // (a) its status seen: chanctl takes it as radiod's own, and it is not recorded or counted
  static struct frontend fe; static chan_t ch;
  fe.metadata_dest_socket = ctl2;
  ch.output.rtp.ssrc = 457975; ch.tune.freq = 457975000; ch.output.samprate = 19200; ch.output.channels = 2; ch.output.encoding = F32LE;
  ch.demod_type = LINEAR_DEMOD; ch.filter.min_IF = -6250; ch.filter.max_IF = 6250; ch.lifetime = 0;
  ch.output.dest_socket = Radios[1].format.data;
  chanctl_observe(Radios[1].ctl,&fe,&ch);
  chanctl_format(&Radios[1].format,&fe,&ch); // radiod's form, as dmrd takes it from the first status
  call("18: a call on radiod's own channel, its status seen, decoder not attached yet",457975000,5,24,false,false);
  expect("18 (radiod's: not recorded, not counted)",1,457975000,-1,CHANCTL_UP,5);
  // (b) its status not seen yet, but its I/Q is being decoded: not asked for (that would give it a lifetime)
  pthread_mutex_lock(&Ctl_mutex);
  Live[Nlive++] = 458125;
  pthread_mutex_unlock(&Ctl_mutex);
  call("19: a call on a channel being decoded whose status has not been seen",458125000,5,24,false,false);
  expect("19 (not asked for)",1,458125000,-1,N,5);
  call("20: a call on a channel nothing decodes: asked for",458250000,5,24,false,false);
  expect("20",1,458250000,ASKED_CALL,P,6);
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
