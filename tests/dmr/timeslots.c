// Following by timeslot (a review, P2): what a carrier dmrd asked for is wanted for is kept per
// timeslot, so a call refused on one timeslot neither uncounts nor lets go the wanted call on the other;
// and two wanted calls on one carrier's two timeslots count once against -m.
// dmrd.c included, its main renamed; -DOLD builds against an earlier dmrd, whose
// carriers had a single purpose (calls only)
// Copyright 2026, Matthew Kaufman, KA6SQG
#define main dmrd_main
#include "dmrd.c"
#undef main
static int Bad;
static void check(char const *what,bool ok){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  Bad += !ok;
}
static void call(uint64_t hz,int ts,uint32_t tg){
  struct dmr_follow f;
  memset(&f,0,sizeof f);
  f.frequency_hz = hz; f.lcn = 1; f.timeslot = (uint8_t)ts; f.group = true; f.talkgroup = tg; f.talkgroup_bits = 24;
  f.repeating = true;
  snprintf(f.what,sizeof f.what,"TG %u TS%d",tg,ts);
  follow("test",0,&f);
}
#ifndef OLD
static bool keeps(uint64_t hz,bool ts1,bool ts2){
  uint32_t const ssrc = chanctl_ssrc(Radios[0].ctl,(double)hz,&Radios[0].format);
  bool const v[3] = { false, ts1, ts2 };
  return keeps_carrier(find_asked(ssrc),v);
}
#endif
int main(void){
  App_path = "timeslots";
  setlinebuf(stdout);
  struct sockaddr_storage ctl;
  char iface[256];
  resolve_mcast("239.26.1.31",&ctl,DEFAULT_STAT_PORT,iface,sizeof iface,0);
  Radios[0].ctl = chanctl_create(&ctl,NULL,0);
  struct chanctl_format * const format = &Radios[0].format;
  memset(format,0,sizeof *format);
  format->samprate = 19200; format->channels = 2; format->encoding = F32LE;
  format->demod_type = LINEAR_DEMOD; format->low = -6250; format->high = 6250;
  resolve_mcast("239.26.1.32",&format->data,DEFAULT_RTP_PORT,iface,sizeof iface,0);
  Radios[0].have_format = true;
  Nradios = 1;
  uint64_t const A = 453975000, B = 460137500;
  Ndeny = parse_ranges(Deny,Ndeny,"9");
  call(A,1,3);
  check("a wanted call on TS1: followed, counted",calls_followed(-1) == 1);
  call(A,2,9);
  check("then a refused call (-x 9) on the carrier's TS2: the TS1 call still counted",calls_followed(-1) == 1);
#ifndef OLD
  check("... TS1's voice still keeps the carrier",keeps(A,true,false));
  check("... TS2's voice alone does not",!keeps(A,false,true));
  check("... voice on both keeps it",keeps(A,true,true));
#endif
  call(A,1,3); // a repeat of the TS1 call's announcement
  check("the TS1 call's announcement repeated: counted once",calls_followed(-1) == 1);
  Max_calls = 1;
  call(A,2,4);
  check("-m 1: a wanted call on the same carrier's TS2 counts nothing more: still 1",calls_followed(-1) == 1);
#ifndef OLD
  check("... and TS2's voice now keeps the carrier",keeps(A,false,true));
#endif
  call(B,1,5);
  uint32_t const sb = chanctl_ssrc(Radios[0].ctl,(double)B,format);
  check("-m 1: a call on another carrier: refused",find_asked(sb) < 0 && calls_followed(-1) == 1);
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
