// A probed carrier whose purpose becomes known (a review, P2): the hunt asks for a repeater on
// both timeslots as a probe, kept on any burst; an announcement for one timeslot used to leave the other
// a probe, so a refused call, or a call channel's beacons alone, kept the carrier for good.
// dmrd.c included, its main renamed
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
// As hunt() asks for a probe
static void probe(uint64_t hz){
  uint32_t const ssrc = chanctl_ssrc(Radios[0].ctl,(double)hz,&Radios[0].format);
  chanctl_request(Radios[0].ctl,ssrc,(double)hz,&Radios[0].format,Probe_time);
  int asked = find_asked(ssrc);
  if(asked < 0 && Nasked < MAX_ASKED && chanctl_ours(Radios[0].ctl,ssrc)){
    asked = Nasked++;
    Asked[asked].ssrc = ssrc;
    Asked[asked].radio = 0;
    Asked[asked].logged = 0;
  }
  if(asked >= 0)
    set_purpose(asked,0,ASKED_PROBE);
}
static bool keeps(uint64_t hz,bool ts1,bool ts2){
  uint32_t const ssrc = chanctl_ssrc(Radios[0].ctl,(double)hz,&Radios[0].format);
  bool const v[3] = { false, ts1, ts2 };
  return keeps_carrier(find_asked(ssrc),v);
}
int main(void){
  App_path = "probe_purpose";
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
  probe(A);
  check("a probe: kept on bursts alone (beacons)",keeps(A,false,false));
  call(A,1,9);
  check("then a refused call (-x 9) on its TS1: TS1's voice no longer keeps it",!keeps(A,true,false));
  check("... nor its beacons alone",!keeps(A,false,false));
  check("... TS2's voice (nothing announced) does",keeps(A,false,true));
  probe(B);
  call(B,2,3);
  check("a probe, then a wanted call on its TS2: TS2's voice keeps it",keeps(B,false,true));
  check("... its beacons alone do not",!keeps(B,false,false));
  check("... and the call is counted",calls_followed(-1) == 1);
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
