// dmrd -H forever: a repeater followed once is kept for as long as dmrd runs, asked for again if radiod
// restarts, and counted by -m only while a call is there; a probe is not kept, nor anything with -H seconds.
// Against a stand-in radiod (../fakeradiod.c). dmrd.c included, its main renamed
// Copyright 2026, Matthew Kaufman, KA6SQG
#define main dmrd_main
#include "dmrd.c"
#undef main
#include "fakeradiod.h"
static int Bad;
static void check(char const *what,bool ok){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  Bad += !ok;
}
static void call(uint64_t hz,uint32_t tg,bool rest){
  struct dmr_follow f;
  memset(&f,0,sizeof f);
  f.frequency_hz = hz; f.lcn = 1; f.timeslot = 1; f.group = true; f.talkgroup = tg; f.talkgroup_bits = 24;
  f.repeating = true; f.rest = rest;
  snprintf(f.what,sizeof f.what,"TG %u",tg);
  follow("test",0,&f);
}
// The input thread's looks for so many seconds
static void run(double seconds){
  int64_t const end = gps_time_ns() + (int64_t)(seconds * BILLION);
  while(gps_time_ns() < end){
    look_around(gps_time_ns());
    usleep(250000);
  }
}
static int calls(void){
  pthread_mutex_lock(&Ctl_mutex);
  int const n = calls_followed(-1);
  pthread_mutex_unlock(&Ctl_mutex);
  return n;
}
int main(void){
  App_path = "hold";
  setlinebuf(stdout);
  struct fakeradiod * const fr = fakeradiod_start("239.26.10.1","239.26.10.2",false);
  Radios[0].ctl = fakeradiod_handle(fr);
  struct chanctl_format * const form = &Radios[0].format;
  form->demod_type = LINEAR_DEMOD;
  form->samprate = 19200;
  form->channels = 2;
  form->encoding = F32LE;
  form->low = -6250;
  form->high = 6250;
  form->status_interval = 25;
  char iface[64];
  resolve_mcast("239.26.10.2",&form->data,DEFAULT_RTP_PORT,iface,sizeof iface,0);
  Radios[0].have_format = true;
  Nradios = 1;
  uint32_t const A = 453975,B = 460138,C = 461500;

  Hold = 2;
  call(453975000,3,false);
  run(1);
  check("-H 2: a call's repeater is asked for",fakeradiod_get(fr,A).there);
  run(4);
  check("... and gone 5 s after its last announcement",!fakeradiod_get(fr,A).there);
  Nasked = 0;

  Hold = 5;
  Hold_forever = true;
  Max_calls = 1;
  call(453975000,3,false);
  call(460137500,0,true); // a rest channel
  for(int i=0; i < 6; i++){ // and a probe, as hunt() asks for one, until it is there
    pthread_mutex_lock(&Ctl_mutex);
    chanctl_request(Radios[0].ctl,C,461.5e6,form,Probe_time);
    pthread_mutex_unlock(&Ctl_mutex);
    run(0.25);
  }
  check("-H forever: a call's repeater, a rest channel and a probe",fakeradiod_get(fr,A).there && fakeradiod_get(fr,B).there && fakeradiod_get(fr,C).there);
  check("... asked for with a lifetime, so a dmrd that dies leaves nothing",fakeradiod_get(fr,A).lifetime > 5 && fakeradiod_get(fr,A).lifetime <= Held_lifetime);
  check("... one call, by -m",calls() == 1);
  call(462000000,4,false);
  check("... at -m 1 another is refused",!fakeradiod_get(fr,462000).there && find_asked(462000) < 0);
  run(13);
  check("13 s after the last announcement both are there still, the probe not",
	fakeradiod_get(fr,A).there && fakeradiod_get(fr,B).there && !fakeradiod_get(fr,C).there);
  check("... no call there any more, by -m",calls() == 0);
  call(462000000,4,false);
  run(1);
  check("... so another is followed",fakeradiod_get(fr,462000).there && calls() == 1);
  fakeradiod_down(fr);
  run(2);
  fakeradiod_up(fr);
  run(5);
  check("radiod restarted: all three asked for again",fakeradiod_get(fr,A).there && fakeradiod_get(fr,B).there && fakeradiod_get(fr,462000).there);
  chanctl_destroy(Radios[0].ctl);
  usleep(200000);
  check("released when dmrd stops",fakeradiod_count(fr) == 0);
  fakeradiod_stop(fr);
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
