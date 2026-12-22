// p25d -H: a voice channel kept after its last call is released when the hang time is over, and with
// -H forever is kept alive on and on. p25d.c included, its main renamed
// Copyright 2026, Matthew Kaufman, KA6SQG
#define main p25d_main
#include "p25d.c"
#undef main
static int Bad;
static void check(char const *what,bool ok){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  Bad += !ok;
}
static struct site Site;
static struct decoder Dec;
static struct work Work[MAX_WORK];
static int Nwork;
static int count(enum work_kind kind){
  int n = 0;
  for(int i=0; i < Nwork; i++)
    n += Work[i].kind == kind;
  return n;
}
static void at(double seconds){ // the control channel's thread, this long after the call's end
  Nwork = 0;
  Site.now = (int64_t)(1 + seconds) * BILLION;
  hang_tick(&Dec,&Nwork,&Site);
}
static void keep(double hangtime){
  Hangtime = hangtime;
  memset(&Site,0,sizeof Site);
  Dec.site = &Site;
  Dec.work = Work;
  Site.vchans[0].used = true;
  Site.vchans[0].ssrc = 851013;
  Site.vchans[0].freq_hz = 851012500;
  Site.vchans[0].kept = Site.vchans[0].refreshed = BILLION;
}
int main(void){
  App_path = "hold";
  Verbose = 1;
  setlinebuf(stdout);
  keep(30);
  at(1);
  check("-H 30: kept 1 s after the call, and kept alive",Site.vchans[0].used && count(WORK_REFRESH) == 1 && count(WORK_RELEASE) == 0);
  check("... and said for how long",count(WORK_LOG) == 1 && strstr(Work[0].text,"kept for 30 s") != NULL);
  at(31);
  check("... released after 31 s",!Site.vchans[0].used && count(WORK_RELEASE) == 1);
  keep(INFINITY);
  at(1);
  check("-H forever: kept, and said so",Site.vchans[0].used && count(WORK_LOG) == 1 && strstr(Work[0].text,"kept for good") != NULL);
  bool ok = true;
  for(double t = 60; t < 40 * 86400; t += 3600){ // 40 days of it
    at(t);
    ok = ok && Site.vchans[0].used && count(WORK_REFRESH) == 1 && count(WORK_RELEASE) == 0;
  }
  check("... still kept alive after 40 days",ok);
  // the table full of kept channels: the one kept longest makes room
  for(int i=0; i < MAX_VCHANS; i++){
    Site.vchans[i] = Site.vchans[0];
    Site.vchans[i].ssrc = 851013 + i;
    Site.vchans[i].kept = (i == 5 ? 1 : 2) * BILLION;
  }
  Nwork = 0;
  check("... but for room when the table is full: the one kept longest",new_vchan(&Dec,&Nwork,&Site) == &Site.vchans[5] && count(WORK_RELEASE) == 1);
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
