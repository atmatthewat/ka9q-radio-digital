// nxdnd -H: a traffic channel kept after its last call is let go when the hang time is over, and with
// -H forever is kept alive on and on, past the lifetime it is asked for with: against a stand-in radiod
// (../fakeradiod.c). nxdnd.c included, its main renamed
// Copyright 2026, Matthew Kaufman, KA6SQG
#define main nxdnd_main
#include "nxdnd.c"
#undef main
#include "fakeradiod.h"
static int Bad;
static void check(char const *what,bool ok){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  Bad += !ok;
}
static struct site Site;
static struct decoder Dec;
static struct work Work[MAX_WORK];
// The control channel's thread for so many seconds
static void run(double seconds){
  int64_t const end = gps_time_ns() + (int64_t)(seconds * BILLION);
  while((Site.now = gps_time_ns()) < end){
    Dec.nwork = 0;
    hang_tick(&Site,&Dec);
    usleep(200000);
  }
}
int main(void){
  App_path = "hold";
  setlinebuf(stdout);
  struct fakeradiod * const fr = fakeradiod_start("239.26.9.1","239.26.9.2",false);
  Radios[0].ctl = fakeradiod_handle(fr);
  Nradios = 1;
  struct chanctl_format form;
  memset(&form,0,sizeof form);
  form.demod_type = LINEAR_DEMOD;
  form.samprate = 19200;
  form.channels = 2;
  form.encoding = F32LE;
  form.low = -6250;
  form.high = 6250;
  form.status_interval = 25;
  char iface[64];
  resolve_mcast("239.26.9.2",&form.data,DEFAULT_RTP_PORT,iface,sizeof iface,0);
  uint32_t const ssrc = chanctl_ssrc(Radios[0].ctl,851.0125e6,&form);
  Dec.site = &Site;
  Dec.work = Work;
  for(int forever=0; forever < 2; forever++){
    Hangtime = forever ? INFINITY : 2;
    chanctl_request(Radios[0].ctl,ssrc,851.0125e6,&form,Lifetime);
    struct vchan * const vc = &Site.vchans[0];
    memset(vc,0,sizeof *vc);
    vc->used = true;
    vc->ssrc = ssrc;
    vc->freq_hz = 851012500;
    vc->kept = gps_time_ns();
    run(1);
    check(forever ? "-H forever: there after 1 s" : "-H 2: there after 1 s",vc->used && fakeradiod_get(fr,ssrc).there);
    run(forever ? Lifetime + 3 : 2);
    if(!forever)
      check("... let go after 3 s",!vc->used);
    else
      check("... and after 14 s, kept alive past its lifetime of 10 s with the one request",
	    vc->used && fakeradiod_get(fr,ssrc).there && fakeradiod_get(fr,ssrc).full == 1);
  }
  chanctl_destroy(Radios[0].ctl);
  usleep(200000);
  check("released when nxdnd stops",!fakeradiod_get(fr,ssrc).there);
  fakeradiod_stop(fr);
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
