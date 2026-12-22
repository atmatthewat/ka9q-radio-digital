// chanctl.c never changes or releases a channel it did not make, whatever group it is on, and still gets
// the channels it wants: against a stand-in radiod (../fakeradiod.c)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "misc.h"
#include "multicast.h"
#include "rtp.h"
#include "status.h"
#include "radio.h"
#include "chanctl.h"
#include "fakeradiod.h"

#define STATUS_GROUP "239.26.7.1"
#define DATA "239.26.7.2"   // the decoder's
#define USER "239.26.7.3"   // one it does not listen to
static double const F = 460.1375e6;
#define X 460138u           // radiod's number for it, rounded to even as lrint() does

static int Checks,Fails;
static void check(bool ok,char const *what){
  Checks++;
  Fails += !ok;
  printf("%s %s\n",ok ? "PASS" : "FAIL",what);
}
static void ms(int n){ usleep(n * 1000); }
static struct chanctl_format Iq,Fm;

static void formats(void){
  memset(&Iq,0,sizeof Iq);
  Iq.demod_type = LINEAR_DEMOD;
  Iq.samprate = 19200;
  Iq.channels = 2;
  Iq.encoding = F32LE;
  Iq.low = -6250;
  Iq.high = 6250;
  Iq.gain = 60;
  Iq.status_interval = 25;
  struct sockaddr_in * const sin = (struct sockaddr_in *)&Iq.data;
  sin->sin_family = AF_INET;
  inet_pton(AF_INET,DATA,&sin->sin_addr);
  sin->sin_port = htons(DEFAULT_RTP_PORT);
  Iq.pt = pt_from_info(Iq.samprate,Iq.channels,Iq.encoding);
  Fm = Iq;
  Fm.demod_type = FM_DEMOD;
  Fm.samprate = 24000;
  Fm.channels = 1;
  Fm.encoding = S16BE;
}
static void show(struct chanctl *ctl);
static struct chanctl *open_ready(struct fakeradiod *fr){
  struct chanctl * const ctl = fakeradiod_handle(fr);
  show(ctl);
  return ctl;
}
// The user's channel is as it was, and was never sent anything
static bool untouched(struct fakeradiod *fr,uint32_t ssrc,int samprate,char const *group){
  struct fakechannel const c = fakeradiod_get(fr,ssrc);
  return c.there && c.samprate == samprate && c.lifetime == 0 && strcmp(c.group,group) == 0 && c.commands == 0;
}
// Ask, and go on asking, as a decoder does, for n ms. The last answer: -1 refused, else 0, or 1 if that
// call happened to be the one that sent something
static int keep(struct chanctl *ctl,uint32_t ssrc,int n,double lifetime){
  int r = 0;
  for(int i=0; i <= n / 50; i++){
    r = chanctl_request(ctl,ssrc,F,&Iq,lifetime);
    if(r < 0)
      return r;
    ms(50);
  }
  return r;
}

// The caller's own reading of its data group's status, passed on as the daemons do
static struct chanctl *Shown;
static pthread_mutex_t Shown_mutex = PTHREAD_MUTEX_INITIALIZER;
static void *reader(void *arg){
  int const fd = *(int *)arg;
  static struct frontend fe;
  static chan_t chan;
  for(;;){
    uint8_t buffer[PKTSIZE];
    ssize_t const n = recv(fd,buffer,sizeof buffer,0);
    if(n < 3 || buffer[0] != STATUS)
      continue;
    decode_radio_status(&fe,&chan,buffer + 1,(int)n - 1);
    pthread_mutex_lock(&Shown_mutex);
    chanctl_observe(Shown,&fe,&chan);
    pthread_mutex_unlock(&Shown_mutex);
  }
  return NULL;
}
static bool Reading;
static void show(struct chanctl *ctl){
  pthread_mutex_lock(&Shown_mutex);
  Shown = Reading ? ctl : NULL;
  pthread_mutex_unlock(&Shown_mutex);
}
static void finish(struct chanctl *ctl){
  show(NULL);
  chanctl_destroy(ctl);
}

static void scenario(void){
  struct fakeradiod *fr = fakeradiod_start(STATUS_GROUP,DATA,false);

  // No channels at all
  struct chanctl *ctl = chanctl_create(fakeradiod_address(fr),NULL,0);
  check(ctl != NULL,"handle opened");
  show(ctl);
  errno = 0;
  check(chanctl_ssrc(ctl,F,&Iq) == 0 && errno == EAGAIN,"at once: radiod's channels not known, no SSRC (EAGAIN)");
  errno = 0;
  check(chanctl_request(ctl,X,F,&Iq,2) == -1 && errno == EAGAIN && fakeradiod_get(fr,X).commands == 0,"nor a request sent");
  for(int i=0; i < 100 && !chanctl_ready(ctl); i++)
    ms(50);
  check(chanctl_ready(ctl),"a radiod with no channels: known all the same");
  check(chanctl_ssrc(ctl,F,&Iq) == X,"a free frequency: radiod's own number for it");
  check(keep(ctl,X,300,2) >= 0 && chanctl_state(ctl,X,NULL,NULL) == CHANCTL_UP,"asked for, and up");
  check(fakeradiod_get(fr,X).full == 1,"with one command");
  keep(ctl,X,3000,2);
  check(fakeradiod_get(fr,X).there && fakeradiod_get(fr,X).full == 1,"kept past its lifetime by keepalives alone");
  check(chanctl_release(ctl,X) >= 0,"released");
  ms(Reading ? 700 : 2000); // at its next status
  check(!fakeradiod_get(fr,X).there,"and gone");
  finish(ctl);
  fakeradiod_stop(fr);

  // The user's own channel on the frequency, on a group the decoder doesn't listen to
  fr = fakeradiod_start(STATUS_GROUP,DATA,false);
  fakeradiod_add(fr,X,F,&Fm,USER,0);
  ctl = open_ready(fr);
  check(chanctl_ssrc(ctl,F,&Iq) == X + 1,"the user's FM channel has the number: the next one");
  errno = 0;
  check(chanctl_request(ctl,X,F,&Iq,2) == -1 && errno == EEXIST,"the number itself is refused (EEXIST)");
  check(keep(ctl,X + 1,500,2) >= 0 && fakeradiod_get(fr,X + 1).there && fakeradiod_get(fr,X + 1).samprate == 19200,"ours is made beside it");
  check(chanctl_ssrc(ctl,F,&Iq) == X + 1,"and is the one for that frequency from then on");
  chanctl_release(ctl,X + 1);
  ms(Reading ? 700 : 2000);
  check(!fakeradiod_get(fr,X + 1).there && untouched(fr,X,24000,USER),"ours released; the user's was never sent anything");
  finish(ctl);

  // One like ours, configured on our group: used as it is
  fakeradiod_add(fr,X + 1,F,&Iq,NULL,0);
  ctl = open_ready(fr);
  int const before = fakeradiod_get(fr,X + 1).commands,full = fakeradiod_get(fr,X + 1).full;
  check(chanctl_ssrc(ctl,F,&Iq) == X + 1,"a configured channel in our form, numbered one up: that one");
  check(keep(ctl,X + 1,1500,1) >= 0 && chanctl_state(ctl,X + 1,NULL,NULL) == CHANCTL_UP && !chanctl_ours(ctl,X + 1),"used as it is, not ours");
  chanctl_release(ctl,X + 1);
  finish(ctl);
  ms(100);
  check(fakeradiod_get(fr,X + 1).there && fakeradiod_get(fr,X + 1).commands == before,"and never sent anything, a release least of all");
  fakeradiod_remove(fr,X + 1);

  // One another program made, in our form: kept with polls, not released
  ctl = open_ready(fr);
  fakeradiod_add(fr,X + 1,F,&Iq,NULL,3);
  ms(100);
  check(chanctl_ssrc(ctl,F,&Iq) == X + 1,"another program's channel in our form, made since: that one");
  check(keep(ctl,X + 1,4000,10) >= 0 && !chanctl_ours(ctl,X + 1),"shared");
  check(fakeradiod_get(fr,X + 1).there && fakeradiod_get(fr,X + 1).full == full,"kept past its lifetime, its lifetime and form not changed");
  check(fakeradiod_get(fr,X + 1).lifetime <= 3,"its lifetime still its owner's");
  chanctl_release(ctl,X + 1);
  ms(200);
  check(fakeradiod_get(fr,X + 1).there,"not released: its owner may want it");
  finish(ctl);
  fakeradiod_stop(fr);

  // radiod restarts with another configuration, one that gives our SSRC to a channel of the user's
  fr = fakeradiod_start(STATUS_GROUP,DATA,false);
  ctl = open_ready(fr);
  ms(1500); // it has been up a while
  keep(ctl,X,500,2);
  check(chanctl_state(ctl,X,NULL,NULL) == CHANCTL_UP,"radiod restarting: a channel of ours, up");
  int sent = fakeradiod_get(fr,X).commands;
  fakeradiod_down(fr);
  fakeradiod_add(fr,X,F,&Fm,USER,0);
  fakeradiod_up(fr); // at once: the worst case
  int r = 0,err = 0;
  for(int i=0; i < 60 && r >= 0; i++){
    r = chanctl_refresh(ctl,X);
    err = errno;
    ms(50);
  }
  check(r == -1 && err == ENOENT,"ours is reported gone");
  check(fakeradiod_get(fr,X).commands == sent && fakeradiod_get(fr,X).samprate == 24000 && fakeradiod_get(fr,X).lifetime == 0,"and the user's, now on its SSRC, sent nothing");
  check(chanctl_ssrc(ctl,F,&Iq) == X + 1 && keep(ctl,X + 1,300,2) >= 0 && fakeradiod_get(fr,X + 1).samprate == 19200,"asked for again beside it");
  // and again, with nothing in the way this time, after an outage
  fakeradiod_down(fr);
  for(int i=0; i < 80; i++){
    chanctl_refresh(ctl,X + 1);
    ms(50);
  }
  check(!chanctl_ready(ctl),"radiod gone for 4 s: its channels not known");
  sent = fakeradiod_get(fr,X + 1).commands;
  fakeradiod_up(fr);
  check(keep(ctl,X + 1,3000,2) >= 0 && fakeradiod_get(fr,X + 1).there && fakeradiod_get(fr,X + 1).samprate == 19200,"back: ours is made again by asking on");
  check(fakeradiod_get(fr,X + 1).full >= 1 && fakeradiod_get(fr,X + 1).commands > sent,"with a request in full");
  fakeradiod_add(fr,X + 1,F + 100e3,&Fm,USER,5); // someone else takes it, by a command of their own
  ms(100);
  check(!chanctl_ours(ctl,X + 1),"another program retunes ours to its own ends: given up");
  sent = fakeradiod_get(fr,X + 1).commands;
  chanctl_release(ctl,X + 1);
  finish(ctl);
  ms(100);
  check(fakeradiod_get(fr,X + 1).there && fakeradiod_get(fr,X + 1).commands == sent,"and not released");
  fakeradiod_stop(fr);

  // Many channels, answered four a block
  if(!Reading)
    return;
  fr = fakeradiod_start(STATUS_GROUP,DATA,false);
  for(int i=0; i < 300; i++)
    fakeradiod_add(fr,450000 + i,450e6 + i * 1e3,&Fm,USER,0);
  ctl = open_ready(fr);
  bool ok = chanctl_ready(ctl);
  for(int i=0; i < 200 && ok; i++)
    ok = chanctl_ssrc(ctl,450e6 + i * 1e3,&Iq) == 450000 + (uint32_t)i + 100 || chanctl_ssrc(ctl,450e6 + i * 1e3,&Iq) == 0;
  check(ok,"300 of the user's channels: every one known, none of their numbers offered");
  finish(ctl);
  fakeradiod_stop(fr);
}

int main(void){
  setlinebuf(stdout);
  formats();
  struct sockaddr_storage group = Iq.data;
  setportnumber(&group,DEFAULT_STAT_PORT);
#if defined(__APPLE__) || defined(__FreeBSD__)
  ((struct sockaddr_in *)&group)->sin_len = sizeof(struct sockaddr_in);
#endif
  int fd = listen_mcast(NULL,&group,NULL);
  pthread_t thread;
  pthread_create(&thread,NULL,reader,&fd);
  for(int i=0; i < 2; i++){
    Reading = i == 0;
    printf("-- the caller %s\n",Reading ? "passes on the status of its data group" : "reads no status: only what comes on the status group is known");
    scenario();
  }
  printf("%s: %d of %d checks failed\n",Fails ? "FAILED" : "ALL PASS",Fails,Checks);
  return Fails != 0;
}
