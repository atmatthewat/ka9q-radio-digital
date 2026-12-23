// The channels of a configuration file (chanfile.c): read, asked for, kept, asked for again after radiod
// restarts, and released; against a stand-in radiod (../fakeradiod.c)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sysexits.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/wait.h>

#include "misc.h"
#include "multicast.h"
#include "rtp.h"
#include "status.h"
#include "client_status.h"
#include "iqinput.h"
#include "chanctl.h"
#include "chanfile.h"
#include "fakeradiod.h"

#define STATUS_GROUP "239.26.8.1"
#define DATA "239.26.8.2"
#define DATA2 "239.26.8.3"
#define USER "239.26.8.4"

static int Checks,Fails;
static void check(bool ok,char const *what){
  Checks++;
  Fails += !ok;
  printf("%s %s\n",ok ? "PASS" : "FAIL",what);
}
static void ms(int n){ usleep(n * 1000); }

static struct chanfile_form const Forms[] = { { 19200, 5000 }, { 24000, 6250 }, { 0, 0 } };
static char File[] = "/tmp/chanfile-test-XXXXXX";

static dictionary *table_of(char const *text){
  FILE *fp = fopen(File,"w");
  if(fp == NULL)
    exit(1);
  fputs(text,fp);
  fclose(fp);
  dictionary *t = iniparser_load(File);
  if(t == NULL)
    exit(1);
  return t;
}
static struct chanfile *load(char const *text){
  dictionary *t = table_of(text);
  struct chanfile *cf = chanfile_load(File,t,Forms);
  iniparser_freedict(t);
  return cf;
}
// What it exits with: 0 if it is taken
static int refusal(char const *text){
  fflush(stdout);
  pid_t const pid = fork();
  if(pid == 0){
    (void)load(text);
    _exit(0);
  }
  int st = 0;
  waitpid(pid,&st,0);
  return WIFEXITED(st) ? WEXITSTATUS(st) : -1;
}
static struct chanctl *handle(struct chanfile const *cf,struct chanctl_format *format){
  struct sockaddr_storage control;
  struct chanctl *ctl = NULL;
  check(chanfile_radio(cf,0,&control,&ctl,format) && !chanfile_radio(cf,1,&control,&ctl,format),"one radiod");
  chanfile_radio(cf,0,&control,&ctl,format);
  return ctl;
}
static bool is(struct fakeradiod *fr,uint32_t ssrc,double frequency,int samprate,char const *group){
  struct fakechannel const c = fakeradiod_get(fr,ssrc);
  return c.there && c.frequency == frequency && c.samprate == samprate && strcmp(c.group,group) == 0;
}
// Until so many channels are there, s seconds at most
static bool wait_for(struct fakeradiod *fr,int n,int s){
  for(int i=0; i < 20 * s && fakeradiod_count(fr) != n; i++)
    ms(50);
  return fakeradiod_count(fr) == n;
}

int main(void){
  setlinebuf(stdout);
  if(mkstemp(File) == -1){
    perror(File);
    return 1;
  }
  // Read
  Iq_input.input[0] = DATA;
  Iq_input.ninputs = 1;
  check(load("[Site]\nfreq = \"453m4250 460m1375\"\nlcn = \"1 2\"\n") == NULL && Iq_input.ninputs == 1,"a sites file: asks for nothing, adds no group");
  check(refusal("[Site]\nfreq = 453m4250\nrequest = yes\n") == EX_CONFIG,"request without radio: refused");
  check(refusal("[global]\ndata = " DATA "\n[Site]\nfreq = 453m4250\n") == EX_CONFIG,"data without radio: refused");
  check(refusal("[global]\nradio = " STATUS_GROUP "\n[A]\nfreq = 453m4250\n") == 0,"no data, one group on the command line: that one");
  Iq_input.ninputs = 0;
  check(refusal("[global]\nradio = " STATUS_GROUP "\n[A]\nfreq = 453m4250\n") == EX_CONFIG,"no data and no group: refused");
  check(refusal("[global]\nradio = " STATUS_GROUP "\ndata = " DATA "\n[A]\nfreq = 453x\n") == EX_CONFIG,"a bad frequency: refused");
  check(refusal("[global]\nradio = " STATUS_GROUP "\ndata = " DATA "\n[A]\nfreq = 453m\nencoding = opus\n") == EX_CONFIG,"an encoding that isn't I/Q's: refused");
  check(refusal("[global]\nradio = " STATUS_GROUP "\ndata = " DATA "\n[A]\nfreq = 453m\nlow = 5k\nhigh = -5k\n") == EX_CONFIG,"low above high: refused");
  check(refusal("[global]\nradio = " STATUS_GROUP "\ndata = " DATA "\n[A]\nfreq = 453m\nrequest = no\n") == EX_CONFIG,"nothing to ask for: refused");

  char const * const text =
    "[global]\nradio = " STATUS_GROUP "\ndata = " DATA "\n"
    "[Trunked]\nfreq = \"453m1 453m2 453m3\"\nrequest = \"453m1 453m2\"\n"
    "[Wide]\nfreq = 453m4\nsamprate = 24000\ngain = 50\n"
    "[Elsewhere]\nfreq = \"453m5 453m1\"\ndata = " DATA2 "\nlow = -4k\nhigh = +4k\n"
    "[Again]\nfreq = 453m2\n"
    "[Radiod's]\nfreq = 453m6\n"
    "[Taken]\nfreq = 453m7\n";
  Iq_input.input[0] = DATA;
  Iq_input.ninputs = 1;
  struct fakeradiod *fr = fakeradiod_start(STATUS_GROUP,DATA,false);
  struct chanctl_format form;
  memset(&form,0,sizeof form);
  form.demod_type = LINEAR_DEMOD;
  form.samprate = 16000;
  form.channels = 2;
  form.encoding = S16BE;
  form.low = -4000;
  form.high = 4000;
  fakeradiod_add(fr,453600,453.6e6,&form,DATA,0);  // radiod's own, on the group, in another form
  form.demod_type = FM_DEMOD;
  form.channels = 1;
  fakeradiod_add(fr,453700,453.7e6,&form,USER,0);  // the user's, on another
  struct chanfile *cf = load(text);
  check(cf != NULL && Iq_input.ninputs == 2 && strcmp(Iq_input.input[1],DATA2) == 0,"both data groups are input groups, once each");
  chanfile_start(cf,0);
  struct chanctl_format format;
  struct chanctl *ctl = handle(cf,&format);
  check(format.samprate == 19200 && format.low == -5000 && format.high == 5000 && format.encoding == F32LE && format.gain == 60 && !format.agc,"the form to follow in: the mode's default");

  // Asked for
  check(wait_for(fr,8,5),"six channels asked for, beside radiod's two");
  ms(500);
  check(is(fr,453100,453.1e6,19200,DATA) && is(fr,453200,453.2e6,19200,DATA),"those of 'request'");
  check(!fakeradiod_get(fr,453300).there && fakeradiod_get(fr,453300).commands == 0,"and not the other");
  check(is(fr,453400,453.4e6,24000,DATA),"a section's own sample rate");
  check(is(fr,453500,453.5e6,19200,DATA2) && is(fr,453101,453.1e6,19200,DATA2),"a section's own group; a frequency on two groups is two channels");
  check(is(fr,453600,453.6e6,16000,DATA) && fakeradiod_get(fr,453600).commands == 0,"one radiod has on the group already: used as it is, sent nothing");
  check(is(fr,453700,453.7e6,16000,USER) && fakeradiod_get(fr,453700).commands == 0 && is(fr,453701,453.7e6,19200,DATA),"the user's channel left alone, ours made beside it");
  check(fakeradiod_get(fr,453100).full == 1 && fakeradiod_get(fr,453400).full == 1,"one request each");

  // As call following sees them
  check(!chanctl_ours(ctl,453100) && chanctl_state(ctl,453100,NULL,NULL) == CHANCTL_UP,"to call following it is a channel of radiod's");
  check(chanctl_ssrc(ctl,453.1e6,&format) == 453100 && chanctl_request(ctl,453100,453.1e6,&format,2) == 0,"which a call can use");
  chanctl_release(ctl,453100);
  ms(1200);
  check(fakeradiod_get(fr,453100).there && fakeradiod_get(fr,453100).lifetime > 10,"and neither shortens nor releases");
  struct chanctl_format wide = format;
  wide.samprate = 24000;
  check(chanctl_ssrc(ctl,453.1e6,&wide) == 453102,"a call that needs another form gets a channel of its own");
  check(fakeradiod_count(fr) == 8,"nothing more was made");

  // radiod starts again, now with one of them in its own configuration
  fakeradiod_down(fr);
  form.demod_type = LINEAR_DEMOD;
  form.channels = 2;
  fakeradiod_add(fr,453200,453.2e6,&form,DATA,0);
  int const sent = fakeradiod_get(fr,453200).commands;
  ms(3000);
  fakeradiod_up(fr);
  check(wait_for(fr,7,8),"radiod restarted: all asked for again");
  ms(500);
  check(is(fr,453100,453.1e6,19200,DATA) && is(fr,453400,453.4e6,24000,DATA) && is(fr,453600,453.6e6,19200,DATA),"in the file's forms, the one it no longer has itself too");
  check(is(fr,453200,453.2e6,16000,DATA) && fakeradiod_get(fr,453200).commands == sent && fakeradiod_get(fr,453200).lifetime == 0,"the one it has itself now: left alone");
  ms(9000);
  check(fakeradiod_count(fr) == 7 && fakeradiod_get(fr,453100).lifetime > 10,"kept alive");

  // The end
  chanfile_stop(cf);
  chanctl_destroy(ctl);
  ms(200);
  check(fakeradiod_count(fr) == 1 && fakeradiod_get(fr,453200).there,"stopped: ours released, radiod's own left");
  fakeradiod_stop(fr);
  unlink(File);
  printf("%s: %d of %d checks failed\n",Fails ? "FAILED" : "ALL PASS",Fails,Checks);
  return Fails != 0;
}
