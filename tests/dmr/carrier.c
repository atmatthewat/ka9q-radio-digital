// The DMR receiver on whole carriers from a generator (dmrgen.c), by the voice that comes out clear with
// the right talkgroup and source:
//   a repeater and a mobile station, from the start of a call and entered late
//   short calls of a repeater whose frequency has another carrier on it between them, at offsets and with
//   a colour code of its own, the right way up and as an image (its spectrum inverted)
//   silence (samples of zero) after a carrier, and noise alone
// usage: carrier (exit status 0: all pass)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dmrchan.h"
#include "dmrgen.h"

static int Failures;
static int Ours,Theirs,Unnamed,Unconfirmed; // frames: clear, by whose call; and not clear
static struct dmrgen_station const Wanted = { false, 5, 5000, 5012 };
static struct dmrgen_station const Mobile = { true, 5, 5000, 5012 };
static struct dmrgen_station const Other = { false, 10, 77, 1234 };

static void on_frame(void *arg,struct dmr_chan_frame const *f){
  (void)arg;
  if(f->label != DMR_CHAN_CLEAR)
    Unconfirmed++;
  else if(f->destination == Wanted.group && f->source == Wanted.source && f->color_code == Wanted.cc)
    Ours++;
  else if(f->destination == 0)
    Unnamed++;
  else
    Theirs++;
}
static void check(char const *what,bool ok){
  printf("%s %s: clear %d, unnamed %d, another's %d, not clear %d\n",ok ? "ok  " : "FAIL",what,Ours,Unnamed,Theirs,Unconfirmed);
  if(!ok)
    Failures++;
}
static struct dmr_chan_stats receive(float complex const *iq,int n,int color_code,bool mobile){
  Ours = Theirs = Unnamed = Unconfirmed = 0;
  struct dmr_chan_handlers const h = { .frame = on_frame };
  struct dmr_chan_config config;
  dmr_chan_config_init(&config);
  config.color_code = color_code;
  config.mobile_station = mobile;
  config.base_station = !mobile;
  struct dmr_chan *c = dmr_chan_create(&config,DMRGEN_SAMPRATE,&h);
  if(c == NULL)
    exit(1);
  int const block = DMRGEN_SAMPRATE / 50;
  for(int i=0; i < n; i += block)
    dmr_chan_samples(c,iq + i,n - i < block ? n - i : block,1000000000LL + (int64_t)i * 1000000000LL / DMRGEN_SAMPRATE);
  struct dmr_chan_stats st;
  dmr_chan_get_stats(c,&st);
  dmr_chan_destroy(c);
  return st;
}
static float complex *samples(double seconds,int *n){
  *n = (int)(seconds * DMRGEN_SAMPRATE);
  float complex *iq = calloc((size_t)*n,sizeof *iq);
  if(iq == NULL)
    exit(1);
  return iq;
}
static double amplitude(double db){
  return pow(10,db / 20);
}

// One call in noise, 20 dB above it; from 'skip' seconds into the call
static void one_call(char const *what,struct dmrgen_station const *st,int color_code,double skip,int least){
  enum { SUPERFRAMES = 8 };
  int n;
  dmrgen_seed(1);
  float complex *iq = samples(5,&n);
  dmrgen_noise(iq,n,1);
  struct dmrgen g;
  dmrgen_init(&g,st);
  dmrgen_call(&g,3,SUPERFRAMES,1);
  dmrgen_carrier(&g,iq,n,DMRGEN_SAMPRATE,amplitude(20),150,false);
  dmrgen_free(&g);
  int const from = skip > 0 ? (int)((1 + skip) * DMRGEN_SAMPRATE) : 0;
  struct dmr_chan_stats const s = receive(iq + from,n - from,color_code,st->mobile);
  char text[200];
  snprintf(text,sizeof text,"%s%s",what,color_code >= 0 ? ", colour code given" : "");
  check(text,Ours + Unnamed >= least && Ours > 0 && Theirs == 0 && fabsf(s.frequency_offset - 150) < 30);
  free(iq);
}

// Short calls of the channel's own repeater, 85 Hz low, 20 dB above the noise, 4 s apart; another
// carrier all the time, 'db' above the noise and 'offset' from the centre
static void two_carriers(double db,double offset,bool inverted,int color_code){
  enum { CALLS = 6, SUPERFRAMES = 2, FRAMES = CALLS * SUPERFRAMES * 18 };
  int n;
  dmrgen_seed(2);
  float complex *iq = samples(4 + CALLS * 5,&n);
  dmrgen_noise(iq,n,1);
  struct dmrgen g;
  dmrgen_init(&g,&Other);
  dmrgen_idles(&g,n / (DMR_SLOT_DIBITS * DMRGEN_SPS));
  dmrgen_carrier(&g,iq,n,3,amplitude(db),offset,inverted);
  dmrgen_free(&g);
  for(int i=0; i < CALLS; i++){
    dmrgen_init(&g,&Wanted);
    dmrgen_call(&g,2,SUPERFRAMES,2);
    dmrgen_carrier(&g,iq,n,(4 + 5 * i) * DMRGEN_SAMPRATE + (int)(dmrgen_random() % 1000),amplitude(20),-85,false);
    dmrgen_free(&g);
  }
  receive(iq,n,color_code,false);
  char text[200];
  snprintf(text,sizeof text,"short calls over another carrier %+.0f Hz, %.0f dB%s%s",offset,db,inverted ? ", an image" : "",
	   color_code >= 0 ? ", colour code given" : "");
  // (an image is not decoded: its idle bursts are taken for voice, and voice is given longer before its
  // frame yields)
  check(text,Ours + Unnamed >= FRAMES - (inverted ? 18 : 0) && Theirs == 0);
  free(iq);
}

static void silence(void){
  // Cut off in mid call, at each burst of a superframe, and samples of zero from there. What it had when
  // it stopped, and at most the two bursts a fade would be given on each timeslot
  int most = 0,least = 1 << 30;
  for(int burst=0; burst < 6; burst++){
    int n;
    dmrgen_seed(3);
    float complex *iq = samples(20,&n);
    struct dmrgen g;
    dmrgen_init(&g,&Wanted);
    dmrgen_call(&g,2,4,0);
    int const start = 2 * DMRGEN_SAMPRATE / 5;
    int const cut = start + (2 + 6 * 2 + burst) * 2 * DMR_SLOT_DIBITS * DMRGEN_SPS;
    dmrgen_carrier(&g,iq,cut,start,amplitude(20),0,false);
    dmrgen_free(&g);
    dmrgen_noise(iq,cut,1);
    receive(iq,n,-1,false);
    int const extra = Ours + Unnamed + Theirs + Unconfirmed - 3 * (12 + burst);
    most = extra > most ? extra : most;
    least = extra < least ? extra : least;
    free(iq);
  }
  char text[100];
  snprintf(text,sizeof text,"silence after a call cut off: %d to %d frames more than were sent",least,most);
  check(text,least >= -3 && most <= 12);
}
static void noise(void){
  int n;
  dmrgen_seed(4);
  float complex *iq = samples(300,&n);
  dmrgen_noise(iq,n,1);
  struct dmr_chan_stats const s = receive(iq,n,-1,false);
  check("noise alone",Ours + Unnamed + Theirs + Unconfirmed == 0 && s.bursts == 0);
  free(iq);
}

int main(void){
  enum { WHOLE = 8 * 18 };
  one_call("a repeater's call",&Wanted,-1,0,WHOLE);
  one_call("a repeater's call",&Wanted,5,0,WHOLE);
  one_call("a repeater's call entered late",&Wanted,-1,1.0,96);
  one_call("a mobile station's call",&Mobile,-1,0,WHOLE);
  one_call("a mobile station's call entered late",&Mobile,-1,1.0,84);
  double const offsets[] = { 0, 300, 600, 900, -700 };
  for(int i=0; i < 5; i++)
    for(int inverted=0; inverted < 2; inverted++)
      two_carriers(4,offsets[i],inverted,-1);
  two_carriers(-2,900,false,5);
  two_carriers(4,900,true,5);
  silence();
  noise();
  if(Failures != 0)
    printf("%d FAILED\n",Failures);
  else
    printf("all pass\n");
  return Failures != 0;
}
