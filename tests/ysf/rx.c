// ysf-rx: ysfrx.c and the framer on transmissions from the generator (ysfgen.c): clean, with noise,
// carrier offset, level and symbol clock error, and noise alone
//   ysf-rx            the checks (pass/fail)
//   ysf-rx noise N    Es/N0 sweep, N transmissions a point
// Copyright 2026, Chris Hanson
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ysfgen.h"
#include "ysfrx.h"

static int failures = 0, checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; if(failures < 40){ printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } } while(0)

enum { Frames = 30 }; // a header, 28 DN communication frames (four superframes of 7), a terminator

struct run {
  struct gen_frame sent[Frames];
  double start;           // seconds to the first symbol
  double symbol;          // seconds a symbol, with the clock error
  int fich_ok[Frames],data_ok[Frames],voice_ok[Frames];
  int extra,fich_wrong,data_wrong,locks;
  float carrier[Frames],deviation[Frames];
};

// For ysf-rx noise: DN voice frames by their count of triples not unanimous (ysf_ambe.errors), how
// many of them had a wrong bit among the 27 the triples carry, and among all 49
static long Dn_frames[28],Dn_protected_wrong[28],Dn_wrong[28];

static void on_frame(void *arg,struct ysf_received const *r){
  struct run *u = arg;
  // the frame's first symbol on the air: the sync word's first symbol's centre
  double const k = (r->time - u->start) / (YSF_FRAME_SYMBOLS * u->symbol);
  int const i = (int)lround(k);
  if(i < 0 || i >= Frames || fabs(k - i) > 0.02){
    if(r->fich.valid)
      u->extra++;
    return;
  }
  struct gen_frame const *f = &u->sent[i];
  u->carrier[i] = r->carrier;
  u->deviation[i] = r->deviation;
  if(!r->fich.valid)
    return;
  if(r->fich.value != f->fich){
    u->fich_wrong++;
    return;
  }
  u->fich_ok[i] = 1;
  int const fi = ysf_fich_fi(f->fich);
  if(fi != YSF_FI_COMMUNICATION){
    struct ysf_dch d[2];
    ysf_csd_decode(&d[0],r->soft,0);
    ysf_csd_decode(&d[1],r->soft,1);
    if(d[0].valid && d[1].valid && memcmp(d[0].octets,f->csd[0],20) == 0 && memcmp(d[1].octets,f->csd[1],20) == 0)
      u->data_ok[i] = 1;
    else if((d[0].valid && memcmp(d[0].octets,f->csd[0],20) != 0) || (d[1].valid && memcmp(d[1].octets,f->csd[1],20) != 0))
      u->data_wrong++;
    return;
  }
  struct ysf_dch d;
  ysf_dn_dch_decode(&d,r->soft);
  if(d.valid && memcmp(d.octets,f->dch,10) == 0)
    u->data_ok[i] = 1;
  else if(d.valid)
    u->data_wrong++;
  int good = 0;
  for(int b=0; b < 5; b++){
    struct ysf_ambe a;
    ysf_dn_voice(&a,r->bits,b);
    good += memcmp(a.bits,f->dn[b],49) == 0;
    Dn_frames[a.errors]++;
    Dn_protected_wrong[a.errors] += memcmp(a.bits,f->dn[b],27) != 0;
    Dn_wrong[a.errors] += memcmp(a.bits,f->dn[b],49) != 0;
  }
  u->voice_ok[i] = good;
}
static void on_lock(void *arg,bool locked){
  struct run *u = arg;
  u->locks += locked;
}

// For the carrier test: frames and lock changes counted
struct counted { int frames,locks,losses; double lost_at; struct ysf_rx *rx; };
static void count_frame(void *arg,struct ysf_received const *r){
  (void)r;
  ((struct counted *)arg)->frames++;
}
static void count_lock(void *arg,bool locked){
  struct counted *c = arg;
  if(locked)
    c->locks++;
  else
    c->losses++;
}

static void text(uint8_t *out,char const *s,int n){
  memset(out,' ',(size_t)n);
  memcpy(out,s,strlen(s) < (size_t)n ? strlen(s) : (size_t)n);
}

static void build(struct run *u,struct gen_rng *rng){
  for(int i=0; i < Frames; i++){
    struct gen_frame *f = &u->sent[i];
    memset(f,0,sizeof *f);
    int const fi = i == 0 ? 0 : i == Frames - 1 ? 2 : 1;
    int const fn = i == 0 || i == Frames - 1 ? 0 : (i - 1) % 7;
    f->fich = gen_fich(fi,0,fn,6,2,(int)(gen_next(rng) % 100));
    text(f->csd[0],"**********N0CALL",20);
    text(f->csd[1],"N0CALL    N0CALL",20);
    for(int k=0; k < 10; k++)
      f->dch[k] = (uint8_t)gen_next(rng);
    for(int b=0; b < 5; b++)
      for(int k=0; k < 49; k++)
        f->dn[b][k] = gen_next(rng) & 1;
  }
}

// One transmission through a fresh receiver
static void run(struct run *u,struct gen_mod_config const *c,uint64_t seed){
  struct gen_rng rng = { seed | 1 };
  memset(u,0,sizeof *u);
  build(u,&rng);
  static int8_t symbols[Frames * GEN_FRAME];
  for(int i=0; i < Frames; i++)
    gen_build(&u->sent[i],symbols + i * GEN_FRAME);
  long n = 0;
  float complex *iq = gen_modulate(c,symbols,Frames * GEN_FRAME,&n);
  u->start = c->start;
  u->symbol = 1.0 / (4800.0 * (1.0 + c->ppm * 1e-6));
  struct ysf_rx_config config;
  ysf_rx_config_defaults(&config);
  struct ysf_rx *rx = create_ysf_rx(&config);
  ysf_rx_set_frame_handler(rx,on_frame,u);
  ysf_rx_set_lock_handler(rx,on_lock,u);
  for(long i=0; i < n; i += 384)
    ysf_rx_samples(rx,iq + i,(int)(n - i < 384 ? n - i : 384));
  delete_ysf_rx(rx);
  free(iq);
}
static int sum(int const *v){
  int s = 0;
  for(int i=0; i < Frames; i++)
    s += v[i];
  return s;
}

static struct gen_mod_config base(void){
  struct gen_mod_config c = {
    .samprate = YSF_RX_SAMPRATE,
    .deviation = 2700,
    .start = 0.3,
    .tail = 0.6,
    .esn0_db = 300,
    .seed = 7,
  };
  return c;
}

static void checks_run(void){
  static struct run u;
  // Clean, and with what the framer must take in its stride
  struct {
    char const *name;
    double carrier,ppm,deviation,esn0;
  } const cases[] = {
    { "clean", 0, 0, 2700, 300 },
    { "carrier +1500 Hz", 1500, 0, 2700, 300 },
    { "carrier -1500 Hz", -1500, 0, 2700, 300 },
    { "clock +100 ppm", 0, 100, 2700, 300 },
    { "clock -100 ppm", 0, -100, 2700, 300 },
    { "deviation 1800 Hz", 0, 0, 1800, 300 },
    { "deviation 3000 Hz", 0, 0, 3000, 300 },
    { "deviation 1350 Hz (narrow)", 0, 0, 1350, 300 },
    { "deviation 1100 Hz", 0, 0, 1100, 300 },
    { "narrow, 18 dB", 0, 0, 1350, 18 },
    { "12 dB, +500 Hz, 30 ppm", 500, 30, 2600, 12 },
  };
  for(size_t k=0; k < sizeof cases / sizeof cases[0]; k++){
    struct gen_mod_config c = base();
    c.carrier = cases[k].carrier;
    c.ppm = cases[k].ppm;
    c.deviation = cases[k].deviation;
    c.esn0_db = cases[k].esn0;
    c.seed = 100 + k;
    run(&u,&c,1000 + k);
    int const fich = sum(u.fich_ok), data = sum(u.data_ok), voice = sum(u.voice_ok);
    printf("%-24s FICH %2d/%d data %2d/%d voice %3d/%d locks %d carrier %+.0f deviation %.0f\n",cases[k].name,
           fich,Frames,data,Frames,voice,5 * (Frames - 2),u.locks,u.carrier[Frames / 2],u.deviation[Frames / 2]);
    CHECK(fich == Frames && data == Frames,"%s: FICH %d data %d of %d",cases[k].name,fich,data,Frames);
    // (22 of a DN voice frame's 49 bits are sent once, unprotected: at 12 dB about 4 % of frames have an
    // error there, ysf-rx noise)
    int const voice_need = cases[k].esn0 > 200 ? 5 * (Frames - 2) : 5 * (Frames - 2) * 95 / 100;
    CHECK(voice >= voice_need,"%s: voice %d of %d",cases[k].name,voice,5 * (Frames - 2));
    CHECK(u.locks == 1,"%s: %d locks",cases[k].name,u.locks);
    CHECK(u.extra == 0 && u.fich_wrong == 0 && u.data_wrong == 0,"%s: %d extra frames, %d wrong FICH, %d wrong data",
          cases[k].name,u.extra,u.fich_wrong,u.data_wrong);
    CHECK(fabsf(u.carrier[Frames / 2] - (float)cases[k].carrier) < 50,"%s: carrier read %.0f Hz",cases[k].name,u.carrier[Frames / 2]);
    CHECK(fabsf(u.deviation[Frames / 2] / (float)cases[k].deviation - 1.0f) < 0.1f,"%s: deviation read %.0f Hz",
          cases[k].name,u.deviation[Frames / 2]);
  }
  // In noise: the FICH at 8 and 10 dB Es/N0 (ysf-rx noise: about 0.91 and 1.00)
  for(int db=8; db <= 10; db += 2){
    struct gen_mod_config c = base();
    c.esn0_db = db;
    int fich = 0, total = 0;
    for(int t=0; t < 4; t++){
      c.seed = 200 + (uint64_t)t;
      run(&u,&c,2000 + (uint64_t)t);
      fich += sum(u.fich_ok);
      total += Frames;
      CHECK(u.fich_wrong == 0 && u.data_wrong == 0,"%d dB: %d wrong FICH, %d wrong data",db,u.fich_wrong,u.data_wrong);
    }
    printf("%d dB: FICH %d/%d\n",db,fich,total);
    CHECK(fich >= total * (db == 8 ? 80 : 98) / 100,"%d dB: FICH %d of %d",db,fich,total);
  }
  // Three DN frames, then 3 s of an unmodulated carrier on an inner symbol's frequency (+800 Hz): the
  // lock goes within YSF_LOSS_FRAMES frames, as after the end of a transmission
  {
    static int8_t symbols[33 * GEN_FRAME];
    struct gen_rng rng = { 77 };
    memset(&u,0,sizeof u);
    build(&u,&rng);
    for(int i=0; i < 3; i++)
      gen_build(&u.sent[1 + i],symbols + i * GEN_FRAME);
    for(int i=3 * GEN_FRAME; i < 33 * GEN_FRAME; i++)
      symbols[i] = +1;
    struct gen_mod_config c = base();
    c.tail = 0.1;
    long n = 0;
    float complex *iq = gen_modulate(&c,symbols,33 * GEN_FRAME,&n);
    struct ysf_rx_config config;
    ysf_rx_config_defaults(&config);
    struct ysf_rx *rx = create_ysf_rx(&config);
    struct counted carrier = { .rx = rx };
    ysf_rx_set_frame_handler(rx,count_frame,&carrier);
    ysf_rx_set_lock_handler(rx,count_lock,&carrier);
    for(long i=0; i < n; i += 384){
      ysf_rx_samples(rx,iq + i,(int)(n - i < 384 ? n - i : 384));
      if(carrier.losses > 0 && carrier.lost_at == 0)
        carrier.lost_at = ysf_rx_signal_time(rx);
    }
    printf("carrier: %d frames delivered, %d locks, %d losses, lost at %.2f s\n",carrier.frames,carrier.locks,
           carrier.losses,carrier.lost_at);
    CHECK(carrier.locks == 1 && carrier.losses == 1,"carrier: %d locks, %d losses",carrier.locks,carrier.losses);
    CHECK(carrier.frames <= 3 + YSF_LOSS_FRAMES,"carrier: %d frames delivered",carrier.frames);
    CHECK(carrier.lost_at > 0 && carrier.lost_at < c.start + 0.3 + (YSF_LOSS_FRAMES + 1) * 0.1 + 0.1,"carrier: lost at %.2f s",
          carrier.lost_at);
    delete_ysf_rx(rx);
    free(iq);
  }
  // Noise alone: no frame
  {
    struct ysf_rx_config config;
    ysf_rx_config_defaults(&config);
    struct ysf_rx *rx = create_ysf_rx(&config);
    memset(&u,0,sizeof u);
    u.start = -1e9;
    u.symbol = 1.0 / 4800;
    ysf_rx_set_frame_handler(rx,on_frame,&u);
    ysf_rx_set_lock_handler(rx,on_lock,&u);
    struct gen_rng rng = { 99 };
    float complex block[384];
    int const seconds = 60;
    for(int k=0; k < seconds * 50; k++){
      for(int i=0; i < 384; i++)
        block[i] = (float complex)(gen_gauss(&rng) + I * gen_gauss(&rng));
      ysf_rx_samples(rx,block,384);
    }
    struct ysf_rx_status st;
    ysf_rx_get_status(rx,&st);
    printf("noise, %d s: %llu candidates, %d locks, %d frames with a FICH\n",seconds,(unsigned long long)st.framer.candidates,u.locks,u.extra);
    CHECK(u.locks == 0 && u.extra == 0,"noise: %d locks, %d frames",u.locks,u.extra);
    delete_ysf_rx(rx);
  }
}

static void noise_sweep(int n){
  static struct run u;
  for(double db = 4; db <= 14; db += 1){
    struct gen_mod_config c = base();
    c.esn0_db = db;
    int fich = 0, data = 0, voice = 0;
    memset(Dn_frames,0,sizeof Dn_frames);
    memset(Dn_protected_wrong,0,sizeof Dn_protected_wrong);
    memset(Dn_wrong,0,sizeof Dn_wrong);
    for(int t=0; t < n; t++){
      c.seed = 300 + (uint64_t)t;
      run(&u,&c,3000 + (uint64_t)t);
      fich += sum(u.fich_ok);
      data += sum(u.data_ok);
      voice += sum(u.voice_ok);
    }
    printf("%4.1f dB: FICH %.3f data %.3f voice frames %.3f\n",db,(double)fich / (n * Frames),(double)data / (n * Frames),
           (double)voice / (n * 5 * (Frames - 2)));
    // A threshold on the count: the share of DN frames above it (which the vocoder would repeat), and
    // the share of those below it with a wrong bit among the 27 / the 49 (which it would play)
    long total = 0;
    for(int e=0; e < 28; e++)
      total += Dn_frames[e];
    printf("  DN frames %ld; count > t: repeated, and of the rest wrong in the 27 / the 49\n",total);
    for(int t=1; t <= 9; t++){
      long above = 0, pw = 0, aw = 0, below = 0;
      for(int e=0; e < 28; e++){
        if(e > t)
          above += Dn_frames[e];
        else {
          below += Dn_frames[e];
          pw += Dn_protected_wrong[e];
          aw += Dn_wrong[e];
        }
      }
      printf("  t %d: repeated %.4f, played wrong %.4f / %.4f\n",t,total ? (double)above / total : 0.0,
             below ? (double)pw / below : 0.0,below ? (double)aw / below : 0.0);
    }
  }
}

int main(int argc,char *argv[]){
  if(argc == 3 && strcmp(argv[1],"noise") == 0){
    noise_sweep(atoi(argv[2]));
    return 0;
  }
  checks_run();
  printf("%s: %d checks, %d failed\n",failures ? "FAILED" : "passed",checks,failures);
  return failures != 0;
}
