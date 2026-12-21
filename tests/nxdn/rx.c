// test_rx: nxdnrx.c and the framer on signals from the generator (gen/nxdngen.c, written from 1-A)
//   test_rx checks              generator self-checks, clean signals at both rates (pass/fail)
//   test_rx noise RATE TRIALS   Es/N0 sweep (control channel and traffic), TRIALS frames a point
//   test_rx offset RATE TRIALS  carrier offset sweep, clean and at 12 dB
//   test_rx misc RATE TRIALS    level, clock error, timing
//   test_rx filter RATE TRIALS  the receive lowpass: cutoff, taps, rolloff
//   test_rx first RATE TRIALS   first-frame recovery on a fresh receiver, by Es/N0
//   test_rx false RATE SECONDS SEED   noise only: frames and CRC passes delivered
//   test_rx speed RATE          seconds of signal a second
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "nxdngen.h"
#include "nxdnrx.h"

static int failures = 0, checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; if(failures < 60){ printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } } while(0)

// ---------------- a stream of generated frames through a receiver ----------------

enum { Max_frames = 4096 };
struct run {
  int rate;
  int nframes;
  int8_t *symbols;            // nframes * 192
  struct gen_sent *sent;
  double t0;                  // the first frame's first symbol, seconds from the first sample (nominal clock)
  double frame_seconds;
  // results by sent frame
  bool delivered[Max_frames];
  bool block_ok[Max_frames];  // main block CRC passed and its bits are the ones sent
  bool block_wrong[Max_frames]; // CRC passed with other bits
  int facch_ok[Max_frames], facch_wrong[Max_frames];
  int voice_errors[Max_frames], voice_bits[Max_frames];
  double time_error[Max_frames], carrier[Max_frames], deviation[Max_frames];
  int extra;                  // delivered frames that match no sent frame
  int locks, losses;
  int ndelivered;             // every delivered frame, in order: its number and whether its block passed
  uint64_t number[Max_frames];
  bool crc[Max_frames];
  struct nxdn_rx *rx;
};

static void on_frame(void *arg,struct nxdn_received const *r){
  struct run *u = arg;
  if(u->ndelivered < Max_frames){
    u->number[u->ndelivered] = r->number;
    u->crc[u->ndelivered++] = r->frame.has_block && r->frame.block.crc_valid;
  }
  double const k = (r->time - u->t0) / u->frame_seconds;
  int const i = (int)lround(k);
  if(i < 0 || i >= u->nframes || fabs(k - i) > 0.25){
    u->extra++;
    return;
  }
  u->delivered[i] = true;
  u->time_error[i] = (k - i) * 192; // symbols
  u->carrier[i] = r->carrier;
  u->deviation[i] = r->deviation;
  struct gen_sent const *s = &u->sent[i];
  struct nxdn_frame const *f = &r->frame;
  if(f->has_block && f->block.crc_valid){
    bool same = memcmp(f->block.bits,s->info[0],(size_t)gen_info_bits(s->chan[0])) == 0;
    u->block_ok[i] = same;
    u->block_wrong[i] = !same;
  }
  int b = 1;
  for(int h=0; h < 2; h++){
    if(s->voice[h]){
      if(f->has_voice[h]){
	int e = 0;
	for(int j=0; j < 144; j++)
	  e += f->voice[h][j] != s->voice_bits[h][j];
	u->voice_errors[i] += e;
	u->voice_bits[i] += 144;
      }
      continue;
    }
    if(b < s->nblocks && s->chan[b] == GEN_FACCH1){
      if(f->has_facch1[h] && f->facch1[h].crc_valid){
	if(memcmp(f->facch1[h].bits,s->info[b],80) == 0)
	  u->facch_ok[i]++;
	else
	  u->facch_wrong[i]++;
      }
      b++;
    }
  }
}
static void on_lock(void *arg,bool locked){
  struct run *u = arg;
  if(locked)
    u->locks++;
  else
    u->losses++;
}

enum stream { CONTROL, TRAFFIC };
// Frames: a control channel (CAC, normal and idle), or a transmission (a header frame with two FACCH1s,
// then superframes of voice, a quarter of them with a FACCH1 half)
static void make_frames(struct run *u,enum stream kind,int nframes,uint64_t seed){
  u->nframes = nframes;
  u->symbols = malloc((size_t)nframes * 192);
  u->sent = calloc((size_t)nframes,sizeof *u->sent);
  struct gen_rng rng = { seed };
  for(int i=0; i < nframes; i++){
    uint8_t lich;
    if(kind == CONTROL)
      lich = (i % 7 == 3) ? GEN_LICH_CAC_OUT_IDLE : GEN_LICH_CAC_OUT;
    else if(i == 0)
      lich = GEN_LICH_SINGLE_OUT;
    else {
      static uint8_t const v[4] = { GEN_LICH_VOICE_OUT, GEN_LICH_VOICE_FACCH2ND_OUT, GEN_LICH_VOICE_OUT, GEN_LICH_VOICE_FACCH1ST_OUT };
      lich = (gen_next(&rng) % 4 == 0) ? v[1 + 2 * (gen_next(&rng) & 1)] : v[0];
    }
    gen_build(lich,&rng,u->symbols + 192 * i,&u->sent[i]);
  }
}

struct signal {
  double esn0;      // > 200: none
  double carrier;
  double level;
  double ppm;
  double timing;    // fraction of a symbol
  double lead;      // seconds of noise (no carrier) ahead
  double tail;
  uint64_t seed;
  struct nxdn_rx_config const *config; // NULL: defaults
  double drop_at;   // seconds after the lead: from the 20 ms block here on, drop_frames frames of samples are lost
  int drop_frames;
  bool restart;     // and the receiver is told (nxdn_rx_restart()) before the next block
};

// Generates and receives; results in u
static void run_signal(struct run *u,struct signal const *g){
  double const fs = nxdn_rx_samprate(u->rate), rs = nxdn_symbol_rate(u->rate);
  struct gen_mod_config mc = {
    .rate = u->rate, .samprate = fs, .level = g->level > 0 ? g->level : 1, .carrier = g->carrier, .ppm = g->ppm,
    .start = g->lead * rs + g->timing, .esn0_db = g->esn0, .phase = 0.3, .seed = g->seed * 7919 + 17,
  };
  struct gen_mod *m = gen_mod_create(&mc);
  u->t0 = mc.start / rs / (1 + g->ppm * 1e-6);
  u->frame_seconds = 192 / rs / (1 + g->ppm * 1e-6);
  struct nxdn_rx_config c;
  if(g->config != NULL)
    c = *g->config;
  else {
    nxdn_rx_config_defaults(&c,u->rate);
    if(getenv("CUTOFF"))
      c.rxfilter_cutoff = (float)atof(getenv("CUTOFF"));
  }
  u->rx = create_nxdn_rx(&c);
  nxdn_rx_set_frame_handler(u->rx,on_frame,u);
  nxdn_rx_set_lock_handler(u->rx,on_lock,u);
  long const lead = (long)(g->lead * fs);
  long const body = gen_mod_samples(m,u->nframes * 192L) - lead;
  long const total = lead + body + (long)(g->tail * fs);
  int const block = (int)(fs * 0.02);
  float complex *x = malloc((size_t)block * sizeof *x);
  long const drop_start = (lead + (long)(g->drop_at * fs)) / block * block;
  long const drop_end = drop_start + g->drop_frames * lround(192 * fs / rs);
  for(long at = 0; at < total; at += block){
    int const n = (int)(total - at < block ? total - at : block);
    if(g->drop_frames > 0 && at >= drop_start && at < drop_end)
      continue;
    if(g->drop_frames > 0 && g->restart && at == drop_end)
      nxdn_rx_restart(u->rx);
    // the carrier is keyed from 10 ms before the first symbol to the end of the last frame's filter
    for(int i=0; i < n; i++){
      long const s = at + i;
      bool const on = s >= lead - (long)(0.01 * fs) && s < lead + body;
      gen_mod_run(m,u->symbols,u->nframes * 192L,s,1,on,x + i);
    }
    nxdn_rx_samples(u->rx,x,n);
  }
  free(x);
  gen_mod_delete(m);
}
static void free_run(struct run *u){
  delete_nxdn_rx(u->rx);
  free(u->symbols);
  free(u->sent);
}

struct tally {
  int frames,delivered,block_ok,block_wrong;
  int facch,facch_ok,facch_wrong;
  long voice_bits,voice_errors;
  double max_time_error,carrier_sum,dev_sum;
  int extra;
};
static void tally(struct tally *t,struct run const *u,int from){
  for(int i=from; i < u->nframes; i++){
    t->frames++;
    t->delivered += u->delivered[i];
    t->block_ok += u->block_ok[i];
    t->block_wrong += u->block_wrong[i];
    for(int b=1; b < u->sent[i].nblocks; b++)
      t->facch++;
    t->facch_ok += u->facch_ok[i];
    t->facch_wrong += u->facch_wrong[i];
    t->voice_bits += u->voice_bits[i];
    t->voice_errors += u->voice_errors[i];
    if(u->delivered[i]){
      if(fabs(u->time_error[i]) > t->max_time_error)
	t->max_time_error = fabs(u->time_error[i]);
      t->carrier_sum += u->carrier[i];
      t->dev_sum += u->deviation[i];
    }
  }
  t->extra += u->extra;
}
static double pct(int a,int b){ return b ? 100.0 * a / b : 0; }

// One point: 'trials' frames in transmissions of 'per' frames
static struct tally point(int rate,enum stream kind,int trials,int per,struct signal g){
  struct tally t;
  memset(&t,0,sizeof t);
  for(int done = 0, k = 0; done < trials; done += per, k++){
    struct run *u = calloc(1,sizeof *u);
    u->rate = rate;
    make_frames(u,kind,per,g.seed * 1000003 + (uint64_t)k);
    struct signal gg = g;
    gg.seed = g.seed * 1000003 + (uint64_t)k;
    run_signal(u,&gg);
    tally(&t,u,0);
    free_run(u);
    free(u);
  }
  return t;
}

// ---------------- checks ----------------

static void generator_checks(void){
  // the transmit filter's area and 3.6's reference: 01 01 11 11 -> +3 +3 -3 -3, a sine at a quarter
  // of the symbol rate of 4 / pi the outer deviation
  double area = 0;
  for(int i=-16 * 64; i <= 16 * 64; i++)
    area += gen_tx_response(i / 64.0) / 64;
  CHECK(fabs(area - 1) < 1e-3,"transmit filter area %.6f",area);
  double peak = 0;
  for(int s=0; s < 64; s++){
    double t = 40 + s / 16.0, y = 0;
    for(int k=0; k < 100; k++){
      static int const seq[4] = { 3, 3, -3, -3 };
      y += seq[k % 4] / 3.0 * gen_tx_response(t - k);
    }
    if(fabs(y) > peak)
      peak = fabs(y);
  }
  CHECK(fabs(peak - 4 / M_PI) < 0.003,"3.6 reference peak %.4f of the outer deviation, 4/pi = %.4f",peak,4 / M_PI);
  printf("transmit filter: area %.5f, 1-A 3.6 reference peak %.4f x outer deviation (4/pi %.4f)\n",area,peak,4 / M_PI);

  // the noise: at 0 dB Es/N0 its power is the carrier's times the samples a symbol
  for(int rate = 4800; rate <= 9600; rate += 4800){
    struct gen_mod_config mc = { .rate = rate, .samprate = nxdn_rx_samprate(rate), .level = 1, .esn0_db = 0, .seed = 5 };
    struct gen_mod *m = gen_mod_create(&mc);
    int8_t none = 0;
    double power = 0;
    for(int i=0; i < 100000; i++){
      float complex x;
      gen_mod_run(m,&none,0,i,1,false,&x);
      power += crealf(x) * crealf(x) + cimagf(x) * cimagf(x);
    }
    power /= 100000;
    CHECK(fabs(power / 4 - 1) < 0.02,"%d: noise power at 0 dB %.3f, not 4",rate,power);
    printf("%d bps: noise power at 0 dB Es/N0 %.3f a sample (4 samples a symbol, unit carrier)\n",rate,power);
    gen_mod_delete(m);
  }
  // every LICH of table 5.2-2 that we build, straight into the frame split: the generator and the
  // decoder were written apart, from the same specification
  static uint8_t const liches[] = { GEN_LICH_CAC_OUT, GEN_LICH_CAC_OUT_IDLE, GEN_LICH_VOICE_OUT, GEN_LICH_VOICE_FACCH2ND_OUT,
    GEN_LICH_VOICE_FACCH1ST_OUT, GEN_LICH_VOICE_FACCH_OUT, GEN_LICH_SINGLE_OUT, GEN_LICH_UDCH_OUT, GEN_LICH_IDLE_OUT,
    GEN_RDCH(GEN_LICH_VOICE_OUT), GEN_RTCH_C(GEN_LICH_VOICE_FACCH_OUT), 0x18 /* long CAC in */, 0x08 /* short CAC in */ };
  struct gen_rng rng = { 99 };
  for(size_t l=0; l < sizeof liches; l++){
    for(int trial=0; trial < 50; trial++){
      int8_t sym[192];
      struct gen_sent s;
      gen_build(liches[l],&rng,sym,&s);
      float lv[192];
      for(int i=0; i < 192; i++)
	lv[i] = sym[i];
      struct nxdn_frame f;
      nxdn_split_frame(&f,lv);
      CHECK(f.lich.value == liches[l] && f.lich.parity_valid,"LICH %02X read %02X",liches[l],f.lich.value);
      CHECK(f.has_block && f.block.crc_valid && memcmp(f.block.bits,s.info[0],(size_t)gen_info_bits(s.chan[0])) == 0,
	    "LICH %02X main block",liches[l]);
      int b = 1;
      for(int h=0; h < 2; h++){
	CHECK(f.has_voice[h] == s.voice[h],"LICH %02X half %d voice",liches[l],h);
	if(s.voice[h])
	  CHECK(memcmp(f.voice[h],s.voice_bits[h],144) == 0,"LICH %02X half %d voice bits",liches[l],h);
	else if(b < s.nblocks){
	  CHECK(f.has_facch1[h] && f.facch1[h].crc_valid && memcmp(f.facch1[h].bits,s.info[b],80) == 0,
		"LICH %02X half %d FACCH1",liches[l],h);
	  b++;
	}
      }
    }
  }
}

static void clean_checks(int rate){
  struct signal g = { .esn0 = 999, .carrier = 420, .level = 1, .ppm = -20, .timing = 0.4, .lead = 0.2, .tail = 0.6, .seed = 1 };
  for(int kind = CONTROL; kind <= TRAFFIC; kind++){
    struct run *u = calloc(1,sizeof *u);
    u->rate = rate;
    make_frames(u,kind,60,(uint64_t)rate + (uint64_t)kind);
    run_signal(u,&g);
    struct tally t;
    memset(&t,0,sizeof t);
    tally(&t,u,0);
    char const *name = kind == CONTROL ? "control" : "traffic";
    CHECK(t.delivered == 60 && t.block_ok == 60 && t.extra == 0,"%d %s: %d of 60 delivered, %d blocks, %d extra",rate,name,t.delivered,t.block_ok,t.extra);
    CHECK(t.facch_ok == t.facch && t.voice_errors == 0,"%d %s: FACCH1 %d/%d, voice errors %ld",rate,name,t.facch_ok,t.facch,t.voice_errors);
    CHECK(u->delivered[0],"%d %s: the first frame",rate,name);
    CHECK(t.max_time_error < 0.02,"%d %s: time error %.3f symbols",rate,name,t.max_time_error);
    double const cf = t.delivered ? t.carrier_sum / t.delivered : 0, dev = t.delivered ? t.dev_sum / t.delivered : 0;
    CHECK(fabs(cf - 420) < 10,"%d %s: carrier %.1f",rate,name,cf);
    CHECK(fabs(dev / nxdn_outer_deviation(rate) - 0.955) < 0.02,"%d %s: deviation %.1f",rate,name,dev);
    CHECK(u->locks == 1 && u->losses == 1,"%d %s: locks %d losses %d",rate,name,u->locks,u->losses);
    if(getenv("DEBUG")){
      for(int i=0; i < 60; i++)
	printf("%c",u->delivered[i] ? (u->block_ok[i] ? '+' : 'x') : '.');
      printf("\n");
    }
    printf("%d bps %s, clean, +420 Hz, -20 ppm: %d/60 frames, blocks %d, FACCH1 %d/%d, time error <= %.3f symbols, carrier %.1f Hz, outer deviation %.1f Hz\n",
	   rate,name,t.delivered,t.block_ok,t.facch_ok,t.facch,t.max_time_error,cf,dev);
    free_run(u);
    free(u);
  }
  // non-finite input is counted and does not stop the receiver
  struct nxdn_rx_config c;
  nxdn_rx_config_defaults(&c,rate);
  struct nxdn_rx *rx = create_nxdn_rx(&c);
  float complex bad[100];
  for(int i=0; i < 100; i++)
    bad[i] = i % 3 ? NAN : INFINITY;
  nxdn_rx_samples(rx,bad,100);
  struct nxdn_rx_status st;
  nxdn_rx_get_status(rx,&st);
  CHECK(st.nonfinite == 100 && isfinite(nxdn_rx_frequency_offset(rx)),"non-finite input: %llu counted",(unsigned long long)st.nonfinite);
  delete_nxdn_rx(rx);
  struct run *u = calloc(1,sizeof *u);
  u->rate = rate;
  make_frames(u,CONTROL,30,5);
  run_signal(u,&g);
  int n = 0;
  for(int i=0; i < 30; i++)
    n += u->block_ok[i];
  CHECK(n == 30,"%d after non-finite input: %d of 30",rate,n);
  free_run(u);
  free(u);
}

static void noise_sweep(int rate,int trials){
  printf("%d bps, Es/N0 sweep, %d frames a point (control: CAC blocks right; traffic: SACCH, FACCH1, voice bit errors)\n",rate,trials);
  printf("  Es/N0  ctl delivered  CAC ok  wrong | trf delivered  SACCH ok  FACCH1 ok   voice BER\n");
  static double const pts[] = { 2, 4, 6, 8, 10, 12, 14, 16, 20, 30 };
  for(size_t p=0; p < sizeof pts / sizeof pts[0]; p++){
    struct signal g = { .esn0 = pts[p], .carrier = 150, .level = 1, .ppm = 5, .timing = 0.3, .lead = 0.1, .tail = 0.15, .seed = 100 + p };
    struct tally c = point(rate,CONTROL,trials,50,g);
    struct tally t = point(rate,TRAFFIC,trials,50,g);
    printf("  %4.0f   %6.1f %%     %6.1f %% %4d  |    %6.1f %%   %6.1f %%   %6.1f %%   %.2e\n",pts[p],pct(c.delivered,c.frames),
	   pct(c.block_ok,c.frames),c.block_wrong,pct(t.delivered,t.frames),pct(t.block_ok,t.frames),pct(t.facch_ok,t.facch),
	   t.voice_bits ? (double)t.voice_errors / t.voice_bits : 0);
  }
}

static void offset_sweep(int rate,int trials){
  printf("%d bps, carrier offset sweep, %d frames a point: CAC blocks right (control channel), clean and 12 dB Es/N0\n",rate,trials);
  double const step = rate == 9600 ? 500 : 250, max = rate == 9600 ? 4000 : 2500;
  for(double cf = -max; cf <= max + 1; cf += step){
    struct signal g = { .esn0 = 999, .carrier = cf, .level = 1, .ppm = 0, .timing = 0.1, .lead = 0.1, .tail = 0.15, .seed = 7 };
    struct tally a = point(rate,CONTROL,trials,50,g);
    g.esn0 = 12;
    struct tally b = point(rate,CONTROL,trials,50,g);
    printf("  %+6.0f Hz  clean %6.1f %%  12 dB %6.1f %%  carrier read %+7.1f Hz\n",cf,pct(a.block_ok,a.frames),pct(b.block_ok,b.frames),
	   a.delivered ? a.carrier_sum / a.delivered : NAN);
  }
}

static void misc_sweep(int rate,int trials){
  printf("%d bps, level, clock and timing at 12 dB Es/N0, %d frames a point: CAC blocks right\n",rate,trials);
  static double const levels[] = { 0.55, 0.7, 0.85, 1.0, 1.15, 1.3, 1.45 };
  for(size_t i=0; i < sizeof levels / sizeof levels[0]; i++){
    struct signal g = { .esn0 = 12, .carrier = 0, .level = levels[i], .timing = 0.2, .lead = 0.1, .tail = 0.15, .seed = 11 };
    struct tally t = point(rate,CONTROL,trials,50,g);
    printf("  level %.2f: %6.1f %%, deviation read %.0f Hz\n",levels[i],pct(t.block_ok,t.frames),t.delivered ? t.dev_sum / t.delivered : NAN);
  }
  static double const ppms[] = { -200, -100, -50, 0, 50, 100, 200 };
  for(size_t i=0; i < sizeof ppms / sizeof ppms[0]; i++){
    struct signal g = { .esn0 = 12, .carrier = 0, .level = 1, .ppm = ppms[i], .timing = 0.2, .lead = 0.1, .tail = 0.15, .seed = 12 };
    struct tally t = point(rate,CONTROL,trials,100,g);
    printf("  clock %+4.0f ppm: %6.1f %% (transmissions of 100 frames)\n",ppms[i],pct(t.block_ok,t.frames));
  }
  for(double tm = 0; tm < 1; tm += 0.25){
    struct signal g = { .esn0 = 12, .carrier = 0, .level = 1, .timing = tm, .lead = 0.1, .tail = 0.15, .seed = 13 };
    struct tally t = point(rate,CONTROL,trials,50,g);
    printf("  timing %.2f symbol: %6.1f %%\n",tm,pct(t.block_ok,t.frames));
  }
}

// The receive lowpass ahead of the discriminator: cutoff, taps, rolloff, at 8, 10 and 12 dB Es/N0
static void filter_sweep(int rate,int trials){
  printf("%d bps, receive lowpass sweep, %d frames a point: CAC blocks right at 8 / 10 / 12 dB Es/N0, and clean at the largest offset\n",rate,trials);
  static double const cut96[] = { 3500, 4000, 4500, 5000, 5500, 6500, 8000 };
  static double const cut48[] = { 1600, 2000, 2400, 2800, 3200, 3800 };
  double const *cuts = rate == 9600 ? cut96 : cut48;
  int const ncuts = rate == 9600 ? 7 : 6;
  static double const rolloffs[] = { 0.2, 0.4, 0.7 };
  int const taps96[] = { 21, 31, 47 }, taps48[] = { 15, 23, 31 };
  int const *taps = rate == 9600 ? taps96 : taps48;
  for(int t=0; t < 3; t++)
    for(int r=0; r < 3; r++)
      for(int k=0; k < ncuts; k++){
	struct nxdn_rx_config c;
	nxdn_rx_config_defaults(&c,rate);
	c.rxfilter_cutoff = (float)cuts[k];
	c.rxfilter_taps = taps[t];
	c.rxfilter_rolloff = (float)rolloffs[r];
	if(c.rxfilter_cutoff * (1 + c.rxfilter_rolloff) >= nxdn_rx_samprate(rate) / 2 * 1.02)
	  continue;
	double ok[3];
	for(int e=0; e < 3; e++){
	  struct signal g = { .esn0 = 8 + 2 * e, .carrier = 200, .level = 1, .timing = 0.2, .lead = 0.1, .tail = 0.15, .seed = 21, .config = &c };
	  struct tally a = point(rate,CONTROL,trials,50,g);
	  ok[e] = pct(a.block_ok,a.frames);
	}
	struct signal g = { .esn0 = 999, .carrier = rate == 9600 ? 2500 : 1500, .level = 1, .timing = 0.2, .lead = 0.1, .tail = 0.15, .seed = 22, .config = &c };
	struct tally b = point(rate,CONTROL,trials / 4,50,g);
	printf("  cutoff %5.0f taps %2d rolloff %.1f: %6.1f %% %6.1f %% %6.1f %%   clean at %+.0f Hz %6.1f %%\n",cuts[k],taps[t],rolloffs[r],ok[0],ok[1],ok[2],
	       g.carrier,pct(b.block_ok,b.frames));
	fflush(stdout);
      }
}

// A fresh receiver for each transmission: is its first frame delivered and right?
static void first_frame(int rate,int trials){
  printf("%d bps, first frame on a fresh receiver, %d transmissions a point (header frame: two FACCH1s; then voice)\n",rate,trials);
  printf("  Es/N0  first delivered  first FACCH1 both ok  | later frames delivered  later SACCH ok\n");
  static double const pts[] = { 6, 8, 10, 12, 16, 30 };
  for(size_t p=0; p < sizeof pts / sizeof pts[0]; p++){
    int first = 0, first_ok = 0;
    struct tally later;
    memset(&later,0,sizeof later);
    for(int k=0; k < trials; k++){
      struct run *u = calloc(1,sizeof *u);
      u->rate = rate;
      make_frames(u,TRAFFIC,8,(uint64_t)(p * 100000 + k));
      struct gen_rng r = { (uint64_t)(p * 100000 + k) };
      struct signal g = { .esn0 = pts[p], .carrier = (gen_uniform(&r) - 0.5) * (rate == 9600 ? 1000 : 500), .level = 0.9 + 0.2 * gen_uniform(&r),
	.ppm = (gen_uniform(&r) - 0.5) * 20, .timing = gen_uniform(&r), .lead = 0.05 + 0.2 * gen_uniform(&r), .tail = 0.1,
	.seed = (uint64_t)(p * 100000 + k) };
      run_signal(u,&g);
      first += u->delivered[0];
      first_ok += u->facch_ok[0] == 2;
      tally(&later,u,1);
      free_run(u);
      free(u);
    }
    printf("  %4.0f   %6.1f %%          %6.1f %%             |      %6.1f %%           %6.1f %%\n",pts[p],pct(first,trials),pct(first_ok,trials),
	   pct(later.delivered,later.frames),pct(later.block_ok,later.frames));
  }
}

struct false_count {
  long frames,crc,locks;
  long by_kind[NXDN_KIND_RESERVED + 1];
};
static void on_false(void *arg,struct nxdn_received const *r){
  struct false_count *c = arg;
  c->frames++;
  c->by_kind[r->frame.kind]++;
  bool crc = r->frame.has_block && r->frame.block.crc_valid;
  for(int h=0; h < 2; h++)
    crc = crc || (r->frame.has_facch1[h] && r->frame.facch1[h].crc_valid);
  c->crc += crc;
  printf("  false frame at %.3f s: %s lich %02X level error %.2f%s\n",r->time,nxdn_kind_name(r->frame.kind),r->frame.lich.value,r->level_error,crc ? " CRC passed" : "");
}
static void on_false_lock(void *arg,bool locked){
  struct false_count *c = arg;
  c->locks += locked;
}
static void false_frames(int rate,double seconds,uint64_t seed){
  double const fs = nxdn_rx_samprate(rate);
  struct nxdn_rx_config c;
  nxdn_rx_config_defaults(&c,rate);
  struct nxdn_rx *rx = create_nxdn_rx(&c);
  struct false_count fc;
  memset(&fc,0,sizeof fc);
  nxdn_rx_set_frame_handler(rx,on_false,&fc);
  nxdn_rx_set_lock_handler(rx,on_false_lock,&fc);
  struct gen_rng rng = { seed };
  int const block = (int)(fs * 0.02);
  float complex *x = malloc((size_t)block * sizeof *x);
  long const total = (long)(seconds * fs);
  for(long at = 0; at < total; at += block){
    for(int i=0; i < block; i++)
      x[i] = (float)gen_gauss(&rng) + I * (float)gen_gauss(&rng);
    nxdn_rx_samples(rx,x,block);
  }
  struct nxdn_rx_status st;
  nxdn_rx_get_status(rx,&st);
  printf("%d bps noise, %.1f hours (seed %llu): %ld frames delivered (%ld with a CRC passed), %ld locks, %llu candidates\n",rate,seconds / 3600,
	 (unsigned long long)seed,fc.frames,fc.crc,fc.locks,(unsigned long long)st.framer.candidates);
  free(x);
  delete_nxdn_rx(rx);
}

static void speed(int rate){
  struct signal g = { .esn0 = 15, .carrier = 100, .level = 1, .lead = 0.1, .tail = 0.1, .seed = 3 };
  struct run *u = calloc(1,sizeof *u);
  u->rate = rate;
  make_frames(u,CONTROL,250,1);
  // generate first, then time the receiver alone
  double const fs = nxdn_rx_samprate(rate), rs = nxdn_symbol_rate(rate);
  struct gen_mod_config mc = { .rate = rate, .samprate = fs, .level = 1, .carrier = 100, .start = 0.1 * rs, .esn0_db = 15, .seed = 3 };
  struct gen_mod *m = gen_mod_create(&mc);
  long const total = gen_mod_samples(m,250 * 192L);
  float complex *x = malloc((size_t)total * sizeof *x);
  gen_mod_run(m,u->symbols,250 * 192L,0,(int)total,true,x);
  struct nxdn_rx_config c;
  nxdn_rx_config_defaults(&c,rate);
  clock_t const start = clock();
  int reps = 0;
  while((double)(clock() - start) / CLOCKS_PER_SEC < 3){
    struct nxdn_rx *rx = create_nxdn_rx(&c);
    for(long at = 0; at < total; at += 384)
      nxdn_rx_samples(rx,x + at,(int)(total - at < 384 ? total - at : 384));
    delete_nxdn_rx(rx);
    reps++;
  }
  double const cpu = (double)(clock() - start) / CLOCKS_PER_SEC;
  printf("%d bps: %.0f seconds of signal a second of CPU\n",rate,reps * total / fs / cpu);
  (void)g;
  free(x);
  gen_mod_delete(m);
  free(u->symbols);
  free(u->sent);
  free(u);
}

// Lost samples: a gap of three whole frames, without and with nxdn_rx_restart()
static void restart_checks(int rate){
  for(int restart = 0; restart < 2; restart++){
    struct signal g = { .esn0 = 999, .carrier = 300, .level = 1, .timing = 0.4, .lead = 0.2, .tail = 0.6, .seed = 3,
			.drop_at = 20 * 192 / nxdn_symbol_rate(rate), .drop_frames = 3, .restart = restart };
    struct run *u = calloc(1,sizeof *u);
    u->rate = rate;
    make_frames(u,TRAFFIC,60,(uint64_t)rate + 11);
    run_signal(u,&g);
    int ok = 0, jumps = 0;
    for(int i=0; i < u->ndelivered; i++){
      ok += u->crc[i];
      if(i > 0 && u->number[i] != u->number[i-1] + 1)
	jumps++;
    }
    if(!restart){
      // the hazard: the lock holds, and the frames either side of the gap look consecutive
      CHECK(u->locks == 1 && jumps == 0,"%d gap without restart: locks %d, number jumps %d",rate,u->locks,jumps);
    } else {
      CHECK(u->locks == 2 && u->losses == 2,"%d gap with restart: locks %d losses %d",rate,u->locks,u->losses);
      CHECK(jumps == 1,"%d gap with restart: frame numbers jump once (%d)",rate,jumps);
      CHECK(ok >= 55,"%d gap with restart: %d frames read",rate,ok);
    }
    printf("%d bps, 3 frames lost, %s: %d frames read, locks %d, losses %d, number jumps %d\n",rate,
	   restart ? "restart" : "no restart",ok,u->locks,u->losses,jumps);
    free_run(u);
    free(u);
  }
  // restart when not locked does nothing to tell
  struct nxdn_rx_config c;
  nxdn_rx_config_defaults(&c,rate);
  struct nxdn_rx *rx = create_nxdn_rx(&c);
  int changes = 0;
  struct run dummy;
  memset(&dummy,0,sizeof dummy);
  nxdn_rx_set_lock_handler(rx,on_lock,&dummy);
  nxdn_rx_restart(rx);
  changes = dummy.locks + dummy.losses;
  CHECK(changes == 0 && !nxdn_rx_locked(rx),"%d restart while unlocked: %d lock changes",rate,changes);
  delete_nxdn_rx(rx);
}

int main(int argc,char **argv){
  char const *mode = argc > 1 ? argv[1] : "checks";
  int const rate = argc > 2 ? atoi(argv[2]) : 9600;
  if(strcmp(mode,"checks") == 0){
    generator_checks();
    clean_checks(9600);
    clean_checks(4800);
    restart_checks(9600);
    restart_checks(4800);
    printf("%s: %d checks, %d failed\n",failures ? "FAILED" : "ALL PASS",checks,failures);
    return failures != 0;
  }
  int const trials = argc > 3 ? atoi(argv[3]) : 1000;
  if(strcmp(mode,"noise") == 0)
    noise_sweep(rate,trials);
  else if(strcmp(mode,"offset") == 0)
    offset_sweep(rate,trials);
  else if(strcmp(mode,"misc") == 0)
    misc_sweep(rate,trials);
  else if(strcmp(mode,"filter") == 0)
    filter_sweep(rate,trials);
  else if(strcmp(mode,"first") == 0)
    first_frame(rate,trials);
  else if(strcmp(mode,"false") == 0)
    false_frames(rate,argc > 3 ? atof(argv[3]) : 3600,argc > 4 ? strtoull(argv[4],NULL,10) : 1);
  else if(strcmp(mode,"speed") == 0)
    speed(rate);
  else {
    fprintf(stderr,"unknown mode %s\n",mode);
    return 2;
  }
  return 0;
}
