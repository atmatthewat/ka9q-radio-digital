// m17-rx: m17rx.c and the framer on transmissions from the generator (m17gen.c): clean, with noise,
// carrier offset, deviation and symbol clock error, joined late, without the EoT, two back to back,
// a packet, and noise alone
//   m17-rx              the checks (pass/fail)
//   m17-rx noise N      Es/N0 sweep, N transmissions a point
// Copyright 2026, Chris Hanson
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "m17rx.h"
#include "m17gen.h"

static int failures = 0,checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; if(failures < 40){ printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } } while(0)

enum { Frames = 75, Max_symbols = 192 * (Frames + 4) * 2 };

struct run {
  uint8_t lsf[30];
  uint8_t payload[Frames][16];
  int first;              // the first frame's number
  double start;           // seconds to the first symbol's centre
  double symbol;          // seconds a symbol, with the clock error
  long frame_symbol;      // the first stream frame's first symbol
  int lsfs,lsf_wrong;
  int ok[Frames];         // frames whose number, payload and LICH came out as sent
  int lich_ok,delivered;
  int extra,eots,eot_wrong,locks,losses,number_wrong;
  bool have_base;
  long number_base;
  float carrier,deviation;
  double max_time_error;  // symbols
  struct m17_packet packet;
  int packets;
};

static void on_frame(void *arg,struct m17_received const *r){
  struct run *u = arg;
  struct m17_frame const *f = &r->frame;
  double const at = (r->time - u->start) / u->symbol; // the frame's first symbol
  if(f->kind == M17_KIND_LSF){
    if(f->lsf_valid && memcmp(f->lsf,u->lsf,30) == 0)
      u->lsfs++;
    else
      u->lsf_wrong++;
    return;
  }
  if(f->kind == M17_KIND_EOT){
    u->eots++;
    if(fabs(at - (u->frame_symbol + 192.0 * Frames)) > 0.5)
      u->eot_wrong++;
    return;
  }
  if(f->kind == M17_KIND_PACKET){
    if(m17_packet_add(&u->packet,f->packet) == M17_PACKET_DONE)
      u->packets++;
    return;
  }
  double const k = (at - u->frame_symbol) / 192.0;
  int const i = (int)lround(k);
  if(f->kind != M17_KIND_STREAM || i < 0 || i >= Frames || fabs(k - i) > 0.01){
    u->extra++;
    return;
  }
  u->delivered++;
  if(fabs(k - i) * 192.0 > u->max_time_error)
    u->max_time_error = fabs(k - i) * 192.0;
  if(!u->have_base){
    u->have_base = true;
    u->number_base = (long)r->number - i;
  }
  if((long)r->number - i != u->number_base)
    u->number_wrong++;
  int const number = u->first + i;
  uint16_t const fn = (uint16_t)(number | (i == Frames - 1 ? 0x8000 : 0));
  bool const lich = f->lich.valid && f->lich.counter == number % 6 && memcmp(f->lich.chunk,u->lsf + 5 * (number % 6),5) == 0;
  u->lich_ok += lich;
  u->ok[i] = lich && f->fn == fn && memcmp(f->payload,u->payload[i],16) == 0;
  u->carrier = r->carrier;
  u->deviation = r->deviation;
}
static void on_lock(void *arg,bool locked){
  struct run *u = arg;
  if(locked)
    u->locks++;
  else
    u->losses++;
}

struct trial {
  double carrier,ppm,esn0_db,deviation;
  double tail;            // seconds of noise after it
  bool preamble,lsf,eot;
  int first;
  uint64_t seed;
};
static struct trial clean(void){
  struct trial const t = { .deviation = 2400, .tail = 0.3, .preamble = true, .lsf = true, .eot = true, .esn0_db = 300,
    .seed = 1 };
  return t;
}

// Two streams and a packet
struct counts { int lsf1,lsf2,plsf,eots,stream,locks; };
struct back_to_back {
  struct counts c;
  uint8_t const *l1,*l2,*pl;
  struct m17_packet *p;
  int packets;
};
static void back_to_back_frame(void *arg,struct m17_received const *r){
  struct back_to_back *x = arg;
  struct m17_frame const *f = &r->frame;
  if(f->kind == M17_KIND_LSF && f->lsf_valid){
    x->c.lsf1 += memcmp(f->lsf,x->l1,30) == 0;
    x->c.lsf2 += memcmp(f->lsf,x->l2,30) == 0;
    x->c.plsf += memcmp(f->lsf,x->pl,30) == 0;
  } else if(f->kind == M17_KIND_EOT)
    x->c.eots++;
  else if(f->kind == M17_KIND_STREAM)
    x->c.stream++;
  else if(f->kind == M17_KIND_PACKET && m17_packet_add(x->p,f->packet) == M17_PACKET_DONE)
    x->packets++;
}
static void back_to_back_lock(void *arg,bool locked){
  struct back_to_back *x = arg;
  x->c.locks += locked;
}

static int count_ok(struct run const *u){
  int n = 0;
  for(int i=0; i < Frames; i++)
    n += u->ok[i];
  return n;
}

static void feed(struct m17_rx *rx,float complex const *iq,long n){
  for(long i=0; i < n; i += 480)
    m17_rx_samples(rx,iq + i,(int)(n - i < 480 ? n - i : 480));
}

static struct m17_rx *receiver(struct run *u){
  struct m17_rx_config config;
  m17_rx_config_defaults(&config);
  struct m17_rx *rx = create_m17_rx(&config);
  m17_rx_set_frame_handler(rx,on_frame,u);
  m17_rx_set_lock_handler(rx,on_lock,u);
  return rx;
}

// One stream transmission through a new receiver
static void transmit(struct run *u,struct trial const *t){
  memset(u,0,sizeof *u);
  struct gen_rng rng = { t->seed | 1 };
  for(int i=0; i < Frames; i++)
    for(int b=0; b < 16; b++)
      u->payload[i][b] = (uint8_t)gen_next(&rng);
  gen_lsf(u->lsf,"@ALL","N0CALL",0x0005,NULL);
  static int8_t symbols[Max_symbols];
  struct gen_stream const s = { .preamble = t->preamble, .lsf = t->lsf, .frames = Frames, .first = t->first,
    .payload = u->payload, .eos = true, .eot = t->eot };
  memcpy((uint8_t *)s.lsf_bytes,u->lsf,30);
  long const nsym = gen_stream(symbols,&s);
  u->first = t->first;
  u->frame_symbol = 192 * ((t->preamble ? 1 : 0) + (t->lsf ? 1 : 0));
  struct gen_mod_config const mc = { .samprate = M17_RX_SAMPRATE, .deviation = t->deviation, .carrier = t->carrier,
    .ppm = t->ppm, .start = 0.2, .tail = t->tail, .esn0_db = t->esn0_db, .seed = t->seed * 7919 + 1 };
  u->start = mc.start;
  u->symbol = 1.0 / (4800.0 * (1.0 + t->ppm * 1e-6));
  long n = 0;
  float complex *iq = gen_modulate(&mc,symbols,nsym,&n);
  struct m17_rx *rx = receiver(u);
  feed(rx,iq,n);
  delete_m17_rx(rx);
  free(iq);
}

static void sweep(int n){
  for(double esn0 = 4; esn0 <= 14; esn0 += 1){
    long ok = 0, lsfs = 0, delivered = 0, lich = 0;
    for(int k=0; k < n; k++){
      struct trial t = clean();
      t.esn0_db = esn0;
      t.seed = (uint64_t)k + 1000;
      struct run u;
      transmit(&u,&t);
      ok += count_ok(&u);
      lsfs += u.lsfs;
      delivered += u.delivered;
      lich += u.lich_ok;
    }
    printf("Es/N0 %4.1f dB: frames %5.1f %% (delivered %5.1f %%, LICH %5.1f %%), LSFs %5.1f %%\n",esn0,100.0 * ok / (n * Frames),
           100.0 * delivered / (n * Frames),100.0 * lich / (n * Frames),100.0 * lsfs / n);
  }
}

int main(int argc,char *argv[]){
  if(argc == 3 && strcmp(argv[1],"noise") == 0){
    sweep(atoi(argv[2]));
    return 0;
  }
  struct run u;
  // Clean
  {
    struct trial const t = clean();
    transmit(&u,&t);
    CHECK(u.lsfs == 1 && u.lsf_wrong == 0,"clean: LSF %d (%d wrong)",u.lsfs,u.lsf_wrong);
    CHECK(count_ok(&u) == Frames && u.extra == 0 && u.number_wrong == 0,"clean: %d frames, %d extra, %d numbered wrong",
          count_ok(&u),u.extra,u.number_wrong);
    CHECK(u.eots == 1 && u.eot_wrong == 0 && u.locks == 1 && u.losses == 1,"clean: EoT %d (%d wrong), locks %d, losses %d",
          u.eots,u.eot_wrong,u.locks,u.losses);
    CHECK(u.max_time_error < 0.1,"clean: frame times within %.3f symbols",u.max_time_error);
    CHECK(fabsf(u.carrier) < 20 && fabsf(u.deviation - 2400) < 2400 * 0.08,"clean: carrier %+.0f Hz, deviation %.0f Hz",
          u.carrier,u.deviation);
    printf("-- clean\n");
  }
  // The specification's tolerances (carrier 1 kHz, clock 100 ppm, deviation 5 %), and beyond
  static double const carriers[] = { -1500, -1000, -400, 400, 1000, 1500 };
  for(size_t i=0; i < sizeof carriers / sizeof carriers[0]; i++){
    struct trial t = clean();
    t.carrier = carriers[i];
    t.seed = 10 + i;
    transmit(&u,&t);
    CHECK(count_ok(&u) == Frames && u.lsfs == 1 && u.eots == 1,"carrier %+.0f Hz: %d frames, LSF %d, EoT %d",carriers[i],
          count_ok(&u),u.lsfs,u.eots);
    CHECK(fabs(u.carrier - carriers[i]) < 30,"carrier %+.0f Hz read as %+.0f",carriers[i],u.carrier);
  }
  static double const ppms[] = { -200, -100, 100, 200 };
  for(size_t i=0; i < sizeof ppms / sizeof ppms[0]; i++){
    struct trial t = clean();
    t.ppm = ppms[i];
    t.seed = 20 + i;
    transmit(&u,&t);
    CHECK(count_ok(&u) == Frames && u.lsfs == 1 && u.eots == 1,"%+.0f ppm: %d frames, LSF %d, EoT %d",ppms[i],count_ok(&u),
          u.lsfs,u.eots);
  }
  static double const deviations[] = { 0.7, 0.95, 1.05, 1.3 };
  for(size_t i=0; i < sizeof deviations / sizeof deviations[0]; i++){
    struct trial t = clean();
    t.deviation = 2400 * deviations[i];
    t.seed = 30 + i;
    transmit(&u,&t);
    CHECK(count_ok(&u) == Frames && u.lsfs == 1 && u.eots == 1,"deviation x %.2f: %d frames, LSF %d, EoT %d",
          deviations[i],count_ok(&u),u.lsfs,u.eots);
    CHECK(fabs(u.deviation / t.deviation - 1) < 0.08,"deviation %.0f read as %.0f",t.deviation,u.deviation);
  }
  printf("-- carrier, clock, deviation\n");

  // Noise: at 10 dB Es/N0 nearly every frame, at 8 dB most (m17-rx noise for the curve)
  {
    int ok10 = 0, ok8 = 0, lsf10 = 0;
    for(int k=0; k < 4; k++){
      struct trial t = clean();
      t.esn0_db = 10;
      t.carrier = 300;
      t.seed = 40 + k;
      transmit(&u,&t);
      ok10 += count_ok(&u);
      lsf10 += u.lsfs;
      CHECK(u.extra == 0 && u.lsf_wrong == 0,"10 dB: %d extra frames, %d wrong LSFs",u.extra,u.lsf_wrong);
      t.esn0_db = 8;
      transmit(&u,&t);
      ok8 += count_ok(&u);
      CHECK(u.lsf_wrong == 0,"8 dB: %d wrong LSFs",u.lsf_wrong);
    }
    CHECK(ok10 >= 4 * Frames * 0.99 && lsf10 >= 3,"10 dB: %d of %d frames, %d LSFs",ok10,4 * Frames,lsf10);
    CHECK(ok8 >= 4 * Frames * 0.70,"8 dB: %d of %d frames",ok8,4 * Frames);
    printf("-- noise: %.1f %% of frames at 10 dB, %.1f %% at 8 dB\n",100.0 * ok10 / (4 * Frames),100.0 * ok8 / (4 * Frames));
  }

  // Joined late: no preamble, no LSF, frame 37 first. Locked on the second frame's sync, with the first
  {
    struct trial t = clean();
    t.preamble = t.lsf = false;
    t.first = 37;
    t.carrier = -600;
    t.seed = 50;
    transmit(&u,&t);
    CHECK(count_ok(&u) == Frames && u.locks == 1 && u.eots == 1,"late: %d frames, %d locks, EoT %d",count_ok(&u),u.locks,
          u.eots);
    printf("-- joined late\n");
  }
  // Without the EoT: the lock lost after the frames stop, nothing more delivered
  {
    struct trial t = clean();
    t.eot = false;
    t.tail = 1.0;
    t.esn0_db = 15;
    t.seed = 60;
    transmit(&u,&t);
    CHECK(count_ok(&u) == Frames && u.extra == 0 && u.eots == 0 && u.locks == 1 && u.losses == 1,
          "no EoT: %d frames, %d extra, %d EoTs, locks %d losses %d",count_ok(&u),u.extra,u.eots,u.locks,u.losses);
    printf("-- without the EoT\n");
  }
  // The EoT with its burst wrecked: still the end, by its pattern. A stream without its EoT and the next
  // transmission's preamble straight after it: the preamble, on its levels, is no frame
  {
    memset(&u,0,sizeof u);
    static int8_t symbols[Max_symbols];
    gen_lsf(u.lsf,"@ALL","N0CALL",0x0005,NULL);
    struct gen_stream s = { .preamble = true, .lsf = true, .frames = Frames, .eos = true, .eot = true, .payload = u.payload };
    memcpy(s.lsf_bytes,u.lsf,30);
    struct gen_rng rng = { 91 };
    for(int i=0; i < Frames; i++)
      for(int b=0; b < 16; b++)
        u.payload[i][b] = (uint8_t)gen_next(&rng);
    long k = gen_stream(symbols,&s);
    for(int i=0; i < 8; i++)
      symbols[k - 192 + i] = (int8_t)-symbols[k - 192 + i];
    u.frame_symbol = 384;
    struct gen_mod_config const mc = { .samprate = M17_RX_SAMPRATE, .deviation = 2400, .start = 0.2, .tail = 0.5,
      .esn0_db = 300, .seed = 92 };
    u.start = mc.start;
    u.symbol = 1.0 / 4800.0;
    long n = 0;
    float complex *iq = gen_modulate(&mc,symbols,k,&n);
    struct m17_rx *rx = receiver(&u);
    feed(rx,iq,n);
    delete_m17_rx(rx);
    free(iq);
    CHECK(count_ok(&u) == Frames && u.eots == 1 && u.eot_wrong == 0 && u.extra == 0 && u.losses == 1,
          "EoT burst wrecked: %d frames, %d EoTs (%d misplaced), %d extra, %d losses",count_ok(&u),u.eots,u.eot_wrong,u.extra,
          u.losses);

    memset(&u,0,sizeof u);
    memcpy(u.lsf,s.lsf_bytes,30);
    memcpy(u.payload,s.payload,sizeof u.payload);
    s.eot = false;
    k = gen_stream(symbols,&s);
    gen_preamble(symbols + k);
    k += 192;
    gen_preamble(symbols + k);
    k += 192;
    u.frame_symbol = 384;
    u.start = mc.start;
    u.symbol = 1.0 / 4800.0;
    iq = gen_modulate(&mc,symbols,k,&n);
    rx = receiver(&u);
    feed(rx,iq,n);
    delete_m17_rx(rx);
    free(iq);
    CHECK(count_ok(&u) == Frames && u.eots == 0 && u.extra == 0 && u.losses == 1,
          "a preamble after a missing EoT: %d frames, %d EoTs, %d extra, %d losses",count_ok(&u),u.eots,u.extra,u.losses);
    printf("-- the EoT by its pattern; a preamble is no frame\n");
  }
  // Two transmissions back to back (the second's preamble right after the first's EoT), then a packet
  {
    memset(&u,0,sizeof u);
    m17_packet_reset(&u.packet);
    static int8_t symbols[Max_symbols];
    uint8_t lsf2[30];
    gen_lsf(lsf2,"@ALL","AB1CD",0x0005,NULL);
    gen_lsf(u.lsf,"@ALL","N0CALL",0x0005,NULL);
    struct gen_stream s = { .preamble = true, .lsf = true, .frames = 20, .eos = true, .eot = true };
    memcpy(s.lsf_bytes,u.lsf,30);
    long k = gen_stream(symbols,&s);
    memcpy(s.lsf_bytes,lsf2,30);
    k += gen_stream(symbols + k,&s);
    static char const sms[] = "\x05" "Packet after two streams";
    uint8_t plsf[30];
    gen_lsf(plsf,"N0CALL","AB1CD",0x0000,NULL);
    k += gen_packet(symbols + k,plsf,(uint8_t const *)sms,(int)sizeof sms);
    struct gen_mod_config const mc = { .samprate = M17_RX_SAMPRATE, .deviation = 2400, .carrier = 200, .start = 0.2,
      .tail = 0.3, .esn0_db = 14, .seed = 70 };
    long n = 0;
    float complex *iq = gen_modulate(&mc,symbols,k,&n);
    // Count LSFs of either source and EoTs by hand: on_frame() knows one transmission's
    struct back_to_back x = { .l1 = u.lsf, .l2 = lsf2, .pl = plsf, .p = &u.packet };
    struct m17_rx_config config;
    m17_rx_config_defaults(&config);
    struct m17_rx *rx = create_m17_rx(&config);
    m17_rx_set_frame_handler(rx,back_to_back_frame,&x);
    m17_rx_set_lock_handler(rx,back_to_back_lock,&x);
    feed(rx,iq,n);
    delete_m17_rx(rx);
    free(iq);
    struct counts const c = x.c;
    CHECK(c.lsf1 == 1 && c.lsf2 == 1 && c.plsf == 1 && c.eots == 3 && c.stream == 40 && c.locks == 3,
          "back to back: LSFs %d %d %d, EoTs %d, stream frames %d, locks %d",c.lsf1,c.lsf2,c.plsf,c.eots,c.stream,c.locks);
    CHECK(x.packets == 1 && u.packet.length == (int)sizeof sms && memcmp(u.packet.data,sms,sizeof sms) == 0,"the packet: %d",
          x.packets);
    printf("-- back to back, a packet\n");
  }
  // Noise alone, a minute of it: no lock, no frame
  {
    memset(&u,0,sizeof u);
    struct gen_mod_config const mc = { .samprate = M17_RX_SAMPRATE, .deviation = 2400, .start = 0, .tail = 60,
      .esn0_db = -100, .seed = 80 };
    long n = 0;
    int8_t none[1] = { 0 };
    float complex *iq = gen_modulate(&mc,none,0,&n);
    struct m17_rx *rx = receiver(&u);
    feed(rx,iq,n);
    struct m17_rx_status st;
    m17_rx_get_status(rx,&st);
    delete_m17_rx(rx);
    free(iq);
    CHECK(u.locks == 0 && u.extra == 0 && u.lsfs + u.lsf_wrong == 0,"noise: %d locks, %d frames",u.locks,u.extra + u.lsf_wrong);
    printf("-- a minute of noise: %llu candidates, none locked\n",(unsigned long long)st.framer.candidates);
  }
  printf("m17-rx: %d checks, %d failed\n",checks,failures);
  return failures != 0;
}
