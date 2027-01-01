// dstar-rx: dstarrx.c and the framer on transmissions from the generator (dstargen.c): clean, with
// noise, carrier offset, level and symbol clock error, without a preamble, joined late, two back to
// back, and noise alone; and inverted, which is not decoded
//   dstar-rx            the checks (pass/fail)
//   dstar-rx noise N    Es/N0 sweep, N transmissions a point
// Copyright 2026, Chris Hanson
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dstarfec.h"
#include "dstarrx.h"
#include "dstargen.h"

static int failures = 0,checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; if(failures < 40){ printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } } while(0)

enum { Frames = 105, Max_bits = 64 + 15 + 660 + Frames * 96 + 48 + 16 }; // five superframes (and a slip's bits)

struct run {
  uint8_t info[Frames][48];
  uint8_t header[41];
  int first;              // the first frame's place in its superframe
  double start;           // seconds to the first bit's centre
  double bit;             // seconds a bit, with the clock error
  long frame_bit;         // the first voice frame's first bit
  int headers,header_wrong;
  int ok[Frames],exact[Frames],errors; // frames whose Golay-protected bits (u0, u1) came out as sent, and
                          // all 48 (the 24 unprotected too); Golay corrections in all
  int index_wrong,extra,ends,end_bit_wrong,locks,losses;
  float carrier;          // the last frame's
  int number_wrong;       // frames whose number isn't their place less the first's
  bool have_base;
  long number_base;
  struct dstar_framer_counters counters; // the framer's, at the end
  long slip_at;           // the transmitter slipped: from this bit on, 'slip' bits earlier (dropped; less
  int slip;               // than 0, inserted)
};

static void on_frame(void *arg,struct dstar_received const *r){
  struct run *u = arg;
  // the bit after the item's last
  double at = (r->time - u->start) / u->bit + 0.5;
  if(u->slip != 0 && at > u->slip_at)
    at += u->slip; // where it would have been
  if(r->kind == DSTAR_HEADER){
    if(memcmp(r->header.octets,u->header,41) == 0)
      u->headers++;
    else
      u->header_wrong++;
    return;
  }
  if(r->kind == DSTAR_END){
    u->ends++;
    long const want = u->frame_bit + 96L * Frames + 48;
    if(fabs(at - want) > 2)
      u->end_bit_wrong++;
    return;
  }
  double const k = (at - u->frame_bit) / 96.0 - 1;
  int const i = (int)lround(k);
  if(i < 0 || i >= Frames || fabs(k - i) > 0.05){
    u->extra++;
    return;
  }
  if(r->index != (u->first + i) % 21)
    u->index_wrong++;
  if(!u->have_base){
    u->have_base = true;
    u->number_base = (long)r->number - i;
  }
  if((long)r->number - i != u->number_base)
    u->number_wrong++;
  struct dstar_ambe a;
  dstar_ambe_decode(&a,r->bits);
  u->ok[i] = memcmp(a.bits,u->info[i],24) == 0;
  u->exact[i] = memcmp(a.bits,u->info[i],48) == 0;
  u->errors += a.errors[0] + a.errors[1];
  u->carrier = r->carrier;
}
static void on_lock(void *arg,bool locked){
  struct run *u = arg;
  if(locked)
    u->locks++;
  else
    u->losses++;
}

struct trial {
  double carrier,ppm,esn0_db,level;
  double tail;            // seconds of noise after it
  bool invert,header,end;
  int preamble,first;
  int slip;               // bits dropped (inserted, if less than 0) in frame 50, 40 bits into it
  bool silence;           // every frame D-STAR's silence frame (else random)
  uint64_t seed;
};

static int count_ok(struct run const *u){
  int n = 0;
  for(int i=0; i < Frames; i++)
    n += u->ok[i];
  return n;
}
static int count_exact(struct run const *u){
  int n = 0;
  for(int i=0; i < Frames; i++)
    n += u->exact[i];
  return n;
}

static void transmit(struct run *u,struct trial const *t){
  memset(u,0,sizeof *u);
  struct gen_rng rng = { t->seed | 1 };
  for(int i=0; i < Frames; i++)
    for(int b=0; b < 48; b++)
      u->info[i][b] = (uint8_t)(gen_next(&rng) & 1);
  if(t->silence){
    // as sent, octets lsb first; its information bits from the decoder (dstar-fec checks it decodes
    // clean, b0 124)
    static uint8_t const silence[9] = { 0x9e, 0x8d, 0x32, 0x88, 0x26, 0x1a, 0x3f, 0x61, 0xe8 };
    uint8_t raw[72];
    for(int i=0; i < 72; i++)
      raw[i] = (silence[i / 8] >> (i % 8)) & 1;
    struct dstar_ambe a;
    dstar_ambe_decode(&a,raw);
    for(int i=0; i < Frames; i++)
      memcpy(u->info[i],a.bits,48);
  }
  uint8_t const flags[3] = { 0, 0, 0 };
  gen_header_octets(u->header,flags,"DIRECT","DIRECT","CQCQCQ","N0CALL","TEST");
  u->first = t->first;
  static uint8_t bits[Max_bits];
  struct gen_transmission x = {
    .preamble = t->preamble, .header = t->header, .frames = Frames, .first = t->first, .info = u->info, .end = t->end,
  };
  memcpy(x.header_octets,u->header,41);
  long n = gen_transmission(bits,&x);
  u->frame_bit = t->preamble + (t->header ? 15 + 660 : 0);
  if(t->slip != 0){
    long const at = u->frame_bit + 50 * 96 + 40;
    if(t->slip > 0)
      memmove(bits + at,bits + at + t->slip,(size_t)(n - at - t->slip));
    else {
      memmove(bits + at - t->slip,bits + at,(size_t)(n - at));
      for(int i=0; i < -t->slip; i++)
        bits[at + i] = (uint8_t)(i & 1);
    }
    n -= t->slip;
    u->slip_at = at;
    u->slip = t->slip;
  }
  struct gen_mod_config m = {
    .samprate = DSTAR_RX_SAMPRATE, .deviation = DSTAR_DEVIATION, .carrier = t->carrier, .ppm = t->ppm, .start = 0.25,
    .tail = t->tail, .esn0_db = t->esn0_db, .invert = t->invert, .seed = t->seed + 1,
  };
  long count = 0;
  float complex *iq = gen_modulate(&m,bits,n,&count);
  for(long i=0; i < count; i++)
    iq[i] *= (float)t->level;
  u->start = m.start;
  u->bit = 1.0 / (4800.0 * (1.0 + t->ppm * 1e-6));

  struct dstar_rx_config config;
  dstar_rx_config_defaults(&config);
  struct dstar_rx *rx = create_dstar_rx(&config);
  dstar_rx_set_frame_handler(rx,on_frame,u);
  dstar_rx_set_lock_handler(rx,on_lock,u);
  for(long i=0; i < count; i += 384) // 20 ms blocks, as radiod sends them
    dstar_rx_samples(rx,iq + i,(int)(count - i < 384 ? count - i : 384));
  struct dstar_rx_status st;
  dstar_rx_get_status(rx,&st);
  u->counters = st.framer;
  delete_dstar_rx(rx);
  free(iq);
}

static struct trial const Clean = { .tail = 0.25, .level = 1, .header = true, .end = true, .preamble = 64, .esn0_db = 300, .seed = 1 };

static void checks_run(void){
  struct run *u = calloc(1,sizeof *u);
  struct trial t = Clean;
  transmit(u,&t);
  CHECK(u->headers == 1 && u->header_wrong == 0,"clean: headers %d, wrong %d",u->headers,u->header_wrong);
  CHECK(count_exact(u) == Frames && u->errors == 0 && u->extra == 0 && u->index_wrong == 0,
        "clean: %d of %d frames, %d corrections, %d extra, %d misplaced",count_exact(u),Frames,u->errors,u->extra,u->index_wrong);
  CHECK(u->ends == 1 && u->end_bit_wrong == 0,"clean: ends %d, misplaced %d",u->ends,u->end_bit_wrong);
  CHECK(u->locks == 1,"clean: locks %d",u->locks);

  // Carrier offsets, level, the clock off: each alone
  struct { char const *what; double carrier,ppm,level; } const cases[] = {
    { "carrier +600 Hz", 600, 0, 1 },
    { "carrier -600 Hz", -600, 0, 1 },
    { "carrier +1500 Hz", 1500, 0, 1 },
    { "clock +200 ppm", 0, 200, 1 },
    { "clock -200 ppm", 0, -200, 1 },
    { "level 0.01", 0, 0, 0.01 },
    { "level 30", 0, 0, 30 },
    { "all: -900 Hz, +100 ppm, 0.1", -900, 100, 0.1 },
  };
  for(size_t c=0; c < sizeof cases / sizeof cases[0]; c++){
    t = Clean;
    t.carrier = cases[c].carrier;
    t.ppm = cases[c].ppm;
    t.level = cases[c].level;
    t.esn0_db = 25;
    t.seed = 10 + c;
    transmit(u,&t);
    CHECK(u->headers == 1 && count_ok(u) >= Frames - 1 && u->extra == 0 && u->index_wrong == 0 && u->ends == 1,
          "%s: headers %d, %d of %d frames, %d extra, %d misplaced, ends %d",cases[c].what,u->headers,count_ok(u),Frames,
          u->extra,u->index_wrong,u->ends);
    if(cases[c].carrier != 0)
      CHECK(fabs(u->carrier - cases[c].carrier) < 50,"%s: carrier reported %+.0f Hz",cases[c].what,u->carrier);
  }

  // Inverted (the spectrum upside down, a fault in the tuning): not decoded, no header, no frame, no
  // lock; clean and with the other faults
  for(int c=0; c < 2; c++){
    t = Clean;
    t.invert = true;
    t.esn0_db = 25;
    if(c == 1){
      t.carrier = -900;
      t.ppm = 100;
      t.level = 0.1;
    }
    t.seed = 20 + c;
    transmit(u,&t);
    CHECK(u->headers == 0 && count_ok(u) == 0 && u->extra == 0 && u->locks == 0 && u->ends == 0,
          "inverted%s: headers %d, %d frames, %d extra, locks %d, ends %d",c ? ", -900 Hz, +100 ppm, 0.1" : "",
          u->headers,count_ok(u),u->extra,u->locks,u->ends);
  }

  // Without a preamble (openSPOT and others): the header found by its sync alone
  t = Clean;
  t.preamble = 0;
  t.esn0_db = 25;
  t.seed = 30;
  transmit(u,&t);
  CHECK(u->headers == 1 && count_ok(u) >= Frames - 1,"no preamble: headers %d, %d frames",u->headers,count_ok(u));

  // Joined late: no header, the first frame 7 into its superframe. Locked by the second sync (at the
  // 35th frame); from there all are there
  t = Clean;
  t.header = false;
  t.preamble = 0;
  t.first = 7;
  t.esn0_db = 25;
  t.seed = 31;
  transmit(u,&t);
  int after = 0;
  for(int i=35; i < Frames; i++)
    after += u->ok[i];
  CHECK(u->headers == 0 && after >= Frames - 35 - 1 && u->extra == 0 && u->index_wrong == 0 && u->ends == 1,
        "late entry: %d of %d frames from the second sync, %d extra, %d misplaced, ends %d",after,Frames - 35,u->extra,
        u->index_wrong,u->ends);

  // Without its end: the lock lost after the frames stop (three syncs missed, 1.3 s), and only once
  t = Clean;
  t.end = false;
  t.tail = 2;
  t.esn0_db = 25;
  t.seed = 32;
  transmit(u,&t);
  CHECK(u->ends == 0 && u->locks == 1 && u->losses == 1 && count_ok(u) >= Frames - 1,
        "no end: ends %d, locks %d, losses %d, %d frames",u->ends,u->locks,u->losses,count_ok(u));

  // The transmitter slips (an IC-705 dropped 5 bits): the frames after it are lost until the next
  // frame 0, whose sync, found off its place, sets the count again; the lock kept
  for(int k=0; k < 48; k++){
    int const s = k % 24 < 12 ? k % 24 - 12 : k % 24 - 11; // -12..-1, 1..12
    t = Clean;
    t.slip = s;
    t.silence = k >= 24; // whose frames, misaligned, may not look like noise
    t.esn0_db = 25;
    t.seed = 40 + (uint64_t)k;
    transmit(u,&t);
    int lost = 0;
    for(int i=0; i < Frames; i++)
      lost += !u->ok[i];
    // frame 50 to 62 may be lost (13), frame 63 on as sent
    int after = 0;
    for(int i=63; i < Frames; i++)
      after += u->ok[i];
    CHECK(u->locks == 1 && u->losses == 1 && u->ends == 1 && u->end_bit_wrong == 0 && after == Frames - 63 && lost <= 13
          && u->index_wrong == 0 && u->number_wrong == 0
          && (abs(s) <= 2 || u->counters.slips + u->counters.hunts >= 1), // (2 bits: the sync window's drift)
          "a slip of %d bits%s: locks %d, losses %d, ends %d (%d misplaced), "
          "%d of %d after, %d lost, %d misplaced, %d misnumbered, %llu hunts %llu slips",s,t.silence ? " in silence" : "",u->locks,
          u->losses,u->ends,u->end_bit_wrong,after,Frames - 63,lost,u->index_wrong,u->number_wrong,
          (unsigned long long)u->counters.hunts,(unsigned long long)u->counters.slips);
  }

  // Noise: Es/N0 10 dB, nearly all headers and frames
  int good = 0,headers = 0;
  for(int s=0; s < 5; s++){
    t = Clean;
    t.esn0_db = 10;
    t.carrier = 200;
    t.seed = 40 + (uint64_t)s;
    transmit(u,&t);
    good += count_ok(u);
    headers += u->headers;
    CHECK(u->header_wrong == 0 && u->extra == 0,"10 dB: %d wrong headers, %d extra frames",u->header_wrong,u->extra);
  }
  CHECK(headers >= 4 && good >= 5 * Frames * 97 / 100,"10 dB: %d of 5 headers, %d of %d frames",headers,good,5 * Frames);

  // Noise alone: no header, frame or lock
  {
    struct dstar_rx_config config;
    dstar_rx_config_defaults(&config);
    struct dstar_rx *rx = create_dstar_rx(&config);
    memset(u,0,sizeof *u);
    u->start = 1e9; // nothing is expected
    u->bit = 1.0 / 4800;
    dstar_rx_set_frame_handler(rx,on_frame,u);
    dstar_rx_set_lock_handler(rx,on_lock,u);
    struct gen_rng rng = { 77 };
    float complex block[384];
    int const seconds = 60;
    for(int b=0; b < seconds * 50; b++){
      for(int i=0; i < 384; i++)
        block[i] = (float complex)(gen_gauss(&rng) + I * gen_gauss(&rng));
      dstar_rx_samples(rx,block,384);
    }
    struct dstar_rx_status st;
    dstar_rx_get_status(rx,&st);
    CHECK(u->headers + u->header_wrong == 0 && u->locks == 0 && u->extra == 0 && u->ends == 0,
          "%d s of noise: %d headers, %d locks, %d frames, %d ends",seconds,u->headers + u->header_wrong,u->locks,u->extra,
          u->ends);
    delete_dstar_rx(rx);
  }
  free(u);
}

static void sweep(int n){
  struct run *u = calloc(1,sizeof *u);
  printf("Es/N0 dB  headers  u0,u1 right  all 48 right  corrections/frame\n");
  for(double db = 2; db <= 16; db += 1){
    int headers = 0,good = 0,exact = 0,errors = 0;
    for(int s=0; s < n; s++){
      struct trial t = Clean;
      t.esn0_db = db;
      t.carrier = 300;
      t.seed = 1000 + (uint64_t)s * 7 + (uint64_t)(db * 100);
      transmit(u,&t);
      headers += u->headers;
      good += count_ok(u);
      exact += count_exact(u);
      errors += u->errors;
    }
    printf("%8.1f  %3d/%-3d  %10.1f%%  %11.1f%%  %.2f\n",db,headers,n,100.0 * good / (n * Frames),100.0 * exact / (n * Frames),
           (double)errors / (n * Frames));
  }
  free(u);
}

int main(int argc,char *argv[]){
  if(argc > 2 && strcmp(argv[1],"noise") == 0){
    sweep(atoi(argv[2]));
    return 0;
  }
  checks_run();
  printf("%s: %d checks, %d failed\n",failures == 0 ? "passed" : "FAILED",checks,failures);
  return failures != 0;
}
