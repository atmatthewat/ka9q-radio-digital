// ysf-fec: ysffec.c against the generator (ysfgen.c) and against itself: the whitening sequence, the
// FICH, the data channels and the voice, clean and with errors the codes correct; and ysfgps.c's
// positions, against a DM32UV's and against an encoder from the APRS spec
// Copyright 2026, Chris Hanson
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "ysffec.h"
#include "ysfgps.h"
#include "ysfgen.h"

static int failures = 0, checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; if(failures < 40){ printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } } while(0)

// Soft bits of a frame from its symbols, with some symbols moved to a neighbouring level
static void soft_of(float soft[2 * YSF_FRAME_SYMBOLS],uint8_t bits[2 * YSF_FRAME_SYMBOLS],int8_t const symbols[GEN_FRAME],
                    int lo,int hi,int nerrors,struct gen_rng *rng){
  float levels[YSF_FRAME_SYMBOLS];
  for(int i=0; i < YSF_FRAME_SYMBOLS; i++)
    levels[i] = symbols[i];
  for(int e=0; e < nerrors; e++){
    int const i = lo + (int)(gen_next(rng) % (uint64_t)(hi - lo));
    levels[i] = levels[i] == 3 ? 1 : levels[i] == -3 ? -1 : levels[i] == 1 ? -1 : 1; // one bit wrong
  }
  ysf_soft_bits(soft,levels,YSF_FRAME_SYMBOLS);
  ysf_hard_bits(bits,soft,2 * YSF_FRAME_SYMBOLS);
}

static void random_frame(struct gen_frame *f,struct gen_rng *rng,int fi,int dt){
  memset(f,0,sizeof *f);
  f->fich = (uint32_t)gen_next(rng);
  f->fich = (f->fich & ~(3u << 30) & ~(3u << 8)) | (uint32_t)fi << 30 | (uint32_t)dt << 8;
  for(int i=0; i < 20; i++){
    f->csd[0][i] = (uint8_t)gen_next(rng);
    f->csd[1][i] = (uint8_t)gen_next(rng);
  }
  for(int i=0; i < 10; i++)
    f->dch[i] = (uint8_t)gen_next(rng);
  for(int b=0; b < 5; b++){
    for(int i=0; i < 49; i++)
      f->dn[b][i] = gen_next(rng) & 1;
    for(int i=0; i < 144; i++)
      f->vw[b][i] = gen_next(rng) & 1;
  }
}

// The end of a position message: 03 and the sum of every octet before it, octet 0 included
static void resum(uint8_t in[YSF_GPS_OCTETS]){
  in[18] = 0x03;
  uint8_t sum = 0;
  for(int i=0; i <= 18; i++)
    sum += in[i];
  in[19] = sum;
}

// A position as a DM32UV sends it in frames 6 and 7, encoded as APRS Protocol Reference 1.0.1,
// chapter 10, has it (latitude digits '0'-'9' or 'P'-'Y'; longitude degrees, minutes and hundredths
// plus 28, degrees 0-9 sent as 90-99, 100-109 as 80-89 and 110-179 as 10-79, all with the +100 flag;
// minutes 0-9 as 60-69). Speed and course 0
static void mic_e(uint8_t out[YSF_GPS_OCTETS],int lat_deg,int lat_min,int lat_hun,bool north,int lon_deg,int lon_min,
                  int lon_hun,bool west){
  static uint8_t const head[5] = { 0x00, 0x22, 0x62, 0x5f, 0x2b };
  memcpy(out,head,5);
  int const digits[6] = { lat_deg / 10, lat_deg % 10, lat_min / 10, lat_min % 10, lat_hun / 10, lat_hun % 10 };
  bool const offset = lon_deg < 10 || lon_deg >= 100;
  bool const flags[6] = { true, false, true, north, offset, west };
  for(int i=0; i < 6; i++)
    out[5 + i] = (uint8_t)((flags[i] ? 'P' : '0') + digits[i]);
  int d;
  if(lon_deg < 10)
    d = lon_deg + 90;
  else if(lon_deg < 100)
    d = lon_deg;
  else if(lon_deg < 110)
    d = lon_deg - 20; // 100-109: 80-89, which with the flag's 100 are 180-189, 80 too many
  else
    d = lon_deg - 100;
  out[11] = (uint8_t)(d + 28);
  out[12] = (uint8_t)((lon_min < 10 ? lon_min + 60 : lon_min) + 28);
  out[13] = (uint8_t)(lon_hun + 28);
  out[14] = 0x6c; out[15] = 0x20; out[16] = 0x1c; // speed 0, course 0, as the DM32UV sends them
  out[17] = 0x20;
  resum(out);
}

int main(void){
  struct gen_rng rng = { 12345 };

  // The whitening sequence: OP25's table begins 93d75121 9c2f6cd0 ef0ff83d f1732094 ed1e7cd8
  {
    uint8_t w[YSF_WHITENING_BITS];
    ysf_whitening(w);
    static uint32_t const expect[5] = { 0x93d75121, 0x9c2f6cd0, 0xef0ff83d, 0xf1732094, 0xed1e7cd8 };
    for(int k=0; k < 5; k++){
      uint32_t v = 0;
      for(int i=0; i < 32; i++)
        v = v << 1 | w[32 * k + i];
      CHECK(v == expect[k],"whitening word %d %08x, expected %08x",k,v,expect[k]);
    }
  }
  // The sync word
  {
    struct gen_frame f;
    random_frame(&f,&rng,1,2);
    int8_t s[GEN_FRAME];
    gen_build(&f,s);
    CHECK(memcmp(s,Ysf_frame_sync,YSF_SYNC_SYMBOLS) == 0,"sync word differs from the generator's");
  }
  // Frames of each kind, clean and with errors in each coded part
  int const trials = 400;
  int fich_ok = 0, csd_ok = 0, dch_ok = 0, dn_ok = 0, vw_ok = 0, wrong = 0;
  for(int t=0; t < trials; t++){
    for(int kind=0; kind < 4; kind++){
      int const fi = kind == 0 ? 0 : kind == 3 ? 2 : 1, dt = kind == 2 ? 3 : 2;
      struct gen_frame f;
      random_frame(&f,&rng,fi,dt);
      int8_t s[GEN_FRAME];
      gen_build(&f,s);
      int const nerrors = t % 4; // 0-3 symbol errors in each part
      float soft[2 * YSF_FRAME_SYMBOLS];
      uint8_t bits[2 * YSF_FRAME_SYMBOLS];
      soft_of(soft,bits,s,20,120,nerrors,&rng);
      struct ysf_fich fich;
      ysf_fich_decode(&fich,soft);
      if(fich.valid && fich.value == f.fich)
        fich_ok++;
      else if(fich.valid)
        wrong++;
      if(fi != 1){
        for(int which=0; which < 2; which++){
          // errors in this CSD's own symbols only
          float s2[2 * YSF_FRAME_SYMBOLS];
          uint8_t b2[2 * YSF_FRAME_SYMBOLS];
          int const at = 120 + 72 * (int)(gen_next(&rng) % 5) + 36 * which;
          soft_of(s2,b2,s,at,at + 36,nerrors,&rng);
          struct ysf_dch d;
          ysf_csd_decode(&d,s2,which);
          if(d.valid && memcmp(d.octets,f.csd[which],20) == 0)
            csd_ok++;
          else if(d.valid)
            wrong++;
        }
      } else if(dt == 2){
        float s2[2 * YSF_FRAME_SYMBOLS];
        uint8_t b2[2 * YSF_FRAME_SYMBOLS];
        int const at = 120 + 72 * (int)(gen_next(&rng) % 5);
        soft_of(s2,b2,s,at,at + 20,nerrors,&rng);
        struct ysf_dch d;
        ysf_dn_dch_decode(&d,s2);
        if(d.valid && memcmp(d.octets,f.dch,10) == 0)
          dch_ok++;
        else if(d.valid)
          wrong++;
        bool all = true;
        for(int b=0; b < 5; b++){
          struct ysf_ambe a;
          ysf_dn_voice(&a,bits,b);
          all &= memcmp(a.bits,f.dn[b],49) == 0 && a.errors == 0;
        }
        dn_ok += all;
      } else {
        bool all = true;
        for(int b=0; b < 5; b++){
          uint8_t raw[YSF_VW_VOICE_BITS];
          ysf_vw_voice(raw,bits,b);
          all &= memcmp(raw,f.vw[b],144) == 0;
        }
        vw_ok += all;
      }
    }
  }
  CHECK(fich_ok == 4 * trials,"FICH %d of %d (0-3 symbol errors)",fich_ok,4 * trials);
  CHECK(csd_ok == 4 * trials,"CSD %d of %d",csd_ok,4 * trials);
  CHECK(dch_ok == trials,"DN data channel %d of %d",dch_ok,trials);
  CHECK(dn_ok == trials,"DN voice %d of %d (errors only in the FICH)",dn_ok,trials);
  CHECK(vw_ok == trials,"VW voice %d of %d",vw_ok,trials);
  CHECK(wrong == 0,"%d decodes passed their CRC with other bits",wrong);

  // DN voice: one error in every triple is voted out and counted
  {
    struct gen_frame f;
    random_frame(&f,&rng,1,2);
    int8_t s[GEN_FRAME];
    gen_build(&f,s);
    float soft[2 * YSF_FRAME_SYMBOLS];
    uint8_t bits[2 * YSF_FRAME_SYMBOLS];
    soft_of(soft,bits,s,0,1,0,&rng);
    uint8_t white[YSF_WHITENING_BITS];
    ysf_whitening(white);
    for(int b=0; b < 5; b++){
      // the bit sent for repetition k of bit i: position 3i + k of the 104, read 26 to a column
      for(int i=0; i < 27; i++){
        int const p = 3 * i + (i % 3);
        int const row = p % 26, col = p / 26;
        bits[2 * (120 + 72 * b + 20) + 4 * row + col] ^= 1;
      }
      struct ysf_ambe a;
      ysf_dn_voice(&a,bits,b);
      CHECK(memcmp(a.bits,f.dn[b],49) == 0,"DN voice block %d: a vote went wrong",b);
      CHECK(a.errors == 27 && a.errors_u0 == 12,"DN voice block %d: errors %d u0 %d, expected 27 and 12",b,a.errors,a.errors_u0);
    }
  }
  // The count of triples not unanimous, on the vocoder's scale (more than 3 repeats an AMBE+2 frame):
  // up to 6 triples plays the frame, 7 repeats it; 27 is 16. Counted as it was, 4 triples, about one
  // DN frame in five at 3 % bit errors, repeated the frame
  {
    int const want[] = { 0, 1, 1, 2, 2, 3, 3, 4 };
    for(int t=0; t < 8; t++)
      CHECK(ysf_dn_golay_scale(t) == want[t],"ysf_dn_golay_scale(%d) %d, expected %d",t,ysf_dn_golay_scale(t),want[t]);
    CHECK(ysf_dn_golay_scale(27) == 16,"ysf_dn_golay_scale(27) %d, expected 16",ysf_dn_golay_scale(27));
  }
  // ysffec's own encoders agree with the generator
  {
    struct gen_frame f;
    random_frame(&f,&rng,1,2);
    int8_t s[GEN_FRAME];
    gen_build(&f,s);
    uint8_t d[YSF_FRAME_SYMBOLS] = {0};
    ysf_fich_encode(d + YSF_SYNC_SYMBOLS,f.fich);
    ysf_dn_dch_encode(d,f.dch);
    static int8_t const levels[4] = { +1, +3, -1, -3 };
    bool same = true;
    for(int i=YSF_SYNC_SYMBOLS; i < YSF_PAYLOAD_START; i++)
      same &= levels[d[i]] == s[i];
    for(int b=0; b < 5; b++)
      for(int i=0; i < 20; i++)
        same &= levels[d[120 + 72 * b + i]] == s[120 + 72 * b + i];
    CHECK(same,"ysf_fich_encode() or ysf_dn_dch_encode() differs from the generator");
  }
  // Noise: random soft bits pass the FICH CRC about once in 65,536 tries
  {
    int passes = 0;
    int const n = 50000;
    for(int t=0; t < n; t++){
      float soft[2 * YSF_FRAME_SYMBOLS];
      for(int i=0; i < 2 * YSF_FRAME_SYMBOLS; i++)
        soft[i] = (float)gen_gauss(&rng);
      struct ysf_fich fich;
      ysf_fich_decode(&fich,soft);
      passes += fich.valid;
    }
    printf("noise: %d FICH passes in %d tries\n",passes,n);
    CHECK(passes <= 6,"noise passed the FICH %d times in %d",passes,n);
  }
  // Positions. A DM32UV set to 45.00 S 78.00 W, as recorded (frame 6's data channel, then frame 7's)
  {
    static uint8_t const dm32[YSF_GPS_OCTETS] = {
      0x01, 0x22, 0x62, 0x5f, 0x2b, 0x54, 0x35, 0x50, 0x30, 0x30, // its second transmission: 01, sum 41
      0x50, 0x6a, 0x58, 0x1c, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0x41,
    };
    struct ysf_position p;
    CHECK(ysf_dn_position(&p,dm32) && p.latitude == -45.0 && p.longitude == -78.0,"DM32UV position: %.5f %.5f",
          p.latitude,p.longitude);
    // Without a fix it sends 00 22 61 5f 2b 03 1x 00 00 00 in frame 6 (and no frame 7)
    uint8_t none[YSF_GPS_OCTETS] = { 0x00, 0x22, 0x61, 0x5f, 0x2b, 0x03, 0x11 };
    CHECK(!ysf_dn_position(&p,none),"no fix: a position");
    // The spec's cases: each hemisphere, longitudes in each of its ranges, minutes under 10
    struct { int ld,lm,lh; bool n; int od,om,oh; bool w; double lat,lon; } const cases[] = {
      { 45, 0, 0,false, 78, 0, 0,true, -45.0,-78.0 },
      { 12,34,56,true,   5, 7,89,false, 12 + 34.56 / 60,5 + 7.89 / 60 },
      { 33,30, 0,true, 105,15, 0,true,  33.5,-105.25 },
      {  0, 0, 1,false,151,59,99,false, -0.01 / 60,151 + 59.99 / 60 },
      { 89,59,99,true, 179, 9, 0,true,  89 + 59.99 / 60,-(179 + 9 / 60.0) },
      {  0, 0, 0,true,   0, 0, 0,false, 0.0,0.0 },
      {  9, 5, 0,true,  99,50, 0,true,  9 + 5 / 60.0,-(99 + 50 / 60.0) },
      { 50, 0, 0,true, 110, 0, 0,false, 50.0,110.0 },
    };
    for(size_t i=0; i < sizeof cases / sizeof cases[0]; i++){
      uint8_t in[YSF_GPS_OCTETS];
      mic_e(in,cases[i].ld,cases[i].lm,cases[i].lh,cases[i].n,cases[i].od,cases[i].om,cases[i].oh,cases[i].w);
      bool const ok = ysf_dn_position(&p,in);
      CHECK(ok && fabs(p.latitude - cases[i].lat) < 1e-9 && fabs(p.longitude - cases[i].lon) < 1e-9,
            "position %zu: %s %.6f %.6f, expected %.6f %.6f",i,ok ? "" : "none",p.latitude,p.longitude,cases[i].lat,
            cases[i].lon);
    }
    // The case above, sent as a DM32UV does: its bytes
    uint8_t in[YSF_GPS_OCTETS];
    mic_e(in,45,0,0,false,78,0,0,true);
    in[0] = 0x01;
    resum(in);
    CHECK(memcmp(in,dm32,YSF_GPS_OCTETS) == 0,"the encoder differs from the DM32UV");
    // Out of range: latitude minutes 60, a digit not Mic-E's, a longitude byte under 28
    mic_e(in,45,0,0,true,78,0,0,true);
    in[7] = '6';
    resum(in); // (the sum right: what is tested is the field)
    CHECK(!ysf_dn_position(&p,in),"latitude minutes 60 accepted");
    mic_e(in,45,0,0,true,78,0,0,true);
    in[9] = 'A';
    resum(in); // (the sum right: what is tested is the field)
    CHECK(!ysf_dn_position(&p,in),"a non-Mic-E digit accepted");
    mic_e(in,45,0,0,true,78,0,0,true);
    in[11] = 27;
    resum(in); // (the sum right: what is tested is the field)
    CHECK(!ysf_dn_position(&p,in),"longitude byte 27 accepted");
    // Degrees and minutes are never sent under 10 as they are: 1c 1c 1c (0 degrees, 0 minutes, 0
    // hundredths, without Mic-E's offsets) was once taken as a longitude of -0
    memcpy(in,dm32,YSF_GPS_OCTETS);
    in[11] = in[12] = in[13] = 0x1c;
    resum(in); // (the sum right: what is tested is the field)
    CHECK(!ysf_dn_position(&p,in),"longitude 1c 1c 1c accepted");
    memcpy(in,dm32,YSF_GPS_OCTETS);
    in[12] = 9 + 28;
    resum(in); // (the sum right: what is tested is the field)
    CHECK(!ysf_dn_position(&p,in),"longitude minutes byte 37 accepted");
    // A Yaesu FTX-1's (firmware of December 2026), set to 44.00 S 55.00 E and to 44 12.34 S 55 06.78 E
    // (it keeps whole seconds: 12.33, 06.76): its longitude's degrees as d - 100 + 28 in 8 bits with
    // the +100 flag, its minutes plus 28 even under 10
    {
      static uint8_t const ftx1[2][YSF_GPS_OCTETS] = {
        { 0x0a, 0x22, 0x62, 0x5f, 0x36, 0x54, 0x34, 0x50, 0x30, 0x50,
          0x30, 0xef, 0x1c, 0x1c, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0x9d },
        { 0x17, 0x22, 0x62, 0x5f, 0x36, 0x54, 0x34, 0x51, 0x32, 0x53,
          0x33, 0xef, 0x22, 0x68, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0x05 },
      };
      CHECK(ysf_dn_position(&p,ftx1[0]) && p.latitude == -44.0 && p.longitude == 55.0,"FTX-1 position: %.5f %.5f",
            p.latitude,p.longitude);
      CHECK(ysf_dn_position(&p,ftx1[1]) && fabs(p.latitude + (44 + 12.33 / 60)) < 1e-9
            && fabs(p.longitude - (55 + 6.76 / 60)) < 1e-9,"FTX-1 position with minutes: %.5f %.5f",p.latitude,p.longitude);
      // Its degrees across 0 to 99 (bytes 184-255 and 0-27), and minutes 0 to 59
      for(int deg=0; deg < 100; deg++){
        memcpy(in,ftx1[0],YSF_GPS_OCTETS);
        in[11] = (uint8_t)(deg - 100 + 28);
        in[12] = (uint8_t)(deg % 60 + 28);
        resum(in);
        bool const ok = ysf_dn_position(&p,in);
        CHECK(ok && fabs(p.longitude - (deg + (deg % 60) / 60.0)) < 1e-9,"FTX-1 longitude %d: %s %.6f",deg,
              ok ? "" : "none",p.longitude);
      }
      // Its degrees 100 to 179 (bytes 28-107): 100 and 109 the spec never sends so; minutes under 10
      for(int deg=100; deg < 180; deg++){
        memcpy(in,ftx1[0],YSF_GPS_OCTETS);
        in[11] = (uint8_t)(deg - 100 + 28);
        in[12] = (uint8_t)(deg % 60 + 28);
        resum(in);
        bool const ok = ysf_dn_position(&p,in);
        CHECK(ok && fabs(p.longitude - (deg + (deg % 60) / 60.0)) < 1e-9,"FTX-1 longitude %d: %s %.6f",deg,
              ok ? "" : "none",p.longitude);
      }
      // As the FTX-1 sent them, set to 44.00 S and 099 05.00 E, 100, 109, 110 and 179 E, 55 05.00 W
      // (as 55 04.98: so too 179), and 44.00 N 5 05.00 W
      static struct { uint8_t in[YSF_GPS_OCTETS]; double lat,lon; } const sent[] = {
        { { 0x01, 0x22, 0x62, 0x5f, 0x36, 0x54, 0x34, 0x50, 0x30, 0x50,
            0x30, 0x1b, 0x21, 0x1c, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0xc5 }, -44, 99 + 5 / 60.0 },
        { { 0x02, 0x22, 0x62, 0x5f, 0x36, 0x54, 0x34, 0x50, 0x30, 0x50,
            0x30, 0x1c, 0x21, 0x1c, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0xc7 }, -44, 100 + 5 / 60.0 },
        { { 0x03, 0x22, 0x62, 0x5f, 0x36, 0x54, 0x34, 0x50, 0x30, 0x50,
            0x30, 0x25, 0x21, 0x1c, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0xd1 }, -44, 109 + 5 / 60.0 },
        { { 0x04, 0x22, 0x62, 0x5f, 0x36, 0x54, 0x34, 0x50, 0x30, 0x50,
            0x30, 0x26, 0x21, 0x1c, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0xd3 }, -44, 110 + 5 / 60.0 },
        { { 0x05, 0x22, 0x62, 0x5f, 0x36, 0x54, 0x34, 0x50, 0x30, 0x50,
            0x30, 0x6b, 0x20, 0x7e, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0x7a }, -44, 179 + 4.98 / 60 },
        { { 0x06, 0x22, 0x62, 0x5f, 0x36, 0x54, 0x34, 0x50, 0x30, 0x50,
            0x50, 0xef, 0x20, 0x7e, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0x1f }, -44, -(55 + 4.98 / 60) },
        { { 0x07, 0x22, 0x62, 0x5f, 0x36, 0x54, 0x34, 0x50, 0x50, 0x50,
            0x50, 0xbd, 0x21, 0x1c, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0xad }, 44, -(5 + 5 / 60.0) },
      };
      for(size_t i=0; i < sizeof sent / sizeof sent[0]; i++)
        CHECK(ysf_dn_position(&p,sent[i].in) && fabs(p.latitude - sent[i].lat) < 1e-9 && fabs(p.longitude - sent[i].lon) < 1e-9,
              "FTX-1 position %zu: %.5f %.5f",i + 1,p.latitude,p.longitude);
      // The spec's form, in a 22 62 message, every degree and minute: as always
      for(int deg=0; deg < 180; deg++)
        for(int min=0; min < 60; min++){
          mic_e(in,45,0,0,true,deg,min,0,deg % 2);
          bool const ok = ysf_dn_position(&p,in);
          double const want = (deg + min / 60.0) * (deg % 2 ? -1 : 1);
          CHECK(ok && fabs(p.longitude - want) < 1e-9,"spec longitude %d %d: %s %.6f",deg,min,ok ? "" : "none",p.longitude);
        }
      // Not without the +100 flag, not a byte between the two forms, not minutes 60 in its form
      memcpy(in,ftx1[0],YSF_GPS_OCTETS);
      in[9] = '0';
      resum(in);
      CHECK(!ysf_dn_position(&p,in),"FTX-1 degrees without the +100 flag accepted");
      memcpy(in,ftx1[0],YSF_GPS_OCTETS);
      in[11] = 150;
      resum(in);
      CHECK(!ysf_dn_position(&p,in),"longitude byte 150 accepted");
      memcpy(in,ftx1[0],YSF_GPS_OCTETS);
      in[12] = 60 + 28;
      resum(in);
      CHECK(!ysf_dn_position(&p,in),"FTX-1 minutes 60 accepted");
      memcpy(in,ftx1[0],YSF_GPS_OCTETS);
      in[2] = 0x61; // the FTX-1's form, in a message (22 61) that doesn't say it is a position
      resum(in);
      CHECK(!ysf_dn_position(&p,in),"FTX-1 form in a 22 61 message accepted");
      // Its message without a position: none
      uint8_t const ftx1_none[YSF_GPS_OCTETS] = {
        0x14, 0x22, 0x61, 0x5f, 0x36, 0x03, 0x2f, 0x14, 0x22, 0x61, 0x5f, 0x36, 0x03, 0x2f, 0x14, 0x22, 0x61, 0x5f, 0x36, 0x03,
      };
      CHECK(!ysf_dn_position(&p,ftx1_none),"FTX-1 without a position: a position");
    }
    // A custom message's digits 'A'-'J' in the first three: the same position (T5P00P as E5A00P)
    memcpy(in,dm32,YSF_GPS_OCTETS);
    in[5] = 'E'; in[7] = 'A';
    resum(in); // (the sum right: what is tested is the field)
    CHECK(ysf_dn_position(&p,in) && p.latitude == -45.0 && p.longitude == -78.0,"custom-message digits: %.5f %.5f",
          p.latitude,p.longitude);
    memcpy(in,dm32,YSF_GPS_OCTETS);
    in[8] = 'A'; // but not in the 4th to 6th
    resum(in); // (the sum right: what is tested is the field)
    CHECK(!ysf_dn_position(&p,in),"'A' in the 4th character accepted");
    // The sum: one octet changed, or the halves of two messages, and it fails
    memcpy(in,dm32,YSF_GPS_OCTETS);
    in[0] = 0x02;
    CHECK(!ysf_dn_position(&p,in),"a wrong sum accepted");
    memcpy(in,dm32,YSF_GPS_OCTETS);
    in[13] = 0x1d; // 0.01' more: a position, but not this one's
    CHECK(!ysf_dn_position(&p,in),"a changed hundredth accepted with the old sum");
    uint8_t other[YSF_GPS_OCTETS];
    mic_e(other,12,34,56,true,5,7,89,false);
    memcpy(in,dm32,10);
    memcpy(in + 10,other + 10,10);
    CHECK(!ysf_dn_position(&p,in),"frame 6 of one message and frame 7 of another accepted");
    // A shorter message: its end (03 and the sum) at octets 16 and 17, the rest of the frame zeros
    memcpy(in,dm32,YSF_GPS_OCTETS);
    in[16] = 0x03;
    in[17] = 0;
    for(int i=0; i < 16; i++)
      in[17] += in[i];
    in[17] += 0x03;
    in[18] = in[19] = 0;
    CHECK(ysf_dn_position(&p,in) && p.latitude == -45.0 && p.longitude == -78.0,"end at octet 16: %.5f %.5f",
          p.latitude,p.longitude);
    // Its end not zeros after the sum (03 04 03 ff: the last sum wrong, an earlier one right): no
    memcpy(in,dm32,YSF_GPS_OCTETS);
    in[16] = 0x03;
    in[17] = 0;
    for(int i=0; i < 17; i++)
      in[17] += in[i];
    in[18] = 0x03;
    in[19] = 0xff;
    CHECK(!ysf_dn_position(&p,in),"an earlier end with octets after its sum accepted");
    // Random octets: none pass. Then with a right sum, so that what is tested is the Mic-E fields
    // (each of the six digits is 20 characters in 256)
    struct gen_rng rng = { 99 };
    int passed = 0, passed_summed = 0;
    for(int t=0; t < 100000; t++){
      for(int i=0; i < YSF_GPS_OCTETS; i++)
        in[i] = (uint8_t)gen_next(&rng);
      passed += ysf_dn_position(&p,in);
      resum(in);
      passed_summed += ysf_dn_position(&p,in);
    }
    CHECK(passed == 0,"random octets: %d of 100000 a position",passed);
    CHECK(passed_summed == 0,"random octets with their sum: %d of 100000 a position",passed_summed);
  }
  printf("%s: %d checks, %d failed\n",failures ? "FAILED" : "passed",checks,failures);
  return failures != 0;
}
