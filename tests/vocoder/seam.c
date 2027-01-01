// seam: a vocoder back end added from vocoder.h alone gets its speech out. Linked with the stand-in
// back end (vocoder_pattern.c), whose 20 ms say which frame they came from, P25 Phase 1 and Phase 2
// voice units go in to the audio module, and the RTP packets it sends (sendto() captured) must
// carry the stand-in's frames in order, with the frame rules applied on our side of the seam:
// repeats, a lost voice unit repeated then muted, an invalid IMBE frame and a silent AMBE+2 frame.
// D-STAR's AMBE, which goes through p25_vocoder_decode() alone, by AMBE+2's rules
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <sys/types.h>
#include <sys/socket.h>
static ssize_t capture(int fd,void const *buf,size_t len,int flags,struct sockaddr const *to,socklen_t tolen);
#define sendto capture
#include "p25audio.c"
#undef sendto
#include "vocoder_pattern.h"

// What a speech packet should hold: the stand-in's frame, or zeros (muted)
struct expect {
  bool zeros;
  int codec;
  uint16_t id;
  bool repeat;
};
static struct expect Want[64];
static int Nwant;
static int Ngot,Fails;

static void want(int codec,uint16_t id,bool repeat){
  Want[Nwant++] = (struct expect){ .codec = codec, .id = id, .repeat = repeat };
}
static void want_zeros(void){
  Want[Nwant++] = (struct expect){ .zeros = true };
}

static ssize_t capture(int fd,void const *buf,size_t len,int flags,struct sockaddr const *to,socklen_t tolen){
  (void)fd; (void)flags; (void)to; (void)tolen;
  uint8_t const *p = buf;
  if(len != RTP_MIN_SIZE + 2 * P25_AUDIO_FRAME || p[0] == STATUS)
    return (ssize_t)len; // status
  int16_t pcm[P25_AUDIO_FRAME];
  for(int i=0; i < P25_AUDIO_FRAME; i++)
    pcm[i] = (int16_t)(p[RTP_MIN_SIZE + 2 * i] << 8 | p[RTP_MIN_SIZE + 2 * i + 1]);
  int const n = Ngot++;
  if(n >= Nwant){
    printf("FAIL packet %d: not expected\n",n);
    Fails++;
    return (ssize_t)len;
  }
  struct expect const *w = &Want[n];
  bool ok = true;
  if(w->zeros){
    for(int i=0; i < P25_AUDIO_FRAME; i++)
      ok &= pcm[i] == 0;
  } else {
    ok = pcm[0] == PATTERN_MAGIC && pcm[1] == w->codec && (uint16_t)pcm[2] == w->id && pcm[3] == w->repeat;
    for(int i=4; i < P25_AUDIO_FRAME; i++)
      ok &= pcm[i] == (int16_t)(w->id ^ i);
  }
  if(!ok){
    printf("FAIL packet %d: got %04x %d %04x %d, wanted %s %d %04x %d\n",n,(uint16_t)pcm[0],pcm[1],(uint16_t)pcm[2],pcm[3],
	   w->zeros ? "zeros" : "frame",w->codec,w->id,w->repeat);
    Fails++;
  }
  return (ssize_t)len;
}

static void set_id(uint8_t *bits,uint16_t id){
  for(int i=0; i < 16; i++)
    bits[i] = (uint8_t)(id >> (15 - i) & 1);
}

static void check(char const *what,int sent){
  bool const ok = Ngot == Nwant && Ngot == sent;
  printf("%s %s: %d speech packets, %d expected\n",ok ? "ok  " : "FAIL",what,Ngot,Nwant);
  Fails += !ok;
  Ngot = Nwant = 0;
}

static struct p25_audio_group G;

// Phase 1 (IMBE): an LDU of clean frames, one with a repeat and an invalid frame, a lost LDU, and
// clean frames again
static void phase1(void){
  struct p25_audio *a = p25_audio_create(&G,NULL,1000);
  if(a == NULL){
    printf("FAIL phase 1: no p25_audio\n");
    Fails++;
    return;
  }
  int64_t when = 1700000000LL * BILLION;
  uint64_t dibit = 100000;
  for(int u=0; u < 4; u++){
    if(u == 2){ // lost: its nine frames repeated three times, then muted
      for(int i=0; i < 3; i++)
	want(VOCODER_IMBE,0x2008,true);
      for(int i=3; i < P25_IMBE_FRAMES; i++)
	want_zeros();
      continue;
    }
    struct p25_ldu ldu;
    memset(&ldu,0,sizeof ldu);
    ldu.duid = u & 1 ? P25_DUID_LDU2 : P25_DUID_LDU1;
    for(int i=0; i < P25_IMBE_FRAMES; i++){
      struct p25_imbe *f = &ldu.voice[i];
      uint16_t id = (uint16_t)(0x1000 * (u + 1) + i);
      if(u == 1 && i == 0){
	f->e0 = 2; // TIA-102.BABA: e0 >= 2 and eT >= 10 + 40 eR: repeated
	f->total = 12;
	want(VOCODER_IMBE,0x1008,true);
      } else if(u == 1 && i == 1){
	id = PATTERN_REFUSE << 8; // the stand-in says invalid: repeated
	want(VOCODER_IMBE,0x1008,true);
      } else
	want(VOCODER_IMBE,id,false);
      set_id(f->u,id);
    }
    struct p25_frame fr = { .duid = ldu.duid, .nac = 0x293, .ldu = &ldu, .dibit = dibit + (uint64_t)u * 864 };
    p25_audio_unit(a,&fr,when + u * 180 * 1000000LL,P25_AUDIO_UNLABELLED);
  }
  struct p25_audio_stats s;
  p25_audio_get_stats(a,&s);
  check("phase 1, IMBE",(int)s.packets);
  p25_audio_destroy(a);
}

// Phase 2 (AMBE+2): a 4V of clean frames, then one with a frame repeated (more than three bits
// corrected in u0 and u1) and a silent one
static void phase2(void){
  struct p25_audio *a = p25_audio_create(&G,NULL,2000);
  if(a == NULL){
    printf("FAIL phase 2: no p25_audio\n");
    Fails++;
    return;
  }
  int64_t const start = 1700001000LL * BILLION;
  for(int k=0; k < 2; k++){
    struct p25p2_ambe v[4];
    memset(v,0,sizeof v);
    for(int i=0; i < 4; i++){
      uint16_t id = (uint16_t)(0x4000 + 0x100 * k + i);
      if(k == 1 && i == 0){
	v[i].data_errors[0] = 2;
	v[i].data_errors[1] = 2;
	want(VOCODER_AMBE2,0x4003,true);
      } else if(k == 1 && i == 1){
	id = PATTERN_REFUSE << 8; // the stand-in says silent: silence, and a reset
	want_zeros();
      } else
	want(VOCODER_AMBE2,id,false);
      set_id(v[i].bits,id);
    }
    struct p25p2_burst b;
    memset(&b,0,sizeof b);
    b.duid = P25P2_DUID_4V;
    b.superframe_slot = 2 * k;
    b.dibit = 50000 + (uint64_t)(2 * k) * 180;
    b.nframes = 4;
    b.voice = v;
    b.color_code = -1;
    b.ultraframe = -1;
    p25_audio_burst(a,&b,start + (int64_t)(b.dibit + 180) * BILLION / 6000,P25_AUDIO_UNLABELLED);
  }
  struct p25_audio_stats s;
  p25_audio_get_stats(a,&s);
  check("phase 2, AMBE+2",(int)s.packets);
  bool const counted = s.frames == 8 && s.repeats == 1 && s.muted == 1;
  printf("%s its counts: %d frames, %d repeated, %d muted\n",counted ? "ok  " : "FAIL",(int)s.frames,(int)s.repeats,(int)s.muted);
  Fails += !counted;
  p25_audio_destroy(a);
}

// What is reported of lost AMBE+2 frames: three repeats, then muted, which starts the count again
static void lost_ambe(void){
  static enum p25_voice const Want_lost[] = { P25_VOICE_SPEECH, P25_VOICE_REPEAT, P25_VOICE_REPEAT, P25_VOICE_REPEAT,
    P25_VOICE_MUTED, P25_VOICE_REPEAT };
  struct p25_vocoder *v = p25_vocoder_create(P25_CODEC_AMBE2);
  if(v == NULL){
    printf("FAIL lost AMBE+2 frames: no vocoder\n");
    Fails++;
    return;
  }
  uint8_t bits[P25P2_AMBE_INFO_BITS] = {0};
  set_id(bits,0x4242);
  bool ok = true;
  for(size_t i=0; i < sizeof Want_lost / sizeof Want_lost[0]; i++){
    int16_t pcm[P25_AUDIO_FRAME];
    ok &= p25_vocoder_decode(v,pcm,i == 0 ? bits : NULL,0,0) == Want_lost[i];
  }
  printf("%s lost AMBE+2 frames: repeated three times, then muted\n",ok ? "ok  " : "FAIL");
  Fails += !ok;
  p25_vocoder_destroy(v);
}

// D-STAR's AMBE (48 bits) by AMBE+2's rules: a clean frame spoken, one with errs2 4 repeated, a
// silent one muted, a lost one the last frame again (a repeat; after the silent one, silent too),
// and each frame's 48 bits reaching the back end as given (a lost one's, the last frame's)
static void dstar_ambe(void){
  struct p25_vocoder *v = p25_vocoder_create(P25_CODEC_AMBE);
  char const *name = p25_vocoder_name(P25_CODEC_AMBE);
  if(v == NULL || name == NULL || strcmp(name,PATTERN_NAME) != 0){
    printf("FAIL D-STAR AMBE: no vocoder\n");
    Fails++;
    p25_vocoder_destroy(v);
    return;
  }
  struct { uint16_t id; bool lost; int errs2; enum p25_voice want; uint16_t spoken; bool repeat; } const steps[] = {
    { 0x1234, false, 0, P25_VOICE_SPEECH, 0x1234, false },
    { 0x2345, false, 3, P25_VOICE_SPEECH, 0x2345, false },
    { 0x3456, false, 4, P25_VOICE_REPEAT, 0x2345, true },
    { 0x4567, true, 0, P25_VOICE_REPEAT, 0x2345, true },  // the last frame's bits again, with errs2 4
    { 0xff00, false, 0, P25_VOICE_MUTED, 0, false },
    { 0, true, 0, P25_VOICE_MUTED, 0, false },           // the silent frame again
    { 0x5678, false, 0, P25_VOICE_SPEECH, 0x5678, false },
  };
  bool ok = true;
  uint8_t last[P25_AMBE_INFO_BITS] = {0};
  uint32_t seed = 12345;
  for(size_t i=0; i < sizeof steps / sizeof steps[0]; i++){
    uint8_t bits[P25_AMBE_INFO_BITS];
    for(int k=16; k < P25_AMBE_INFO_BITS; k++){ // bits 16-47 vary from frame to frame
      seed = seed * 1103515245u + 12345u;
      bits[k] = (uint8_t)(seed >> 16 & 1);
    }
    set_id(bits,steps[i].id);
    if(!steps[i].lost)
      memcpy(last,bits,sizeof last);
    int16_t pcm[P25_AUDIO_FRAME];
    enum p25_voice const r = p25_vocoder_decode(v,pcm,steps[i].lost ? NULL : bits,0,steps[i].errs2);
    bool good = r == steps[i].want && Pattern_nbits == P25_AMBE_INFO_BITS && memcmp(Pattern_bits,last,sizeof last) == 0;
    if(r == P25_VOICE_MUTED)
      for(int k=0; k < P25_AUDIO_FRAME; k++)
        good &= pcm[k] == 0;
    else
      good &= pcm[0] == PATTERN_MAGIC && pcm[1] == VOCODER_AMBE && (uint16_t)pcm[2] == steps[i].spoken
        && pcm[3] == steps[i].repeat;
    if(!good)
      printf("FAIL D-STAR AMBE step %zu: %d, frame %04x%s\n",i,(int)r,(uint16_t)pcm[2],pcm[3] ? " repeated" : "");
    ok &= good;
  }
  printf("%s D-STAR AMBE: spoken, repeated, muted and lost by AMBE+2's rules\n",ok ? "ok  " : "FAIL");
  Fails += !ok;
  p25_vocoder_destroy(v);
}

int main(void){
  char const *imbe = p25_vocoder_name(P25_CODEC_IMBE);
  char const *ambe = p25_vocoder_name(P25_CODEC_AMBE2);
  bool const named = imbe != NULL && ambe != NULL && strcmp(imbe,PATTERN_NAME) == 0 && strcmp(ambe,PATTERN_NAME) == 0;
  printf("%s the vocoder is the stand-in: %s\n",named ? "ok  " : "FAIL",imbe != NULL ? imbe : "(none)");
  Fails += !named;
  pthread_mutex_init(&G.lock,NULL);
  G.fd = -1;
  G.pt = 125;
  G.data.ss_family = AF_INET;
  G.status.ss_family = AF_INET;
  phase1();
  phase2();
  lost_ambe();
  dstar_ambe();
  printf("%s\n",Fails == 0 ? "ALL PASS" : "FAILED");
  return Fails != 0;
}
