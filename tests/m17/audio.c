// m17-audio: each transmission's speech decoded afresh. Codec 2's decoders keep the speech's history
// from frame to frame: encoded silence after another transmission (a tone) must decode to the level it
// has from a new decoder, at 3200 and at 1600 bit/s. m17audio.c included, the PCM it sends caught
// Copyright 2026, Chris Hanson
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "p25audio.h"
static int16_t Caught[320];
static int Caught_count;
static void caught_pcm(struct p25_audio *a,int16_t const *pcm,int count,int64_t when){
  (void)a;
  (void)when;
  Caught_count = count < 320 ? count : 320;
  memcpy(Caught,pcm,(size_t)Caught_count * sizeof pcm[0]);
}
#define p25_audio_pcm caught_pcm
#include "m17audio.c"
#undef p25_audio_pcm

#if HAVE_CODEC2
static int failures = 0,checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } while(0)

// One M17 payload (16 bytes) of 40 ms of samples: two 3200 frames, or one 1600 frame and 8 bytes of data
static void encode(uint8_t payload[16],int16_t const pcm[320],bool half){
  memset(payload,0,16);
  struct CODEC2 *c = codec2_create(half ? CODEC2_MODE_1600 : CODEC2_MODE_3200);
  // (a new encoder each time: what the decoder is given is the same, transmission or not)
  if(half)
    codec2_encode(c,payload,(short *)pcm);
  else {
    codec2_encode(c,payload,(short *)pcm);
    codec2_encode(c,payload + 8,(short *)pcm + 160);
  }
  codec2_destroy(c);
}
#endif

int main(void){
#if !HAVE_CODEC2
  printf("SKIPPED: built without Codec 2, no voice checks\nm17-audio: 0 checks, 0 failed\n");
  return 0;
#else
  struct p25_audio_group *group = p25_audio_open("239.26.9.44",NULL,0,0,NULL); // ttl 0: this host only
  if(group == NULL){
    printf("SKIPPED: can't open the output group 239.26.9.44 (no multicast here?), no voice checks\nm17-audio: 0 checks, 0 failed\n");
    return 0;
  }
  int16_t silence[320],tone[320];
  memset(silence,0,sizeof silence);
  for(int i=0; i < 320; i++)
    tone[i] = (int16_t)lrint(8000.0 * sin(2 * M_PI * 440.0 * i / 8000.0));
  int64_t const T0 = 1450000000LL * BILLION, Frame = 40 * MILLION;
  for(int half=0; half < 2; half++){
    uint8_t quiet[16],loud[16];
    encode(quiet,silence,half);
    encode(loud,tone,half);
    // A new decoder's first frame of silence
    struct m17_audio *a = m17_audio_create(group,1);
    CHECK(a != NULL,"audio");
    if(a == NULL)
      continue;
    Caught_count = 0;
    m17_audio_frame(a,quiet,half,false,T0);
    int16_t fresh[320];
    int const n = Caught_count;
    memcpy(fresh,Caught,sizeof fresh);
    m17_audio_destroy(a);
    CHECK(n == 320,"%d samples a frame",n);
    // The same after a second of tone, ended, ten seconds later
    a = m17_audio_create(group,1);
    for(int i=0; i < 25; i++)
      m17_audio_frame(a,loud,half,false,T0 + i * Frame);
    m17_audio_end(a);
    Caught_count = 0;
    m17_audio_frame(a,quiet,half,false,T0 + 10 * BILLION);
    double rms = 0, fresh_rms = 0;
    for(int i=0; i < 320; i++){
      rms += (double)Caught[i] * Caught[i];
      fresh_rms += (double)fresh[i] * fresh[i];
    }
    // (not to the sample: Codec 2's random phases come from one generator for all its decoders. The last
    // transmission's history left in, the level is several times a new decoder's)
    CHECK(Caught_count == 320 && sqrt(rms / 320) <= 1.5 * sqrt(fresh_rms / 320) + 5.0,
          "%d bit/s: silence after another transmission not as from a new decoder (rms %.1f, new %.1f)",
          half ? 1600 : 3200,sqrt(rms / 320),sqrt(fresh_rms / 320));
    m17_audio_destroy(a);
  }
  p25_audio_close(group);
  printf("m17-audio: %d checks, %d failed\n",checks,failures);
  return failures != 0;
#endif
}
