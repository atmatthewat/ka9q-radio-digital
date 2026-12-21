// nombetest: p25audio built without mbelib reports that no vocoder is available
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include "p25audio.h"
int main(void){
  int fails = 0;
  char const *name = p25_vocoder_name(P25_CODEC_IMBE);
  printf("%s p25_vocoder_name() is NULL without mbelib\n",name == NULL ? "PASS" : "FAIL"); fails += name != NULL;
  struct p25_vocoder *v = p25_vocoder_create(P25_CODEC_IMBE);
  printf("%s p25_vocoder_create() is NULL without mbelib\n",v == NULL ? "PASS" : "FAIL"); fails += v != NULL;
  struct p25_audio_group *g = p25_audio_open("239.25.7.2",NULL,0,0,NULL);
  printf("%s p25_audio_open() still works\n",g != NULL ? "PASS" : "FAIL"); fails += g == NULL;
  struct p25_audio *a = p25_audio_create(g,NULL,1);
  printf("%s p25_audio_create() is NULL without a vocoder\n",a == NULL ? "PASS" : "FAIL"); fails += a != NULL;
  p25_audio_frame(a,NULL,0); p25_audio_poll(a,0,0); p25_audio_destroy(a); // NULL-safe
  p25_audio_close(g);
  return fails;
}
