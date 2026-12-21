// The vocoder back end for a build without one (make VOCODER=none): no codec, so the decoders send
// no speech. They still decode and log everything, and p25d still sends the vocoder frames (-F)
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <stddef.h>
#include <string.h>

#include "vocoder.h"

char const *vocoder_name(enum vocoder_codec codec){
  (void)codec;
  return NULL;
}

struct vocoder *vocoder_create(enum vocoder_codec codec){
  (void)codec;
  return NULL;
}

void vocoder_free(struct vocoder *v){
  (void)v;
}

void vocoder_reset(struct vocoder *v){
  (void)v;
}

enum vocoder_take vocoder_frame(struct vocoder *v,uint8_t const *bits,int e0,int et){
  (void)v; (void)bits; (void)e0; (void)et;
  return VOCODER_INVALID;
}

void vocoder_synth(struct vocoder *v,int16_t pcm[VOCODER_FRAME],bool repeat){
  (void)v; (void)repeat;
  memset(pcm,0,VOCODER_FRAME * sizeof pcm[0]);
}
