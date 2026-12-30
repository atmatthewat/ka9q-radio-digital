// A stand-in vocoder back end, for the tests only: it makes no speech, but 20 ms that say which frame
// they came from, so a test can see the frames come out of the decoders' output path. Built into the
// whole tree with make VOCODER=tests/vocoder/vocoder_pattern.c, and linked into tests/vocoder/seam.c
// whatever the tree was built with. Nothing in src/ knows of it: it is a back end added as any other
// would be, written from vocoder.h alone
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <stdlib.h>
#include <string.h>

#include "vocoder.h"
#include "vocoder_pattern.h"

struct vocoder {
  enum vocoder_codec codec;
  uint16_t taken;          // the frame vocoder_frame() took last
  uint16_t spoken;         // the frame vocoder_synth() spoke last
};

char const *vocoder_name(enum vocoder_codec codec){
  if(codec == VOCODER_IMBE || codec == VOCODER_AMBE2 || codec == VOCODER_AMBE)
    return PATTERN_NAME;
  return NULL;
}

struct vocoder *vocoder_create(enum vocoder_codec codec){
  if(vocoder_name(codec) == NULL)
    return NULL;
  struct vocoder *v = calloc(1,sizeof *v);
  if(v != NULL)
    v->codec = codec;
  return v;
}

void vocoder_free(struct vocoder *v){
  free(v);
}

void vocoder_reset(struct vocoder *v){
  if(v == NULL)
    return;
  v->taken = 0;
  v->spoken = 0;
}

uint8_t Pattern_bits[88];
int Pattern_nbits;

// A frame is known by its first 16 information bits, msb first
enum vocoder_take vocoder_frame(struct vocoder *v,uint8_t const *bits,int e0,int et){
  (void)e0; (void)et;
  Pattern_nbits = v->codec == VOCODER_IMBE ? VOCODER_IMBE_BITS : v->codec == VOCODER_AMBE2 ? VOCODER_AMBE2_BITS : VOCODER_AMBE_BITS;
  memcpy(Pattern_bits,bits,(size_t)Pattern_nbits);
  uint16_t id = 0;
  for(int i=0; i < 16; i++)
    id = (uint16_t)(id << 1 | (bits[i] & 1));
  if((id >> 8) == PATTERN_REFUSE)
    return v->codec == VOCODER_IMBE ? VOCODER_INVALID : VOCODER_SILENCE;
  v->taken = id;
  return VOCODER_PARAMS;
}

void vocoder_synth(struct vocoder *v,int16_t pcm[VOCODER_FRAME],bool repeat){
  if(!repeat)
    v->spoken = v->taken;
  pcm[0] = PATTERN_MAGIC;
  pcm[1] = (int16_t)v->codec;
  pcm[2] = (int16_t)v->spoken;
  pcm[3] = repeat;
  for(int i=4; i < VOCODER_FRAME; i++)
    pcm[i] = (int16_t)(v->spoken ^ i);
}
