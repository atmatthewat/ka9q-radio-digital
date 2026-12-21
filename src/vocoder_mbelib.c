// The vocoder back end on mbelib (github.com/szechyjs/mbelib; make VOCODER=mbelib, the default when
// mbelib.h is found): its parameter decoding, spectral amplitude enhancement and synthesis, for IMBE
// and AMBE+2. The frame rules are the caller's (vocoder.h); mbe_processImbe4400Dataf() and
// mbe_processAmbe2450Dataf(), which have rules of their own, are not used, but the calls here are
// the ones they make, in the same order
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <mbelib.h>

#include "vocoder.h"

static int const Uvquality = 3;           // mbelib unvoiced synthesis quality, as its own programs use
static float const Mbe_gain = 7;          // mbelib's float output to 16-bit PCM, as its mbe_floattoshort()

struct vocoder {
  enum vocoder_codec codec;
  mbe_parms cur,prev,enhanced;
};

char const *vocoder_name(enum vocoder_codec codec){
  if(codec == VOCODER_IMBE || codec == VOCODER_AMBE2)
    return "mbelib " MBELIB_VERSION;
  return NULL;
}

struct vocoder *vocoder_create(enum vocoder_codec codec){
  if(vocoder_name(codec) == NULL)
    return NULL;
  struct vocoder *v = calloc(1,sizeof *v);
  if(v == NULL)
    return NULL;
  v->codec = codec;
  vocoder_reset(v);
  return v;
}

void vocoder_free(struct vocoder *v){
  free(v);
}

void vocoder_reset(struct vocoder *v){
  if(v != NULL)
    mbe_initMbeParms(&v->cur,&v->prev,&v->enhanced);
}

enum vocoder_take vocoder_frame(struct vocoder *v,uint8_t const *bits,int e0,int et){
  (void)e0; (void)et; // mbelib's own rules would use them; the caller's have
  char d[VOCODER_IMBE_BITS]; // mbelib's imbe_d[88] or ambe_d[49]: the order of vocoder.h
  int const n = v->codec == VOCODER_IMBE ? VOCODER_IMBE_BITS : VOCODER_AMBE2_BITS;
  for(int i=0; i < n; i++)
    d[i] = (char)(bits[i] & 1);
  if(v->codec == VOCODER_IMBE)
    return mbe_decodeImbe4400Parms(d,&v->cur,&v->prev) == 0 ? VOCODER_PARAMS : VOCODER_INVALID;
  // 2: an erasure frame; 3: a tone frame, which mbelib does not synthesize
  switch(mbe_decodeAmbe2450Parms(d,&v->cur,&v->prev)){
  case 0:
    return VOCODER_PARAMS;
  case 2:
  case 3:
    return VOCODER_SILENCE;
  default:
    return VOCODER_INVALID;
  }
}

void vocoder_synth(struct vocoder *v,int16_t pcm[VOCODER_FRAME],bool repeat){
  if(repeat)
    mbe_useLastMbeParms(&v->cur,&v->prev);
  float f[VOCODER_FRAME];
  mbe_moveMbeParms(&v->cur,&v->prev);
  mbe_spectralAmpEnhance(&v->cur);
  mbe_synthesizeSpeechf(f,&v->cur,&v->enhanced,Uvquality);
  mbe_moveMbeParms(&v->cur,&v->enhanced);
  for(int i=0; i < VOCODER_FRAME; i++){
    float const s = Mbe_gain * f[i];
    pcm[i] = (int16_t)(s > 32767 ? 32767 : s < -32767 ? -32767 : lrintf(s));
  }
}
