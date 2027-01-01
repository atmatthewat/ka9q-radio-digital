// Voice output for the YSF decoder (see ysfaudio.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (YSF)
// The timing rules are nxdnaudio.c's (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later)
#include <stdlib.h>
#include <string.h>

#include "misc.h"
#include "timing.h"
#include "p25p1unit.h"
#include "ysfaudio.h"

// Theory of operation
//
// The vocoders. DN voice is AMBE+2 half rate: the 49 information bits come out of the repetition code
// (ysffec.c) in the order the vocoder takes them, and the votes that were not unanimous stand in for
// the error counts of its repeat and mute rules. VW voice is IMBE full rate, sent as P25 Phase 1
// sends it, so p25_imbe_decode() recovers its 88 bits and error counts. p25_vocoder_decode() makes
// 160 samples at 8 kHz from each, and p25_audio_pcm() numbers, stamps, paces and sends them with the
// status radiod sends with its own streams, so monitor and pcmrecord take the stream as theirs.
//
// Timing, as nxdnaudio.c. Each 100 ms frame carries five 20 ms voice frames, one in each block. The
// RTP clock runs at 8 kHz from the sender time of the first, 160 a frame. A frame later than the next
// one due means frames went missing: up to Max_fill of them go to the vocoder as lost, so the gap
// keeps its length (the vocoder repeats the last good frame, then mutes); a longer gap, a frame more
// than a frame early, or a change of rate ends the transmission and starts a new one. A transmission
// whose next frame is Timeout late ends by itself (ysf_audio_poll()), so monitor's squelch closes.

static int64_t const Frame_ns = 20 * 1000000LL;      // one vocoder frame, either rate
static int64_t const Max_fill = 500 * 1000000LL;     // longest gap filled with lost frames
static int64_t const Timeout = 1000 * 1000000LL;     // a transmission ends this long after its last frame

struct ysf_audio {
  struct p25_audio *out;
  struct p25_vocoder *half;     // DN
  struct p25_vocoder *full;     // VW, made when first needed
  bool full_tried;
  bool active;
  bool full_rate;               // the transmission's rate, while active
  int64_t next;                 // sender time the next frame is due, while active
  struct ysf_audio_stats stats;
};

struct ysf_audio *ysf_audio_create(struct p25_audio_group *group,uint32_t ssrc){
  if(group == NULL || p25_vocoder_name(P25_CODEC_AMBE2) == NULL)
    return NULL;
  struct ysf_audio *a = calloc(1,sizeof *a);
  if(a == NULL)
    return NULL;
  a->out = p25_audio_create(group,NULL,ssrc);
  a->half = p25_vocoder_create(P25_CODEC_AMBE2);
  if(a->out == NULL || a->half == NULL){
    ysf_audio_destroy(a);
    return NULL;
  }
  return a;
}

void ysf_audio_destroy(struct ysf_audio *a){
  if(a == NULL)
    return;
  ysf_audio_end(a);
  p25_audio_destroy(a->out);
  p25_vocoder_destroy(a->half);
  p25_vocoder_destroy(a->full);
  FREE(a);
}

void ysf_audio_end(struct ysf_audio *a){
  if(a == NULL || !a->active)
    return;
  p25_audio_end(a->out);
  a->active = false;
}

bool ysf_audio_active(struct ysf_audio const *a){
  return a != NULL && a->active;
}

// One frame of the transmission's rate at sender time 'when': its information bits and error
// counts, or bits NULL for a lost one
static void decode(struct ysf_audio *a,uint8_t const *bits,int e0,int total,int64_t when){
  int16_t pcm[P25_AUDIO_FRAME];
  enum p25_voice const v = p25_vocoder_decode(a->full_rate ? a->full : a->half,pcm,bits,e0,total);
  if(v == P25_VOICE_REPEAT)
    a->stats.repeats++;
  else if(v == P25_VOICE_MUTED)
    a->stats.muted++;
  p25_audio_pcm(a->out,pcm,P25_AUDIO_FRAME,when);
}

// Fit the frame at 'when' into the transmission, starting one if need be. False: it is dropped
static bool place(struct ysf_audio *a,bool full_rate,int64_t *when){
  if(full_rate && a->full == NULL){
    if(!a->full_tried){
      a->full_tried = true;
      a->full = p25_vocoder_create(P25_CODEC_IMBE);
    }
    if(a->full == NULL){
      a->stats.dropped++;
      return false;
    }
  }
  if(*when == 0)
    *when = gps_time_ns();
  if(a->active){
    int64_t const late = *when - a->next;
    if(full_rate != a->full_rate || late > Max_fill || late < -Frame_ns)
      ysf_audio_end(a); // another rate, too long a gap to fill, or out of order: a new transmission
    else {
      // Fill the frames that are missing, keeping the gap's length (half a frame of slack)
      while(*when - a->next >= Frame_ns / 2){
        decode(a,NULL,0,0,a->next);
        a->stats.lost++;
        a->next += Frame_ns;
      }
    }
  }
  if(!a->active){
    a->full_rate = full_rate;
    p25_vocoder_reset(full_rate ? a->full : a->half);
    a->active = true;
    a->stats.spurts++;
  }
  return true;
}
static void placed(struct ysf_audio *a,int64_t when){
  a->stats.frames++;
  if(a->full_rate)
    a->stats.full_rate++;
  a->next = when + Frame_ns;
}

void ysf_audio_dn(struct ysf_audio *a,struct ysf_ambe const *frame,int64_t when){
  if(a == NULL || frame == NULL || !place(a,false,&when))
    return;
  decode(a,frame->bits,ysf_dn_golay_scale(frame->errors_u0),ysf_dn_golay_scale(frame->errors),when);
  placed(a,when);
}

void ysf_audio_vw(struct ysf_audio *a,uint8_t const bits[YSF_VW_VOICE_BITS],int64_t when){
  if(a == NULL || bits == NULL || !place(a,true,&when))
    return;
  struct p25_imbe f;
  p25_imbe_decode(&f,bits);
  decode(a,f.u,f.e0,f.total,when);
  placed(a,when);
}

void ysf_audio_poll(struct ysf_audio *a,int64_t when){
  if(a == NULL || !a->active)
    return;
  if(when == 0)
    when = gps_time_ns();
  if(when - a->next > Timeout)
    ysf_audio_end(a);
}

void ysf_audio_set_description(struct ysf_audio *a,char const *description){
  if(a == NULL)
    return;
  p25_audio_set_stream(a->out,0,description); // 0: the stream's own SSRC, whatever it was given
}

void ysf_audio_set_signal(struct ysf_audio *a,double frequency,float bb_power,float n0,float low,float high){
  if(a == NULL)
    return;
  p25_audio_set_signal(a->out,bb_power,n0,low,high);
  p25_audio_poll(a->out,frequency,0); // the frequency for the status; p25audio's own timeout never fires here
}

void ysf_audio_get_stats(struct ysf_audio const *a,struct ysf_audio_stats *stats){
  if(a == NULL || stats == NULL)
    return;
  *stats = a->stats;
}
