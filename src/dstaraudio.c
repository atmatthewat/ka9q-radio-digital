// Voice output for the D-STAR decoder (see dstaraudio.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (D-STAR)
// The timing rules are nxdnaudio.c's (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later)
#include <stdlib.h>
#include <string.h>

#include "misc.h"
#include "timing.h"
#include "dstaraudio.h"

// Theory of operation
//
// The vocoder. Each voice frame carries one AMBE frame (vocoder.h, VOCODER_AMBE): dstar_ambe_decode()
// gives its 48 information bits and the bits corrected in u0 and u1, and p25_vocoder_decode() applies
// the repeat and mute rules (a frame dstar_ambe_erased() says is noise or has c0 known wrong goes to
// it as a lost one, its bits unread) and makes 160 samples at 8 kHz, which p25_audio_pcm() numbers, stamps,
// paces and sends with the status radiod sends with its own streams, so monitor and pcmrecord take
// the stream as theirs.
//
// Timing, as nxdnaudio.c. The RTP clock runs at 8 kHz from the sender time of the transmission's first
// frame, 160 a frame. A frame later than the next one due means frames went missing: up to Max_fill of
// them go to the vocoder as lost, so the gap keeps its length (the vocoder repeats the last good frame,
// then mutes); a longer gap, or a frame more than a frame early, ends the transmission and starts a new
// one. A transmission whose next frame is Timeout late ends by itself (dstar_audio_poll()), so
// monitor's squelch closes.

static int64_t const Frame_ns = 20 * 1000000LL;
static int64_t const Max_fill = 500 * 1000000LL;     // longest gap filled with lost frames
static int64_t const Timeout = 1000 * 1000000LL;     // a transmission ends this long after its last frame

struct dstar_audio {
  struct p25_audio *out;
  struct p25_vocoder *vocoder;
  bool active;
  int64_t next;                 // sender time the next frame is due, while active
  struct dstar_audio_stats stats;
};

struct dstar_audio *dstar_audio_create(struct p25_audio_group *group,uint32_t ssrc){
  if(group == NULL || p25_vocoder_name(P25_CODEC_AMBE) == NULL)
    return NULL;
  struct dstar_audio *a = calloc(1,sizeof *a);
  if(a == NULL)
    return NULL;
  a->out = p25_audio_create(group,NULL,ssrc);
  a->vocoder = p25_vocoder_create(P25_CODEC_AMBE);
  if(a->out == NULL || a->vocoder == NULL){
    dstar_audio_destroy(a);
    return NULL;
  }
  return a;
}

void dstar_audio_destroy(struct dstar_audio *a){
  if(a == NULL)
    return;
  dstar_audio_end(a);
  p25_audio_destroy(a->out);
  p25_vocoder_destroy(a->vocoder);
  FREE(a);
}

void dstar_audio_end(struct dstar_audio *a){
  if(a == NULL || !a->active)
    return;
  p25_audio_end(a->out);
  a->active = false;
}

bool dstar_audio_active(struct dstar_audio const *a){
  return a != NULL && a->active;
}

// One frame at sender time 'when': its information bits and error counts, or bits NULL for a lost one
static void decode(struct dstar_audio *a,uint8_t const *bits,int e0,int total,int64_t when){
  int16_t pcm[P25_AUDIO_FRAME];
  enum p25_voice const v = p25_vocoder_decode(a->vocoder,pcm,bits,e0,total);
  if(v == P25_VOICE_REPEAT)
    a->stats.repeats++;
  else if(v == P25_VOICE_MUTED)
    a->stats.muted++;
  p25_audio_pcm(a->out,pcm,P25_AUDIO_FRAME,when);
}

void dstar_audio_frame(struct dstar_audio *a,struct dstar_ambe const *frame,int64_t when){
  if(a == NULL || frame == NULL)
    return;
  if(when == 0)
    when = gps_time_ns();
  if(a->active){
    int64_t const late = when - a->next;
    if(late > Max_fill || late < -Frame_ns)
      dstar_audio_end(a); // too long a gap to fill, or out of order: a new transmission
    else {
      // Fill the frames that are missing, keeping the gap's length (half a frame of slack)
      while(when - a->next >= Frame_ns / 2){
        decode(a,NULL,0,0,a->next);
        a->stats.lost++;
        a->next += Frame_ns;
      }
    }
  }
  if(!a->active){
    p25_vocoder_reset(a->vocoder);
    a->active = true;
    a->stats.spurts++;
  }
  if(dstar_ambe_erased(frame)){
    // Noise, or a word known wrong: concealed as a lost frame (the last frame repeated, or silence),
    // before anything (a silence code, say) is read from it
    decode(a,NULL,0,0,when);
    a->stats.erased++;
  } else
    decode(a,frame->bits,frame->data_errors[0],frame->data_errors[0] + frame->data_errors[1],when);
  a->stats.frames++;
  a->next = when + Frame_ns;
}

void dstar_audio_poll(struct dstar_audio *a,int64_t when){
  if(a == NULL || !a->active)
    return;
  if(when == 0)
    when = gps_time_ns();
  if(when - a->next > Timeout)
    dstar_audio_end(a);
}

void dstar_audio_set_description(struct dstar_audio *a,char const *description){
  if(a == NULL)
    return;
  p25_audio_set_stream(a->out,0,description); // 0: the stream's own SSRC, whatever it was given
}

void dstar_audio_set_signal(struct dstar_audio *a,double frequency,float bb_power,float n0,float low,float high){
  if(a == NULL)
    return;
  p25_audio_set_signal(a->out,bb_power,n0,low,high);
  p25_audio_poll(a->out,frequency,0); // the frequency for the status; p25audio's own timeout never fires here
}

void dstar_audio_get_stats(struct dstar_audio const *a,struct dstar_audio_stats *stats){
  if(a == NULL || stats == NULL)
    return;
  *stats = a->stats;
}
