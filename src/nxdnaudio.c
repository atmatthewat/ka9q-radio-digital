// Voice output for the NXDN decoder: clear EHR and EFR frames to 8 kHz speech on a ka9q-radio audio
// stream (see nxdnaudio.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdlib.h>
#include <string.h>

#include "misc.h"
#include "timing.h"
#include "p25p1unit.h"
#include "p25p2unit.h"
#include "nxdnaudio.h"

// Theory of operation
//
// What comes in. The call tracker (nxdntrunk.c) decides which frames may be heard: only voice it has
// labelled clear reaches this module, in order, with the time its frame was on the air. Voice is
// never decrypted here or anywhere: a frame known to be encrypted does not come.
//
// The vocoders (1-A 7.1). NXDN's voice is AMBE+2 at two rates. Half rate (EHR): 49 information
// bits each 20 ms, sent as 72 bits with their FEC: the coding of P25 Phase 2 and DMR, so
// p25p2_ambe_decode() recovers the bits and their error counts and the half rate vocoder speaks
// them. Full rate (EFR): 88 information bits sent as 144, the frame of P25 Phase 1, so
// p25_imbe_decode() and the full rate vocoder. 1-A 7.2's test patterns decode to its stated
// information bits through both (checked when this was written). p25_vocoder_decode() (p25audio.c,
// and the vocoder of vocoder.h) makes 160 samples at 8 kHz from each, repeating or muting as its rules say, and
// p25_audio_pcm() numbers, stamps, paces and sends them with the status radiod sends with its own
// streams, so monitor and pcmrecord take the stream as they take radiod's.
//
// Where the frames are (1-A figure 4.6-2). A voice frame's two halves each carry two half rate
// frames or one full rate frame. At 4800 bps a traffic frame lasts 80 ms and carries 80 ms of half
// rate speech; at 9600 bps one lasts 40 ms and carries 40 ms of full rate speech, or 80 ms of half
// rate (the voice frames then alternate with frames of FACCH1, as on the 9600 bps recording). So the
// second half's speech begins 40 ms (half rate) or 20 ms (full rate) after the first's, and the next
// voice frame's follows on: frame times keep the speech in step whichever the rate.
//
// Timing, as dmraudio.c. The RTP clock runs at 8 kHz from the sender time of the first frame, 160 a
// frame. A frame later than the next one due means frames went missing (a frame lost, or a half
// carrying FACCH1 in place of voice): up to Max_fill of them go to the vocoder as lost, so the gap
// keeps its length (the vocoder repeats the last good frame, then mutes); a longer gap, a frame more
// than a frame early, or a change of rate ends the transmission and starts a new one. A transmission
// whose next frame is Timeout late ends by itself (nxdn_audio_poll()), so monitor's squelch closes.

static int64_t const Frame_ns = 20 * 1000000LL;      // one vocoder frame, either rate
static int64_t const Max_fill = 500 * 1000000LL;     // longest gap filled with lost frames
static int64_t const Timeout = 1000 * 1000000LL;     // a transmission ends this long after its last frame

struct nxdn_audio {
  struct p25_audio *out;
  struct p25_vocoder *half;     // EHR
  struct p25_vocoder *full;     // EFR, made when first needed
  bool full_tried;
  uint32_t ssrc;
  bool active;
  bool full_rate;               // the transmission's rate, while active
  int64_t next;                 // sender time the next frame is due, while active
  struct nxdn_audio_stats stats;
};

struct nxdn_audio *nxdn_audio_create(struct p25_audio_group *group,uint32_t ssrc){
  if(group == NULL || p25_vocoder_name(P25_CODEC_AMBE2) == NULL)
    return NULL;
  struct nxdn_audio *a = calloc(1,sizeof *a);
  if(a == NULL)
    return NULL;
  a->ssrc = ssrc;
  a->out = p25_audio_create(group,NULL,ssrc);
  a->half = p25_vocoder_create(P25_CODEC_AMBE2);
  if(a->out == NULL || a->half == NULL){
    nxdn_audio_destroy(a);
    return NULL;
  }
  return a;
}

void nxdn_audio_destroy(struct nxdn_audio *a){
  if(a == NULL)
    return;
  nxdn_audio_end(a);
  p25_audio_destroy(a->out);
  p25_vocoder_destroy(a->half);
  p25_vocoder_destroy(a->full);
  FREE(a);
}

void nxdn_audio_end(struct nxdn_audio *a){
  if(a == NULL || !a->active)
    return;
  p25_audio_end(a->out);
  a->active = false;
}

bool nxdn_audio_active(struct nxdn_audio const *a){
  return a != NULL && a->active;
}

// One frame of the transmission's rate (bits NULL: lost) at sender time 'when'
static void decode(struct nxdn_audio *a,uint8_t const *bits,int64_t when){
  int16_t pcm[P25_AUDIO_FRAME];
  enum p25_voice v;
  if(bits == NULL)
    v = p25_vocoder_decode(a->full_rate ? a->full : a->half,pcm,NULL,0,0);
  else if(a->full_rate){
    struct p25_imbe f;
    p25_imbe_decode(&f,bits);
    v = p25_vocoder_decode(a->full,pcm,f.u,f.e0,f.total);
  } else {
    struct p25p2_ambe f;
    p25p2_ambe_decode(&f,bits);
    v = p25_vocoder_decode(a->half,pcm,f.bits,f.data_errors[0],f.data_errors[0] + f.data_errors[1]);
  }
  if(v == P25_VOICE_REPEAT)
    a->stats.repeats++;
  else if(v == P25_VOICE_MUTED)
    a->stats.muted++;
  p25_audio_pcm(a->out,pcm,P25_AUDIO_FRAME,when);
}

void nxdn_audio_frame(struct nxdn_audio *a,uint8_t const *bits,bool full_rate,int64_t when){
  if(a == NULL || bits == NULL)
    return;
  if(full_rate && a->full == NULL){
    if(!a->full_tried){
      a->full_tried = true;
      a->full = p25_vocoder_create(P25_CODEC_IMBE);
    }
    if(a->full == NULL){
      a->stats.dropped++;
      return;
    }
  }
  if(when == 0)
    when = gps_time_ns();
  if(a->active){
    int64_t const late = when - a->next;
    if(full_rate != a->full_rate || late > Max_fill || late < -Frame_ns)
      nxdn_audio_end(a); // another rate, too long a gap to fill, or out of order: a new transmission
    else {
      // Fill the frames that are missing, keeping the gap's length (half a frame of slack)
      while(when - a->next >= Frame_ns / 2){
        decode(a,NULL,a->next);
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
  decode(a,bits,when);
  a->stats.frames++;
  if(full_rate)
    a->stats.full_rate++;
  a->next = when + Frame_ns;
}

void nxdn_audio_half(struct nxdn_audio *a,int half,uint8_t const bits[NXDN_VOICE_HALF_BITS],bool full_rate,int64_t frame_when){
  if(a == NULL || bits == NULL || half < 0 || half > 1)
    return;
  if(frame_when == 0)
    frame_when = gps_time_ns();
  if(full_rate){
    nxdn_audio_frame(a,bits,true,frame_when + half * Frame_ns);
    return;
  }
  for(int k=0; k < 2; k++)
    nxdn_audio_frame(a,bits + k * NXDN_EHR_BITS,false,frame_when + (2 * half + k) * Frame_ns);
}

void nxdn_audio_poll(struct nxdn_audio *a,int64_t when){
  if(a == NULL || !a->active)
    return;
  if(when == 0)
    when = gps_time_ns();
  if(when - a->next > Timeout)
    nxdn_audio_end(a);
}

void nxdn_audio_set_stream(struct nxdn_audio *a,uint32_t ssrc,char const *description){
  if(a == NULL)
    return;
  if(ssrc != a->ssrc){
    nxdn_audio_end(a); // p25_audio_set_stream() would end it too, without telling us
    a->ssrc = ssrc;
  }
  p25_audio_set_stream(a->out,ssrc,description);
}

void nxdn_audio_set_signal(struct nxdn_audio *a,double frequency,float bb_power,float n0,float low,float high){
  if(a == NULL)
    return;
  p25_audio_set_signal(a->out,bb_power,n0,low,high);
  p25_audio_poll(a->out,frequency,0); // the frequency for the status; p25audio's own timeout never fires here
}

void nxdn_audio_get_stats(struct nxdn_audio const *a,struct nxdn_audio_stats *stats){
  if(a == NULL || stats == NULL)
    return;
  *stats = a->stats;
}
