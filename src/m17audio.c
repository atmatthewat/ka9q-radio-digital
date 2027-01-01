// Voice output for the M17 decoder (see m17audio.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (M17)
// The timing rules are nxdnaudio.c's (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later)
#include <stdlib.h>
#include <string.h>

#if HAVE_CODEC2
#include <codec2/codec2.h>
#include <codec2/version.h>
#endif

#include "misc.h"
#include "timing.h"
#include "m17audio.h"

// Theory of operation
//
// The codec. A voice stream frame (40 ms) carries two 20 ms frames of Codec 2 at 3200 bit/s, 8 bytes
// each; a voice+data stream's carries one 40 ms frame of Codec 2 at 1600 bit/s in its first 8 bytes
// (M17 2.2, section 4.2). Codec 2 (David Rowe's, LGPL-2.1, linked when the build finds it) makes
// 8 kHz speech of them, 320 samples a stream frame, which p25_audio_pcm() numbers, stamps, paces and
// sends with the status radiod sends with its own streams, so monitor and pcmrecord take the stream
// as theirs. Its speech stream is p25_audio_create_pcm()'s, which needs no P25 vocoder.
//
// Lost frames. A stream frame has no CRC over its payload: one the convolutional decoder had to
// change too many bits of (M17_MAX_STREAM_ERRORS) is erased by the caller. Codec 2 has no concealment
// of its own, so a lost or erased frame is the last good one again, once, then silence (the
// specification lets a receiver repeat or play silence, never pass a substitute on as received).
//
// Timing, as nxdnaudio.c. The RTP clock runs at 8 kHz from the sender time of the transmission's first
// frame, 320 a frame. A frame later than the next one due means frames went missing: up to Max_fill of
// them are concealed, so the gap keeps its length; a longer gap, or a frame more than a frame early,
// ends the transmission and starts a new one. A transmission whose next frame is Timeout late ends by
// itself (m17_audio_poll()), so monitor's squelch closes.

enum { Frame_samples = 320 };   // 40 ms at 8 kHz
static int64_t const Frame_ns = 40 * 1000000LL;
static int64_t const Max_fill = 500 * 1000000LL;     // longest gap filled with lost frames
static int64_t const Timeout = 1000 * 1000000LL;     // a transmission ends this long after its last frame

struct m17_audio {
  struct p25_audio *out;
#if HAVE_CODEC2
  struct CODEC2 *full,*half;    // 3200 and 1600 bit/s
#endif
  bool active;
  int64_t next;                 // sender time the next frame is due, while active
  bool have_last;               // a good frame to repeat
  bool repeated;                // and it has been, since
  uint8_t last[M17_PAYLOAD_BYTES];
  bool last_half;
  struct m17_audio_stats stats;
};

char const *m17_codec_name(void){
#if HAVE_CODEC2
  return "Codec 2 " CODEC2_VERSION;
#else
  return NULL;
#endif
}

struct m17_audio *m17_audio_create(struct p25_audio_group *group,uint32_t ssrc){
  if(group == NULL || m17_codec_name() == NULL)
    return NULL;
  struct m17_audio *a = calloc(1,sizeof *a);
  if(a == NULL)
    return NULL;
  a->out = p25_audio_create_pcm(group,ssrc);
#if HAVE_CODEC2
  a->full = codec2_create(CODEC2_MODE_3200);
  a->half = codec2_create(CODEC2_MODE_1600);
  if(a->full == NULL || a->half == NULL || codec2_samples_per_frame(a->full) * 2 != Frame_samples
     || codec2_samples_per_frame(a->half) != Frame_samples || codec2_bytes_per_frame(a->full) != 8
     || codec2_bytes_per_frame(a->half) != 8){
    m17_audio_destroy(a);
    return NULL;
  }
#endif
  if(a->out == NULL){
    m17_audio_destroy(a);
    return NULL;
  }
  return a;
}

void m17_audio_destroy(struct m17_audio *a){
  if(a == NULL)
    return;
  m17_audio_end(a);
  p25_audio_destroy(a->out);
#if HAVE_CODEC2
  if(a->full != NULL)
    codec2_destroy(a->full);
  if(a->half != NULL)
    codec2_destroy(a->half);
#endif
  FREE(a);
}

void m17_audio_end(struct m17_audio *a){
  if(a == NULL || !a->active)
    return;
  p25_audio_end(a->out);
  a->active = false;
}

bool m17_audio_active(struct m17_audio const *a){
  return a != NULL && a->active;
}

// One frame's speech at sender time 'when': its payload, or NULL for a lost one
static void play(struct m17_audio *a,uint8_t const *payload,bool half_rate,int64_t when){
  int16_t pcm[Frame_samples];
  memset(pcm,0,sizeof pcm);
  if(payload == NULL){
    if(a->have_last && !a->repeated){
      payload = a->last;
      half_rate = a->last_half;
      a->repeated = true;
      a->stats.repeats++;
    } else
      a->stats.muted++;
  } else {
    memcpy(a->last,payload,M17_PAYLOAD_BYTES);
    a->last_half = half_rate;
    a->have_last = true;
    a->repeated = false;
  }
#if HAVE_CODEC2
  if(payload != NULL){
    if(half_rate)
      codec2_decode(a->half,pcm,payload);
    else {
      codec2_decode(a->full,pcm,payload);
      codec2_decode(a->full,pcm + Frame_samples / 2,payload + 8);
    }
  }
#endif
  p25_audio_pcm(a->out,pcm,Frame_samples,when);
}

// Codec 2's decoders keep the speech's history from frame to frame: a transmission starts with new ones,
// none of the last one's in it. (Kept if new ones cannot be had)
static void fresh_decoders(struct m17_audio *a){
#if HAVE_CODEC2
  struct CODEC2 * const full = codec2_create(CODEC2_MODE_3200), * const half = codec2_create(CODEC2_MODE_1600);
  if(full == NULL || half == NULL){
    if(full != NULL)
      codec2_destroy(full);
    if(half != NULL)
      codec2_destroy(half);
    return;
  }
  codec2_destroy(a->full);
  codec2_destroy(a->half);
  a->full = full;
  a->half = half;
#else
  (void)a;
#endif
}

void m17_audio_frame(struct m17_audio *a,uint8_t const payload[M17_PAYLOAD_BYTES],bool half_rate,bool erased,int64_t when){
  if(a == NULL || payload == NULL)
    return;
  if(when == 0)
    when = gps_time_ns();
  if(a->active){
    int64_t const late = when - a->next;
    if(late > Max_fill || late < -Frame_ns)
      m17_audio_end(a); // too long a gap to fill, or out of order: a new transmission
    else {
      // Fill the frames that are missing, keeping the gap's length (half a frame of slack)
      while(when - a->next >= Frame_ns / 2){
        play(a,NULL,half_rate,a->next);
        a->stats.lost++;
        a->next += Frame_ns;
      }
    }
  }
  if(!a->active){
    a->active = true;
    a->have_last = false;
    a->stats.spurts++;
    fresh_decoders(a);
  }
  if(erased){
    play(a,NULL,half_rate,when);
    a->stats.erased++;
  } else
    play(a,payload,half_rate,when);
  a->stats.frames++;
  a->next = when + Frame_ns;
}

void m17_audio_poll(struct m17_audio *a,int64_t when){
  if(a == NULL || !a->active)
    return;
  if(when == 0)
    when = gps_time_ns();
  if(when - a->next > Timeout)
    m17_audio_end(a);
}

void m17_audio_set_description(struct m17_audio *a,char const *description){
  if(a == NULL)
    return;
  p25_audio_set_stream(a->out,0,description); // 0: the stream's own SSRC, whatever it was given
}

void m17_audio_set_signal(struct m17_audio *a,double frequency,float bb_power,float n0,float low,float high){
  if(a == NULL)
    return;
  p25_audio_set_signal(a->out,bb_power,n0,low,high);
  p25_audio_poll(a->out,frequency,0); // the frequency for the status; p25audio's own timeout never fires here
}

void m17_audio_get_stats(struct m17_audio const *a,struct m17_audio_stats *stats){
  if(a == NULL || stats == NULL)
    return;
  *stats = a->stats;
}
