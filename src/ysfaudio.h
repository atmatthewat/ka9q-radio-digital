// Voice output for the YSF decoder: DN (V/D mode 2) AMBE+2 frames and Voice FR (VW) IMBE frames,
// decoded to 8 kHz speech and sent as a ka9q-radio audio stream, one stream per channel
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (YSF)
// Adapted from nxdnaudio.h (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later)
#ifndef _YSFAUDIO_H
#define _YSFAUDIO_H 1

#include <stdbool.h>
#include <stdint.h>

#include "ysffec.h"
#include "p25audio.h"

// One stream: one SSRC on the shared output group (p25_audio_open()), used by one thread at a time
struct ysf_audio;
// NULL without a group or without the half rate vocoder. The full rate vocoder is made when a
// full rate frame first comes; without it full rate frames are counted and dropped
struct ysf_audio *ysf_audio_create(struct p25_audio_group *group,uint32_t ssrc);
void ysf_audio_destroy(struct ysf_audio *a);  // ends a transmission in progress

// One DN frame (ysf_dn_voice()) at sender time 'when' (ns since the GPS epoch; 0: our clock)
void ysf_audio_dn(struct ysf_audio *a,struct ysf_ambe const *frame,int64_t when);
// One VW frame as sent (ysf_vw_voice())
void ysf_audio_vw(struct ysf_audio *a,uint8_t const bits[YSF_VW_VOICE_BITS],int64_t when);
// The transmission is over (a terminator, the lock lost)
void ysf_audio_end(struct ysf_audio *a);
// The description the stream's status carries (e.g. "YSF N0CALL")
void ysf_audio_set_description(struct ysf_audio *a,char const *description);
// The channel's frequency and radiod's signal measurements for the status (see p25_audio_set_signal())
void ysf_audio_set_signal(struct ysf_audio *a,double frequency,float bb_power,float n0,float low,float high);
// The time now on the channel: ends a transmission whose next frame is more than a second late
void ysf_audio_poll(struct ysf_audio *a,int64_t when);
bool ysf_audio_active(struct ysf_audio const *a);

struct ysf_audio_stats {
  uint64_t spurts;     // transmissions started
  uint64_t frames;     // frames decoded to speech
  uint64_t full_rate;  // of those, full rate
  uint64_t lost;       // frames filled in for missing ones
  uint64_t repeats;    // frames the vocoder repeated (errors), lost ones included
  uint64_t muted;      // frames the vocoder muted
  uint64_t dropped;    // full rate frames with no full rate vocoder
};
void ysf_audio_get_stats(struct ysf_audio const *a,struct ysf_audio_stats *stats);

#endif
