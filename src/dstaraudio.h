// Voice output for the D-STAR decoder: the voice frames' AMBE decoded to 8 kHz speech and sent as a
// ka9q-radio audio stream, one stream per channel
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (D-STAR)
// Adapted from nxdnaudio.h (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later)
#ifndef _DSTARAUDIO_H
#define _DSTARAUDIO_H 1

#include <stdbool.h>
#include <stdint.h>

#include "dstarfec.h"
#include "p25audio.h"

// One stream: one SSRC on the shared output group (p25_audio_open()), used by one thread at a time
struct dstar_audio;
// NULL without a group or without the AMBE vocoder
struct dstar_audio *dstar_audio_create(struct p25_audio_group *group,uint32_t ssrc);
void dstar_audio_destroy(struct dstar_audio *a);  // ends a transmission in progress

// One frame (dstar_ambe_decode()) at sender time 'when' (ns since the GPS epoch; 0: our clock)
void dstar_audio_frame(struct dstar_audio *a,struct dstar_ambe const *frame,int64_t when);
// The transmission is over (the end pattern, the lock lost)
void dstar_audio_end(struct dstar_audio *a);
// The description the stream's status carries (e.g. "D-STAR N0CALL")
void dstar_audio_set_description(struct dstar_audio *a,char const *description);
// The channel's frequency and radiod's signal measurements for the status (see p25_audio_set_signal())
void dstar_audio_set_signal(struct dstar_audio *a,double frequency,float bb_power,float n0,float low,float high);
// The time now on the channel: ends a transmission whose next frame is more than a second late
void dstar_audio_poll(struct dstar_audio *a,int64_t when);
bool dstar_audio_active(struct dstar_audio const *a);

struct dstar_audio_stats {
  uint64_t spurts;     // transmissions started
  uint64_t frames;     // frames received (erased ones included)
  uint64_t lost;       // frames filled in for missing ones
  uint64_t erased;     // frames that looked like noise or had a word known wrong (dstar_ambe_erased()):
                       // concealed as lost ones
  uint64_t repeats;    // frames the vocoder repeated (errors), lost ones included
  uint64_t muted;      // frames the vocoder muted
};
void dstar_audio_get_stats(struct dstar_audio const *a,struct dstar_audio_stats *stats);

#endif
