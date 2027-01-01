// Voice output for the M17 decoder: the stream frames' Codec 2 decoded to 8 kHz speech and sent as a
// ka9q-radio audio stream, one stream per channel. Codec 2 is optional (CODEC2 in ka9q.mk): without it
// there is no speech
// Copyright 2026, Matthew Kaufman, KA6SQG
// Copyright 2026, Chris Hanson (M17)
// Adapted from nxdnaudio.h (Matthew Kaufman, KA6SQG, this project, GPL-3.0-or-later)
#ifndef _M17AUDIO_H
#define _M17AUDIO_H 1

#include <stdbool.h>
#include <stdint.h>

#include "m17fec.h"
#include "p25audio.h"

// "Codec 2 1.2.0", or NULL when built without it
char const *m17_codec_name(void);

// One stream: one SSRC on the shared output group (p25_audio_open()), used by one thread at a time
struct m17_audio;
// NULL without a group or without Codec 2
struct m17_audio *m17_audio_create(struct p25_audio_group *group,uint32_t ssrc);
void m17_audio_destroy(struct m17_audio *a);  // ends a transmission in progress

// One stream frame's payload at sender time 'when' (ns since the GPS epoch; 0: our clock): two
// Codec 2 3200 frames, or (half_rate, a voice+data stream) one Codec 2 1600 frame in its first 8 bytes.
// 'erased': its payload is not to be trusted, so it is concealed as a lost one
void m17_audio_frame(struct m17_audio *a,uint8_t const payload[M17_PAYLOAD_BYTES],bool half_rate,bool erased,int64_t when);
// The transmission is over (end of stream, EoT, the lock lost)
void m17_audio_end(struct m17_audio *a);
// The description the stream's status carries (e.g. "M17 N0CALL")
void m17_audio_set_description(struct m17_audio *a,char const *description);
// The channel's frequency and radiod's signal measurements for the status (see p25_audio_set_signal())
void m17_audio_set_signal(struct m17_audio *a,double frequency,float bb_power,float n0,float low,float high);
// The time now on the channel: ends a transmission whose next frame is more than a second late
void m17_audio_poll(struct m17_audio *a,int64_t when);
bool m17_audio_active(struct m17_audio const *a);

struct m17_audio_stats {
  uint64_t spurts;     // transmissions started
  uint64_t frames;     // stream frames received (erased ones included)
  uint64_t lost;       // frames filled in for missing ones
  uint64_t erased;     // frames whose payload was not to be trusted: concealed as lost ones
  uint64_t repeats;    // concealed frames played as the last good one again
  uint64_t muted;      // concealed frames played as silence
};
void m17_audio_get_stats(struct m17_audio const *a,struct m17_audio_stats *stats);

#endif
