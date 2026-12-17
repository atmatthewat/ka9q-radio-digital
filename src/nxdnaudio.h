// Voice output for the NXDN decoder: half rate (EHR) and full rate (EFR) AMBE+2 frames the call
// tracker has labelled clear, decoded to 8 kHz speech and sent as a ka9q-radio audio stream, one
// stream per call
// Copyright 2026, Matthew Kaufman, KA6SQG
#ifndef _NXDNAUDIO_H
#define _NXDNAUDIO_H 1

#include <stdbool.h>
#include <stdint.h>

#include "nxdnframe.h"
#include "p25audio.h"

// One stream: one SSRC on the shared output group (p25_audio_open()), used by one thread at a time
struct nxdn_audio;
// NULL without a group or without the half rate vocoder. The full rate vocoder is made when a
// full rate frame first comes; without it full rate frames are counted and dropped
struct nxdn_audio *nxdn_audio_create(struct p25_audio_group *group,uint32_t ssrc);
void nxdn_audio_destroy(struct nxdn_audio *a);  // ends a transmission in progress

// One vocoder frame as sent (NXDN_EHR_BITS for half rate, NXDN_EFR_BITS for full rate, one per byte, descrambled)
// that the tracker labelled clear, at sender time 'when' (ns since the GPS epoch; 0: our clock).
// Frames must come in time order; a gap of up to Nxdn_audio_max_fill is filled with lost frames
// (repeated, then muted, by the vocoder) so the speech keeps its timing, a longer one, or a change
// between half and full rate, starts a new transmission
void nxdn_audio_frame(struct nxdn_audio *a,uint8_t const *bits,bool full_rate,int64_t when);
// One voice half of a traffic frame (struct nxdn_frame voice[half]) received at 'frame_when', the
// frame's own time: two half rate frames 20 ms apart, or one full rate frame. The halves' speech
// follows on: a half carries 40 ms of half rate speech or 20 ms of full rate
void nxdn_audio_half(struct nxdn_audio *a,int half,uint8_t const bits[NXDN_VOICE_HALF_BITS],bool full_rate,int64_t frame_when);
// The transmission is over (TX_REL, an idle frame, an encrypted label after clear frames, end of call)
void nxdn_audio_end(struct nxdn_audio *a);
// The stream's SSRC and the description its status carries (e.g. "NXDN TG 200 src 4660").
// A change of SSRC ends a transmission in progress
void nxdn_audio_set_stream(struct nxdn_audio *a,uint32_t ssrc,char const *description);
// The channel's frequency and radiod's signal measurements for the status (see p25_audio_set_signal())
void nxdn_audio_set_signal(struct nxdn_audio *a,double frequency,float bb_power,float n0,float low,float high);
// The time now on the channel: ends a transmission whose next frame is more than Nxdn_audio_timeout late
void nxdn_audio_poll(struct nxdn_audio *a,int64_t when);
bool nxdn_audio_active(struct nxdn_audio const *a);

struct nxdn_audio_stats {
  uint64_t spurts;     // transmissions started
  uint64_t frames;     // frames decoded to speech
  uint64_t full_rate;  // of those, full rate
  uint64_t lost;       // frames filled in for missing ones
  uint64_t repeats;    // frames the vocoder repeated (errors), lost ones included
  uint64_t muted;      // frames the vocoder muted
  uint64_t dropped;    // full rate frames with no full rate vocoder
};
void nxdn_audio_get_stats(struct nxdn_audio const *a,struct nxdn_audio_stats *stats);

#endif
