// The vocoder seam: what the voice decoders need from an IMBE, AMBE and AMBE+2 vocoder, and nothing about
// any particular one. Exactly one back end is linked in, chosen when the tree is built (make
// VOCODER=mbelib, none, or the path of another back end's .c file: see README.md). A back end is one
// C file that includes this header and defines the six functions below. A back end need not have
// every codec: vocoder_name() says which it has
// Copyright 2026, Matthew Kaufman, KA6SQG
#ifndef _VOCODER_H
#define _VOCODER_H 1

#include <stdbool.h>
#include <stdint.h>

// The codecs. Both make 20 ms frames of 8 kHz speech
enum vocoder_codec {
  VOCODER_IMBE = 0,   // IMBE full rate, 4400 bps of speech (7200 with FEC): P25 Phase 1 (TIA-102.BABA), NXDN EFR
  VOCODER_AMBE2 = 1,  // AMBE+2 half rate, 2450 bps of speech (3600 with FEC): P25 Phase 2 (TIA-102.BABA-1), DMR, NXDN EHR
  VOCODER_AMBE = 2,   // AMBE half rate, 2400 bps of speech (3600 with FEC): D-STAR
};

enum {
  VOCODER_SAMPRATE = 8000,  // Hz
  VOCODER_FRAME = 160,      // samples per frame: 20 ms
  VOCODER_IMBE_BITS = 88,   // information bits per IMBE frame
  VOCODER_AMBE2_BITS = 49,  // information bits per AMBE+2 frame
  VOCODER_AMBE_BITS = 48,   // information bits per AMBE frame
};

// What vocoder_frame() made of a frame's bits
enum vocoder_take {
  VOCODER_PARAMS = 0,  // speech parameters taken: the next vocoder_synth() without repeat speaks them
  VOCODER_INVALID,     // not parameters the codec can speak (IMBE: the fundamental or the number of
                       // harmonics out of range): the caller repeats the previous frame instead
  VOCODER_SILENCE,     // AMBE and AMBE+2 only: a frame that carries no speech (an erasure frame, or a
                       // tone frame for a back end that does not make tones): the caller outputs
                       // silence and resets the vocoder. For IMBE it is taken as VOCODER_INVALID
};

// Who decides what.
//
// The caller (p25_vocoder_decode() in p25audio.c, which every decoder goes through) owns the frame
// rules, the same whatever back end is linked in:
//  - IMBE: repeat or mute from the error counts by TIA-102.BABA: eR = 0.95 eR + 0.000365 eT; repeat
//    when e0 >= 2 and eT >= 10 + 40 eR; mute while eR > 0.0875.
//  - AMBE and AMBE+2: repeat when et > 3 (more than three bits corrected in u0 and u1).
//  - Both: repeat when vocoder_frame() says VOCODER_INVALID; silence and a reset when it says
//    VOCODER_SILENCE; after more than three repeats in a row (Max_repeats), silence and a reset.
//  - A lost frame is repeated (AMBE, AMBE+2: the previous frame's bits are first given to vocoder_frame()
//    again, with the counts 4 and 4, so it is repeated, or silent if that frame was).
//  - Muting is the caller's: it writes the zeros and calls vocoder_reset(). A back end never mutes.
//  - The state is reset at the start of every transmission.
// The back end owns everything between the information bits and the samples:
//  - turning the bits into the model's parameters (fundamental, voicing, spectral amplitudes),
//    including the bit prioritization of the codec, and saying whether they are valid;
//  - whatever it carries from frame to frame (predicted amplitudes, phases, enhancement);
//  - synthesis, its quality settings, and the output level: the samples go out as the back end
//    makes them, with no gain applied by the caller.
//
// The order of calls for one frame is one of:
//  vocoder_frame(), then vocoder_synth(repeat false)       speech from this frame
//  [vocoder_frame(),] then vocoder_synth(repeat true)      the previous frame again; parameters
//                                                          taken since the last synth are dropped
//  [vocoder_frame(),] then vocoder_reset()                 muted: the caller writes the zeros
// vocoder_synth() without repeat comes only straight after a vocoder_frame() that returned
// VOCODER_PARAMS. A repeat straight after a reset repeats the parameters a new vocoder starts with.
//
// One struct vocoder is one stream's: it is called from one thread at a time. Different ones may
// be in use at once on different threads.

struct vocoder;

// The back end's name and version, for the start-up line (e.g. "mbelib 1.3.0"); a constant string.
// NULL when it has no vocoder for the codec (the decoders then send no speech for it)
char const *vocoder_name(enum vocoder_codec codec);

// A vocoder for one stream of one codec, in the state vocoder_reset() leaves. NULL when the back end
// has none for the codec (vocoder_name() is NULL) or memory ran out
struct vocoder *vocoder_create(enum vocoder_codec codec);
void vocoder_free(struct vocoder *v);   // NULL is allowed
void vocoder_reset(struct vocoder *v);  // forget everything: as new

// One frame's information bits, error corrected, one bit per byte (each 0 or 1), in this order:
//  IMBE:   88 bits, the vectors u0 (12 bits), u1, u2, u3 (12 each), u4, u5, u6 (11 each), u7 (7),
//          each most significant bit first, after the Golay and Hamming decoding and with u1-u6's
//          pseudo-random modulation removed (TIA-102.BABA): the order mbelib's decoder takes them
//  AMBE+2: 49 bits, u0 (12), u1 (12), u2 (11), u3 (14), each most significant bit first, after
//          the Golay decoding and with u1's modulation removed (TIA-102.BABA-1)
//  AMBE:   48 bits, u0 (12), u1 (12), u2 (24), each most significant bit first: c0 and c1 after
//          their Golay (24,12) decoding, u1's modulation (a 24-bit sequence seeded from u0, as
//          AMBE+2's) removed, and the 24 unprotected bits, all as D-STAR sends them once its
//          interleaving is undone. Its b0 (bits 0 to 5, then 47, msb first) of 120 to 127 carries no
//          speech: VOCODER_SILENCE (D-STAR's silence frame, 9e 8d 32 88 26 1a 3f 61 e8 as sent, has 124)
// Undoing the prioritization (from the vectors to the parameter bits b0, b1, ...) is the back end's.
// e0 and et are the bits the channel decoder corrected, for information only (the caller has
// already applied the rules above); a back end may ignore them:
//  IMBE:   e0 in c0 (Golay (23,12), 0-3); et in c0-c6 (0-15): TIA-102.BABA's epsilon 0 and T
//  AMBE+2: e0 in u0 (0-3); et in u0 and u1 (0-6), as mbelib counts them (errs and errs2)
//  AMBE:   the same
enum vocoder_take vocoder_frame(struct vocoder *v,uint8_t const *bits,int e0,int et);

// 20 ms of speech: VOCODER_FRAME samples, signed 16 bit, 8 kHz, full scale +-32767. repeat true:
// from the previous frame's parameters again, not from any taken since the last vocoder_synth()
void vocoder_synth(struct vocoder *v,int16_t pcm[VOCODER_FRAME],bool repeat);

#endif
