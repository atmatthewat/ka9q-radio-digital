// What the stand-in vocoder back end (vocoder_pattern.c) puts in each frame of PCM, for the test
// that looks for it (seam.c)
// Copyright 2026, Matthew Kaufman, KA6SQG
#ifndef _VOCODER_PATTERN_H
#define _VOCODER_PATTERN_H 1

#define PATTERN_NAME "pattern stand-in 1"
// Each 160 samples: PATTERN_MAGIC, the codec (enum vocoder_codec), the frame's first 16 information
// bits (msb first) as a number, 1 if it was a repeat (else 0), then that number xor the sample index
enum {
  PATTERN_MAGIC = 0x5650,
  PATTERN_REFUSE = 0xff,   // first 8 bits all ones: IMBE VOCODER_INVALID, AMBE+2 VOCODER_SILENCE
};

#endif
