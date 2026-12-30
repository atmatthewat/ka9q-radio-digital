// D-STAR slow data: the 24 bits after each voice frame's AMBE, put together into what they carry: the
// radio header again, the text message, and positions (dstargps.h)
// Copyright 2026, Chris Hanson
#ifndef _DSTARSLOW_H
#define _DSTARSLOW_H 1

#include <stdbool.h>
#include <stdint.h>

#include "dstarfec.h"
#include "dstargps.h"

enum {
  DSTAR_MESSAGE = 20,           // characters of the text message
  // What a frame completed (dstar_slow_frame()'s result, or'ed)
  DSTAR_SLOW_HEADER = 1,        // the header, its CRC passed: dstar_slow.header
  DSTAR_SLOW_MESSAGE = 2,       // the text message: dstar_slow.message
  DSTAR_SLOW_POSITION = 4,      // a position: dstar_slow.gps (its sender, if D-PRS: gps.source)
  DSTAR_SLOW_GPS_MESSAGE = 8,   // an Icom GPS message: dstar_slow.gps.message, gps.message_source
};

struct dstar_slow {
  uint8_t block[6];             // the block being received: frames 1 and 2 of a pair
  int block_len;
  uint8_t header_octets[DSTAR_HEADER_OCTETS];
  int header_len;
  struct dstar_header header;   // the last that passed its CRC
  uint8_t text[DSTAR_MESSAGE];  // the message's blocks as they come
  unsigned text_have;           // bit n: block n received
  uint64_t text_superframe[4];  // the superframe each came in
  uint64_t superframes;
  char message[DSTAR_MESSAGE + 1]; // the last complete message, unprintable characters as spaces,
                                // trailing spaces dropped
  struct dstar_gps gps;
};

void dstar_slow_reset(struct dstar_slow *s); // a new transmission: everything forgotten
// Frame 'index' (0-20) of a superframe, its slow data as sent (DSTAR_SLOW_BITS); frame 0's is the
// sync, which starts the superframe. Returns what it completed
int dstar_slow_frame(struct dstar_slow *s,int index,uint8_t const bits[DSTAR_SLOW_BITS]);
// A frame lost or out of place: the block being received is dropped
void dstar_slow_break(struct dstar_slow *s);

#endif
