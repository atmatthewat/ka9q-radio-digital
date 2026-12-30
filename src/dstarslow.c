// D-STAR slow data (see dstarslow.h)
// Copyright 2026, Chris Hanson
//
// Frames 1 to 20 of a superframe each carry three octets, scrambled (dstar_slow_octets()); frames 1
// and 2, 3 and 4, ... make six-octet blocks, the first octet saying what the block holds in its high
// four bits and how much in its low: 3n, n characters (1-5) of GPS; 4n, block n (0-3) of the text
// message, 5 characters; 5n, n octets (1-5) of the radio header, which the slow data repeats, 41
// octets from the start of a superframe; 6x, filler. The others (fast data, the squelch code) are
// not read. A frame lost (or a sync missed) drops the block it was in.
//
// The text message has no number and no check. Its four blocks often straddle a superframe (the
// header's repetition fills most of each), so it is complete when all four have come in this
// superframe or the one before: blocks older than that may be another message's, and must not make
// a hybrid with this one's. A block that differs from the one held starts it again (a new message).
// A message changed in the middle of a transmission, in the superframe after the last's block 0,
// could still combine that block 0 with its own 1 to 3; radios set the message before they transmit.
#include <string.h>

#include "dstarslow.h"

void dstar_slow_reset(struct dstar_slow *s){
  memset(s,0,sizeof *s);
  dstar_gps_reset(&s->gps);
}

void dstar_slow_break(struct dstar_slow *s){
  s->block_len = 0;
}

static int text_block(struct dstar_slow *s,int index,uint8_t const *chars){
  if(index > 3)
    return 0;
  for(int k=0; k < 4; k++)
    if((s->text_have & (1u << k)) && s->superframes - s->text_superframe[k] > 1)
      s->text_have &= ~(1u << k); // too old
  if((s->text_have & (1u << index)) && memcmp(s->text + 5 * index,chars,5) != 0)
    s->text_have = 0;
  memcpy(s->text + 5 * index,chars,5);
  s->text_superframe[index] = s->superframes;
  s->text_have |= 1u << index;
  if(s->text_have != 0xf)
    return 0;
  int n = 0;
  for(int i=0; i < DSTAR_MESSAGE; i++)
    s->message[n++] = s->text[i] >= 0x20 && s->text[i] < 0x7f ? (char)s->text[i] : ' ';
  while(n > 0 && s->message[n - 1] == ' ')
    n--;
  s->message[n] = '\0';
  return DSTAR_SLOW_MESSAGE;
}

int dstar_slow_frame(struct dstar_slow *s,int index,uint8_t const bits[DSTAR_SLOW_BITS]){
  if(index == 0){
    s->superframes++;
    s->block_len = 0;
    s->header_len = 0; // the header starts again with each superframe
    return 0;
  }
  // A block starts in an odd frame: an even frame with nothing before it is the second half of one
  // whose first was lost
  if((index & 1) == 0 && s->block_len == 0)
    return 0;
  if((index & 1) == 1)
    s->block_len = 0;
  dstar_slow_octets(s->block + s->block_len,bits);
  s->block_len += 3;
  if(s->block_len < 6)
    return 0;
  s->block_len = 0;
  int const type = s->block[0] >> 4;
  int const n = s->block[0] & 0x0f;
  switch(type){
  case 3: // GPS
    if(n >= 1 && n <= 5){
      int const got = dstar_gps_feed(&s->gps,s->block + 1,n);
      return (got & DSTAR_GPS_POSITION ? DSTAR_SLOW_POSITION : 0) | (got & DSTAR_GPS_MESSAGE_LINE ? DSTAR_SLOW_GPS_MESSAGE : 0);
    }
    return 0;
  case 4:
    return text_block(s,n,s->block + 1);
  case 5:
    if(n < 1 || n > 5)
      return 0;
    for(int i=0; i < n && s->header_len < DSTAR_HEADER_OCTETS; i++)
      s->header_octets[s->header_len++] = s->block[1 + i];
    if(s->header_len < DSTAR_HEADER_OCTETS)
      return 0;
    s->header_len = 0;
    {
      struct dstar_header h;
      if(!dstar_header_fields(&h,s->header_octets))
        return 0;
      s->header = h;
    }
    return DSTAR_SLOW_HEADER;
  default:
    return 0;
  }
}
