// Yaesu System Fusion (YSF) positions: the one a DN radio sends in the data channel of frames 6 and
// 7 of a superframe when it has one, an APRS Mic-E position (ysfgps.c)
// Copyright 2026, Chris Hanson
#ifndef _YSFGPS_H
#define _YSFGPS_H 1

#include <stdbool.h>
#include <stdint.h>

enum { YSF_GPS_OCTETS = 20 }; // frame 6's data channel, then frame 7's

struct ysf_position {
  double latitude,longitude; // degrees, north and east positive
};

// The position in a superframe's frames 6 and 7 ('in': their 20 octets), true if they hold one
bool ysf_dn_position(struct ysf_position *p,uint8_t const in[YSF_GPS_OCTETS]);

#endif
