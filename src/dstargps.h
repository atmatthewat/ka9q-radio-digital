// D-STAR positions, from the slow data's GPS blocks (type 3, one to five ASCII characters each): lines
// of NMEA ($GPRMC, $GPGGA; any talker) or D-PRS ($$CRCxxxx,CALL>DEST,DSTAR*:!DDMM.mmN/DDDMM.mmW>...),
// as a radio's GPS mode selects. Each line must pass its checksum
// Copyright 2026, Chris Hanson
#ifndef _DSTARGPS_H
#define _DSTARGPS_H 1

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
  DSTAR_GPS_LINE = 1024,   // characters collected without a line's end: a few reports run together
  DSTAR_GPS_REPORT = 256,  // longer than any one report
};

struct dstar_gps {
  char line[DSTAR_GPS_LINE + 1];
  size_t n;
  bool valid;              // a position has come since the last reset
  double latitude,longitude; // degrees north and east
};

void dstar_gps_reset(struct dstar_gps *g);
// Characters from GPS blocks; true if a line completed in them gave a position
bool dstar_gps_feed(struct dstar_gps *g,uint8_t const *chars,int n);
// One whole line (no CR or LF): its position, if a report in it passes. Exposed for the tests
bool dstar_gps_line(char const *s,size_t n,double *latitude,double *longitude);

#endif
