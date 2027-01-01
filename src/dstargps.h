// D-STAR positions, from the slow data's GPS blocks (type 3, one to five ASCII characters each): lines
// of NMEA ($GPRMC, $GPGGA; any talker) or D-PRS ($$CRCxxxx,CALL>DEST,DSTAR*:!DDMM.mmN/DDDMM.mmW>...),
// as a radio's GPS mode selects. Each line must pass its checksum. A D-PRS packet names its sender.
// Icom radios in NMEA mode also send their GPS message, in a line of their own with no checksum: the
// callsign in 8 characters, a comma, the message in 20 ("N0CALL  ,hello               "), taken only
// when it is exactly that
// Copyright 2026, Chris Hanson
#ifndef _DSTARGPS_H
#define _DSTARGPS_H 1

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
  DSTAR_GPS_LINE = 1024,   // characters collected without a line's end: a few reports run together
  DSTAR_GPS_REPORT = 256,  // longer than any one report
  DSTAR_GPS_CALL = 9,      // an APRS sender: a callsign of up to 6 and an SSID (-15)
  DSTAR_GPS_MESSAGE = 20,  // an Icom GPS message's characters
  // What dstar_gps_feed() completed (or'ed)
  DSTAR_GPS_POSITION = 1,  // a position: latitude, longitude, source
  DSTAR_GPS_MESSAGE_LINE = 2, // an Icom GPS message: message, message_source
};

struct dstar_gps {
  char line[DSTAR_GPS_LINE + 1];
  size_t n;
  bool valid;              // a position has come since the last reset
  double latitude,longitude; // degrees north and east
  char source[DSTAR_GPS_CALL + 1]; // the position's sender as D-PRS names it (SSID included); "" for NMEA
  char message[DSTAR_GPS_MESSAGE + 1]; // the last Icom GPS message, trailing spaces dropped
  char message_source[9];  // and its callsign, trailing spaces dropped
};

void dstar_gps_reset(struct dstar_gps *g);
// Characters from GPS blocks: what a line completed in them gave (DSTAR_GPS_POSITION,
// DSTAR_GPS_MESSAGE_LINE), 0 if nothing
int dstar_gps_feed(struct dstar_gps *g,uint8_t const *chars,int n);
// One whole line (no CR or LF): its position, if a report in it passes, and its sender (source, room for
// DSTAR_GPS_CALL + 1; "" for NMEA; NULL: not wanted). Exposed for the tests
bool dstar_gps_line(char const *s,size_t n,double *latitude,double *longitude,char *source);
// One whole line: an Icom GPS message line's callsign (room for 9) and message (DSTAR_GPS_MESSAGE + 1),
// trailing spaces dropped. Exposed for the tests
bool dstar_gps_message_line(char const *s,size_t n,char *callsign,char *message);

#endif
