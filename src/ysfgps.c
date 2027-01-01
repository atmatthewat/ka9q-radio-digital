// YSF positions (see ysfgps.h)
// Copyright 2026, Chris Hanson
//
// A DN radio with a position sends 20 octets in the data channels of frames 6 and 7 of each
// superframe (it sends 8 frames, FT 7, instead of 7). On a DM32UV they are
//
//   00 | 22 62 5f | 2b | 54 35 50 30 30 50 | 6a 58 1c | 6c 20 1c | 20 | 03 | 40
//   a  | short    | b  | Mic-E latitude    | longitude| speed and| ?  | end| the sum of
//      | position |    |                   |          | course   |    |    | all before
//
// a: counts the radio's transmissions (00, 01, 02 ...); b: the radio's model, it seems (a Yaesu
// FTX-1 sends 36). Without a position the DM32UV sends 22 61 in octets 1 and 2 and no frame 7; the
// FTX-1 sends a short message (NN 22 61 5f 36 03 and its sum) over and over in frames 6 and 7.
//
// Octets 5 to 10 are the destination field of an APRS Mic-E position, octets 11 to 16 the start of
// its information field, as in APRS Protocol Reference 1.0.1, chapter 10. Six characters '0'-'9'
// or 'P'-'Y' are the latitude's digits (degrees, minutes, hundredths of a minute; the first three
// may also be 'A'-'J', a custom message's, whose kind says nothing here); their kind ('P'-'Y')
// says, in the 4th, the latitude is north, in the 5th, the longitude is 100 degrees more, in the
// 6th, it is west. Then the longitude's degrees, minutes and hundredths, each plus 28, with the
// spec's rules for degrees 0-9 and 100-109 and minutes 0-9 (so that degrees and minutes are never
// sent under 10). Speed, course and octet 17 are not decoded.
//
// A Yaesu FTX-1 (firmware of December 2026) sends the longitude otherwise: the +100 flag always,
// the degrees as d - 100 + 28 in 8 bits (5 as 0xbd, 55 as 0xef, 99 as 0x1b, 100 as 0x1c, 179 as
// 0x6b), and the minutes as m + 28 even under 10. When the flag is set and octets 1 and 2 are 22 62
// (as both radios' positions are), its degrees are taken back as (byte - 28 + 100) modulo 256 and
// its minutes as they are, if they are a longitude (0-179 degrees, 0-59 minutes); otherwise the
// spec's rules. Where both read the octets (degrees 110-179, minutes 10-59) they read the same, so
// a position sent as the spec says is read as it always was. Seen at 5 W, 55 E and W, 99, 100, 109,
// 110 and 179 E, minutes 05 (44 12.34 S 55 06.78 E came as T4Q2S3 ef 22 68: 12.33 and 06.76, and
// 05.00 sometimes as 04.98; the radio keeps whole seconds). Mic-E's position ambiguity (digits
// 'L', 'Z' and 'K') is not accepted: a radio's own fix has none.
//
// The message ends with 03 and the 8-bit sum of every octet up to it, which must match: the halves
// each pass their own CRC, and the sum says they are one message. The end is looked for after the
// longitude (octets 14 to 18), the last 03 there whose sum matches and after which the frame is
// zeros, as a radio's message may be shorter than the DM32UV's (zero padding is assumed: no shorter
// one has been recorded). Octets 1 and 2 are not checked for a position sent as the spec says
// (what follows is checked as Mic-E and by the sum), only for the FTX-1's form below.
//
// Written from the APRS spec and checked against a DM32UV set to 45.00 S 78.00 W and an FTX-1 set to
// 44.00 S 55.00 E, 44 12.34 S 55 06.78 E and the longitudes above (tests/ysf/fec.c).
// (MMDVM's YSFGateway, by Jonathan Naylor G4KLX, also reads positions from these frames, for APRS.)
#include <stdbool.h>
#include <stdint.h>

#include "ysfgps.h"

// A latitude character's digit, or -1. 'flag' is set for 'P'-'Y'. 'custom': 'A'-'J' are digits too
static int mic_e_digit(uint8_t c,bool custom,bool *flag){
  if(custom && c >= 'A' && c <= 'J'){
    *flag = false;
    return c - 'A';
  }
  if(c >= '0' && c <= '9'){
    *flag = false;
    return c - '0';
  }
  if(c >= 'P' && c <= 'Y'){
    *flag = true;
    return c - 'P';
  }
  return -1;
}

bool ysf_dn_position(struct ysf_position *p,uint8_t const in[YSF_GPS_OCTETS]){
  bool summed = false;
  for(int end = YSF_GPS_OCTETS - 2; end >= 14 && !summed; end--){
    if(in[end] != 0x03)
      continue;
    bool padded = true; // (after the sum: zeros)
    for(int i = end + 2; i < YSF_GPS_OCTETS; i++)
      padded &= in[i] == 0;
    if(!padded)
      continue;
    uint8_t sum = 0;
    for(int i=0; i <= end; i++)
      sum += in[i];
    summed = sum == in[end + 1];
  }
  if(!summed)
    return false;
  uint8_t const * const dest = in + 5;
  uint8_t const * const info = in + 11;
  int d[6];
  bool flag[6];
  for(int i=0; i < 6; i++)
    if((d[i] = mic_e_digit(dest[i],i < 3,&flag[i])) < 0)
      return false;
  int const lat_deg = 10 * d[0] + d[1], lat_min = 10 * d[2] + d[3], lat_hun = 10 * d[4] + d[5];
  if(lat_deg > 90 || lat_min > 59 || (lat_deg == 90 && (lat_min != 0 || lat_hun != 0)))
    return false;

  int lon_deg = info[0] - 28;
  int lon_min = info[1] - 28;
  int const lon_hun = info[2] - 28;
  if(lon_hun < 0 || lon_hun > 99)
    return false;
  // The FTX-1's form, if it is one: where it and the spec's both read the octets (degrees 110 to
  // 179, minutes 10 to 59) they read the same
  int const ftx_deg = (info[0] - 28 + 100) & 0xff;
  if(flag[4] && in[1] == 0x22 && in[2] == 0x62 && ftx_deg <= 179 && lon_min >= 0 && lon_min <= 59){
    lon_deg = ftx_deg;
  } else {
    if(lon_deg < 10 || lon_deg > 99 || lon_min < 10 || lon_min > 69)
      return false;
    if(flag[4])
      lon_deg += 100;
    if(lon_deg >= 180 && lon_deg <= 189)
      lon_deg -= 80;
    else if(lon_deg >= 190 && lon_deg <= 199)
      lon_deg -= 190;
    if(lon_min >= 60)
      lon_min -= 60; // minutes 0-9 are sent as 60-69 (and so the degrees are 0 to 179)
  }

  double lat = lat_deg + (lat_min + lat_hun / 100.0) / 60.0;
  double lon = lon_deg + (lon_min + lon_hun / 100.0) / 60.0;
  p->latitude = flag[3] ? lat : -lat;
  p->longitude = flag[5] ? -lon : lon;
  return true;
}
