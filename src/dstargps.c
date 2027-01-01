// D-STAR positions (see dstargps.h)
// Copyright 2026, Chris Hanson
//
// The characters of the GPS blocks are collected into lines, ended by CR or LF. A report that lost its
// end runs into the next, and a report's comment may hold what looks like the start of one (or even
// a whole checksummed sentence), so each start of a report in a line ($$CRC, or an NMEA sentence's
// "$ttsss,") is tried to each later start and to the line's end, the checksum deciding, the shortest
// span that passes first. A start inside a report that passed is part of it, not a report. Of the
// rest the latest that passed is taken. Only the last Max_starts starts are tried, so that noise
// cannot make it slow. A '$' that starts a new NMEA sentence ends the line before it (its own end was
// lost), unless the line is a D-PRS report, which may hold a '$'. A line that fills without an end is
// tried as it is, and collection goes on from the first '$' of its last DSTAR_GPS_REPORT characters.
//
// D-PRS: "$$CRC", four hex digits, ",", then an APRS packet. The CRC is the D-STAR header's (CCITT,
// reflected, preset 0xffff, inverted) over the packet and the line's CR, the digits in the usual
// order: checked on live reports. The position is the APRS packet's (APRS Protocol Reference 1.0.1,
// chapter 8 and 9): '!' or '=' then the position, or '/' or '@', a seven character time and the
// position; uncompressed (DDMM.mmN/DDDMM.mmW, spaces for ambiguity, read as zeros) or compressed
// (base 91). A radio without a fix may send 0, 0, which is not taken.
// NMEA: RMC with status A, or GGA with a fix quality of 1-8, its checksum required; the coordinates
// all digits but the minutes' point, the minutes under 60, each with its own hemispheres.
//
// First written in C++ by the same author (Chris Hanson) for the digital branch of ka9q-radio
// (contrib/digital-voice/dstar_gps.h, GPL-3.0-or-later, checked on air), here in C.
#include <ctype.h>
#include <math.h>
#include <string.h>

#include "dstarfec.h"
#include "dstargps.h"

enum { Max_starts = 16 };

void dstar_gps_reset(struct dstar_gps *g){
  g->n = 0;
  g->valid = false;
}

// Where the next report starts in s, from 'from', or n if none does
static size_t next_start(char const *s,size_t n,size_t from){
  for(size_t i = from; i < n; i++){
    if(s[i] != '$')
      continue;
    if(n - i >= 5 && memcmp(s + i,"$$CRC",5) == 0)
      return i;
    if(i + 6 < n && s[i + 6] == ','){
      bool upper = true;
      for(size_t k = i + 1; k < i + 6; k++)
        upper = upper && isupper((unsigned char)s[k]);
      if(upper)
        return i;
    }
  }
  return n;
}

static bool hex_value(char const *s,int digits,unsigned long *out){
  unsigned long v = 0;
  for(int i=0; i < digits; i++){
    int const c = (unsigned char)s[i];
    int d;
    if(c >= '0' && c <= '9')
      d = c - '0';
    else if(c >= 'A' && c <= 'F')
      d = c - 'A' + 10;
    else if(c >= 'a' && c <= 'f')
      d = c - 'a' + 10;
    else
      return false;
    v = v << 4 | (unsigned long)d;
  }
  *out = v;
  return true;
}

// 'digits' decimal digits at s, as a number
static int decimal(char const *s,int digits){
  int v = 0;
  for(int i=0; i < digits; i++)
    v = 10 * v + (s[i] - '0');
  return v;
}

// An APRS position report's information field
static bool aprs_position(char const *info,size_t n,double *lat,double *lon){
  if(n == 0)
    return false;
  size_t at;
  if(info[0] == '!' || info[0] == '=')
    at = 1;
  else if(info[0] == '/' || info[0] == '@')
    at = 8;
  else
    return false;
  if(n < at + 13)
    return false;
  char p[20];
  size_t const m = n - at < sizeof p - 1 ? n - at : sizeof p - 1;
  memcpy(p,info + at,m);
  p[m] = '\0';
  if(isdigit((unsigned char)p[0]) || p[0] == ' '){
    static int const digits[] = { 0, 1, 2, 3, 5, 6, 9, 10, 11, 12, 13, 15, 16 };
    if(m < 19)
      return false;
    for(size_t i=0; i < sizeof digits / sizeof digits[0]; i++)
      if(p[digits[i]] == ' ')
        p[digits[i]] = '0'; // position ambiguity
    if(p[4] != '.' || p[14] != '.' || (p[7] != 'N' && p[7] != 'S') || (p[17] != 'E' && p[17] != 'W'))
      return false;
    for(size_t i=0; i < sizeof digits / sizeof digits[0]; i++)
      if(!isdigit((unsigned char)p[digits[i]]))
        return false;
    if(decimal(p + 2,2) >= 60 || decimal(p + 12,2) >= 60)
      return false;
    *lat = decimal(p,2) + (decimal(p + 2,2) + decimal(p + 5,2) / 100.0) / 60;
    *lon = decimal(p + 9,3) + (decimal(p + 12,2) + decimal(p + 15,2) / 100.0) / 60;
    if(p[7] == 'S')
      *lat = -*lat;
    if(p[17] == 'W')
      *lon = -*lon;
    return true;
  }
  // Compressed: the symbol table, then four base 91 characters of latitude and four of longitude
  double v[2] = { 0, 0 };
  for(int k=0; k < 2; k++)
    for(int i = 1 + 4 * k; i < 5 + 4 * k; i++){
      int const d = (unsigned char)p[i] - 33;
      if(d < 0 || d > 90)
        return false;
      v[k] = v[k] * 91 + d;
    }
  *lat = 90 - v[0] / 380926.0;
  *lon = -180 + v[1] / 190463.0;
  return true;
}

// ASCII alone, whatever the locale
static bool upper_or_digit(char c){
  return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9');
}

// An APRS packet's sender, before its '>': a callsign of letters and digits, and an SSID (-0 to -15)
static bool aprs_source(char const *packet,size_t m,char source[DSTAR_GPS_CALL + 1]){
  char const *gt = memchr(packet,'>',m);
  if(gt == NULL)
    return false;
  size_t const len = (size_t)(gt - packet);
  if(len < 1 || len > DSTAR_GPS_CALL)
    return false;
  size_t call = len;
  char const *dash = memchr(packet,'-',len);
  if(dash != NULL){
    call = (size_t)(dash - packet);
    size_t const digits = len - call - 1;
    if(digits < 1 || digits > 2 || dash[1] < '0' || dash[1] > '9' || (digits == 2 && (dash[2] < '0' || dash[2] > '9'))
       || (digits == 2 && (dash[1] - '0') * 10 + (dash[2] - '0') > 15) || (digits == 2 && dash[1] == '0'))
      return false;
  }
  if(call < 1 || call > 6)
    return false;
  for(size_t i=0; i < call; i++)
    if(!upper_or_digit(packet[i]))
      return false;
  memcpy(source,packet,len);
  source[len] = '\0';
  return true;
}

// D-PRS: the whole of s
static bool dprs(char const *s,size_t n,double *lat,double *lon,char source[DSTAR_GPS_CALL + 1]){
  if(n < 11 || s[9] != ',')
    return false;
  unsigned long want;
  if(!hex_value(s + 5,4,&want))
    return false;
  char packet[DSTAR_GPS_REPORT + 2];
  size_t const m = n - 10;
  memcpy(packet,s + 10,m);
  packet[m] = '\r';
  if(want != dstar_crc((uint8_t const *)packet,(int)m + 1))
    return false;
  char const *colon = memchr(packet,':',m);
  if(colon == NULL || !aprs_source(packet,(size_t)(colon - packet),source))
    return false;
  return aprs_position(colon + 1,m - (size_t)(colon + 1 - packet),lat,lon);
}

// NMEA (d)ddmm[.m...] and its hemisphere, 'plus' or 'minus' (N and S, or E and W). The digits read
// here, not by atof(), whose decimal point is the locale's
static bool coordinate(char const *v,size_t vn,char const *h,size_t hn,int degree_digits,char plus,char minus,double *out){
  size_t const whole = (size_t)degree_digits + 2;
  if(vn < whole || hn != 1 || (h[0] != plus && h[0] != minus) || (vn > whole && (v[whole] != '.' || vn == whole + 1)))
    return false;
  for(size_t i=0; i < vn; i++)
    if(i != whole && !isdigit((unsigned char)v[i]))
      return false;
  double minutes = decimal(v + degree_digits,2),scale = 1;
  for(size_t i = whole + 1; i < vn && i < whole + 10; i++){
    scale /= 10;
    minutes += scale * (v[i] - '0');
  }
  if(minutes >= 60)
    return false;
  *out = decimal(v,degree_digits) + minutes / 60;
  if(h[0] == minus)
    *out = -*out;
  return true;
}

// NMEA RMC or GGA: the whole of s
static bool nmea(char const *s,size_t n,double *lat,double *lon){
  size_t star = n;
  for(size_t i = n; i-- > 0;)
    if(s[i] == '*'){
      star = i;
      break;
    }
  if(star == n || star + 3 != n)
    return false; // the checksum ends the sentence: nothing unchecked after it
  unsigned sum = 0;
  for(size_t i = 1; i < star; i++)
    sum ^= (uint8_t)s[i];
  unsigned long want;
  if(!hex_value(s + star + 1,2,&want) || want != sum)
    return false;
  char const *f[16];
  size_t fn[16];
  int nf = 0;
  for(size_t i = 1,start = 1; i <= star && nf < 16; i++)
    if(i == star || s[i] == ','){
      f[nf] = s + start;
      fn[nf++] = i - start;
      start = i + 1;
    }
  if(nf < 1 || fn[0] != 5)
    return false;
  int la; // the latitude's field
  if(memcmp(f[0] + 2,"RMC",3) == 0){
    if(nf < 7 || fn[2] != 1 || f[2][0] != 'A')
      return false;
    la = 3;
  } else if(memcmp(f[0] + 2,"GGA",3) == 0){
    if(nf < 7 || fn[6] != 1 || f[6][0] < '1' || f[6][0] > '8') // the fix quality: 1-8, a fix of some kind
      return false;
    la = 2;
  } else
    return false;
  return coordinate(f[la],fn[la],f[la+1],fn[la+1],2,'N','S',lat)
    && coordinate(f[la+2],fn[la+2],f[la+3],fn[la+3],3,'E','W',lon);
}

// One report, the whole of s: its position, if it passes
static bool report(char const *s,size_t n,double *lat,double *lon,char source[DSTAR_GPS_CALL + 1]){
  if(n > DSTAR_GPS_REPORT)
    return false; // no report is so long
  bool ok = false;
  source[0] = '\0';
  if(n >= 5 && memcmp(s,"$$CRC",5) == 0)
    ok = dprs(s,n,lat,lon,source) && !(*lat == 0 && *lon == 0);
  else if(n > 6 && s[0] == '$')
    ok = nmea(s,n,lat,lon);
  return ok && fabs(*lat) <= 90 && fabs(*lon) <= 180;
}

bool dstar_gps_line(char const *s,size_t n,double *latitude,double *longitude,char *source){
  size_t starts[Max_starts];
  int ns = 0;
  for(size_t at = n > 0 && s[0] == '$' ? 0 : next_start(s,n,0); at < n; at = next_start(s,n,at + 1)){
    if(ns == Max_starts){
      memmove(starts,starts + 1,(Max_starts - 1) * sizeof starts[0]);
      ns--;
    }
    starts[ns++] = at;
  }
  size_t covered_to = 0; // the end of the last report that passed
  bool found = false;
  for(int i=0; i < ns; i++){
    if(starts[i] < covered_to)
      continue; // inside a report
    for(int j = i + 1; j <= ns; j++){
      size_t const end = j < ns ? starts[j] : n;
      double lat,lon;
      char from[DSTAR_GPS_CALL + 1];
      if(report(s + starts[i],end - starts[i],&lat,&lon,from)){
        covered_to = end;
        *latitude = lat;
        *longitude = lon;
        if(source != NULL)
          strcpy(source,from);
        found = true;
        break;
      }
    }
  }
  return found;
}

bool dstar_gps_message_line(char const *s,size_t n,char *callsign,char *message){
  if(n != 8 + 1 + DSTAR_GPS_MESSAGE || s[8] != ',')
    return false;
  // The callsign: letters, digits and '/', from the first character, then spaces
  int call = 0;
  while(call < 8 && (upper_or_digit(s[call]) || (call > 0 && s[call] == '/')))
    call++;
  if(call < 3)
    return false;
  for(int i=call; i < 8; i++)
    if(s[i] != ' ')
      return false;
  int len = DSTAR_GPS_MESSAGE;
  for(int i=0; i < DSTAR_GPS_MESSAGE; i++)
    if(s[9 + i] < 0x20 || s[9 + i] > 0x7e)
      return false;
  while(len > 0 && s[9 + len - 1] == ' ')
    len--;
  if(len == 0)
    return false;
  memcpy(callsign,s,(size_t)call);
  callsign[call] = '\0';
  memcpy(message,s + 9,(size_t)len);
  message[len] = '\0';
  return true;
}

static int take_line(struct dstar_gps *g){
  double lat,lon;
  char source[DSTAR_GPS_CALL + 1];
  if(dstar_gps_line(g->line,g->n,&lat,&lon,source)){
    g->latitude = lat;
    g->longitude = lon;
    strcpy(g->source,source);
    g->valid = true;
    return DSTAR_GPS_POSITION;
  }
  if(dstar_gps_message_line(g->line,g->n,g->message_source,g->message))
    return DSTAR_GPS_MESSAGE_LINE;
  return 0;
}

// Whether a line so far is an Icom GPS message's callsign and comma, its message not yet whole: a '$'
// in the message is the message's, not a new NMEA sentence
static bool icom_message_so_far(char const *s,size_t n){
  if(n < 9 || n >= 8 + 1 + DSTAR_GPS_MESSAGE || s[8] != ',')
    return false;
  int call = 0;
  while(call < 8 && (upper_or_digit(s[call]) || (call > 0 && s[call] == '/')))
    call++;
  if(call < 3)
    return false;
  for(int i=call; i < 8; i++)
    if(s[i] != ' ')
      return false;
  return true;
}

int dstar_gps_feed(struct dstar_gps *g,uint8_t const *chars,int count){
  int got = 0;
  for(int i=0; i < count; i++){
    char const c = (char)chars[i];
    if(c == '\r' || c == '\n'){
      if(g->n > 0)
        got |= take_line(g);
      g->n = 0;
    } else if(c == '$' && g->n > 0 && !(g->n == 1 && g->line[0] == '$') && !(g->n >= 2 && g->line[0] == '$' && g->line[1] == '$')
              && !icom_message_so_far(g->line,g->n)){
      g->line[0] = '$'; // a new NMEA sentence: the last lost its end (a D-PRS packet may hold a '$')
      g->n = 1;
    } else {
      if(g->n >= DSTAR_GPS_LINE){
        // Full without an end: reports have run together. Tried as a line, then kept from the
        // first '$' of its last DSTAR_GPS_REPORT characters, a report being received kept whole
        got |= take_line(g);
        char const *tail = g->line + g->n - DSTAR_GPS_REPORT;
        char const *dollar = memchr(tail,'$',DSTAR_GPS_REPORT);
        g->n = dollar == NULL ? 0 : (size_t)(g->line + g->n - dollar);
        if(dollar != NULL)
          memmove(g->line,dollar,g->n);
      }
      g->line[g->n++] = c;
    }
  }
  return got;
}
