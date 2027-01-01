// dstar-gps: positions from the slow data's GPS blocks (dstargps.c): NMEA and D-PRS lines, their
// checksums, and lines run together or cut short, fed as the slow data delivers them
// Copyright 2026, Chris Hanson
#include <locale.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dstarfec.h"
#include "dstargps.h"

static int failures = 0,checks = 0;
static void check(bool ok,char const *what){
  checks++;
  if(!ok){
    failures++;
    printf("FAIL %s\n",what);
  }
}
static bool near(double a,double b){
  return fabs(a - b) < 1e-5;
}

// Strings built here: one buffer each, big enough for anything below
enum { Size = 4096 };

// An NMEA sentence with its checksum
static char *nmea(char *out,char const *body){
  unsigned sum = 0;
  for(char const *p = body; *p != '\0'; p++)
    sum ^= (uint8_t)*p;
  snprintf(out,Size,"$%s*%02X",body,sum);
  return out;
}
// A D-PRS line: the CRC over the packet (with its CR, or not; byte-swapped, or not)
static char *dprs_as(char *out,char const *packet,bool with_cr,bool swapped){
  size_t const n = strlen(packet);
  if(n + 11 > Size)
    abort();
  uint8_t covered[Size];
  memcpy(covered,packet,n);
  covered[n] = '\r';
  uint16_t c = dstar_crc(covered,(int)(with_cr ? n + 1 : n));
  if(swapped)
    c = (uint16_t)(c >> 8 | c << 8);
  snprintf(out,11,"$$CRC%04X,",c);
  memcpy(out + 10,packet,n + 1);
  return out;
}
static char *dprs(char *out,char const *packet){
  return dprs_as(out,packet,true,false);
}
// A D-PRS line of 'total' characters: the packet's comment filled out with 'fill'
static char *sized(char *out,char const *head,size_t total,char fill){
  char packet[Size];
  size_t const n = total - 10; // after "$$CRCxxxx,"
  memcpy(packet,head,strlen(head));
  memset(packet + strlen(head),fill,n - strlen(head));
  packet[n] = '\0';
  return dprs(out,packet);
}
// As the slow data delivers it: 5 characters a block, the line ended by CR
static void deliver(struct dstar_gps *g,char const *line){
  char s[Size];
  snprintf(s,sizeof s,"%s\r",line);
  size_t const len = strlen(s);
  for(size_t i=0; i < len; i += 5)
    dstar_gps_feed(g,(uint8_t const *)s + i,(int)(len - i < 5 ? len - i : 5));
}
static bool position(char const *line,double lat,double lon){
  struct dstar_gps g;
  dstar_gps_reset(&g);
  deliver(&g,line);
  return g.valid && near(g.latitude,lat) && near(g.longitude,lon);
}
static bool none(char const *line){
  struct dstar_gps g;
  dstar_gps_reset(&g);
  deliver(&g,line);
  return !g.valid;
}
static char *cat(char *out,char const *a,char const *b){
  snprintf(out,Size,"%s%s",a,b);
  return out;
}

int main(void){
  static char a[Size],b[Size],c[Size],d[Size];
  double const lat = 42 + 50.1234 / 60,lon = -(78 + 36.4567 / 60);
  check(position(nmea(a,"GPRMC,123519,A,4250.1234,N,07836.4567,W,000.5,054.7,211126,,,A"),lat,lon),"NMEA RMC");
  check(position(nmea(a,"GNRMC,123519,A,4250.1234,N,07836.4567,W,000.5,054.7,211126,,,A"),lat,lon),"NMEA RMC, another talker (GN)");
  check(position(nmea(a,"GPGGA,123519,4250.1234,N,07836.4567,W,1,08,0.9,245.4,M,-34.0,M,,"),lat,lon),"NMEA GGA");
  check(position(nmea(a,"GPRMC,123519,A,3352.1234,S,15112.5000,E,0,0,211126,,,A"),-(33 + 52.1234 / 60),151 + 12.5 / 60),
        "NMEA south and east");
  check(none(nmea(a,"GPRMC,123519,V,4250.1234,N,07836.4567,W,0,0,211126,,,N")),"RMC without a fix (V)");
  check(none(nmea(a,"GPGGA,123519,4250.1234,N,07836.4567,W,0,00,,,M,,M,,")),"GGA without a fix (0)");
  nmea(a,"GPRMC,123519,A,4250.1234,N,07836.4567,W,0,0,211126,,,A");
  a[10] = '9';
  check(none(a),"NMEA with a wrong checksum");
  check(none("$GPRMC,123519,A,4250.1234,N,07836.4567,W,0,0,211126,,,A"),"NMEA without a checksum");
  check(none(cat(b,nmea(a,"GPRMC,123519,A,4250.1234,N,07836.4567,W,0,0,211126,,,A"),"junk")),"NMEA with bytes after its checksum");
  // Checksummed but not coordinates: minutes of 60, a hemisphere of the other coordinate's, trailing
  // characters, an unknown fix quality
  check(none(nmea(a,"GPRMC,123519,A,4260.0000,N,07836.4567,W,0,0,211126,,,A")),"NMEA with 60 minutes of latitude");
  check(none(nmea(a,"GPRMC,123519,A,4250.1234,N,07860.0000,W,0,0,211126,,,A")),"NMEA with 60 minutes of longitude");
  check(none(nmea(a,"GPRMC,123519,A,4250.1234,E,07836.4567,W,0,0,211126,,,A")),"NMEA latitude with E");
  check(none(nmea(a,"GPRMC,123519,A,4250.1234,N,07836.4567,N,0,0,211126,,,A")),"NMEA longitude with N");
  check(none(nmea(a,"GPRMC,123519,A,4250.12x4,N,07836.4567,W,0,0,211126,,,A")),"NMEA latitude with a letter");
  check(none(nmea(a,"GPRMC,123519,A,4250.,N,07836.4567,W,0,0,211126,,,A")),"NMEA latitude ending in its point");
  check(none(nmea(a,"GPGGA,123519,4807038,N,01131000,E,1")),"NMEA coordinates with a digit for the point");
  check(none(nmea(a,"GPGGA,123519,4250.1234,N,07836.4567,W,X,08,0.9,245.4,M,-34.0,M,,")),"GGA with fix quality X");
  check(position(nmea(a,"GPRMC,123519,A,4250,N,07836,W,0,0,211126,,,A"),42 + 50.0 / 60,-(78 + 36.0 / 60)),
        "NMEA whole minutes, no point");
  check(none(dprs(a,"N0CALL>API705,DSTAR*:!4260.12N/07836.45W>")),"D-PRS with 60 minutes of latitude");
  check(none(dprs(a,"N0CALL>API705,DSTAR*:!4250.12N/07860.45W>")),"D-PRS with 60 minutes of longitude");
  // The minutes' point is NMEA's in any locale (atof() would take a comma)
  if(setlocale(LC_NUMERIC,"de_DE.UTF-8") != NULL || setlocale(LC_NUMERIC,"fr_FR.UTF-8") != NULL){
    check(position(nmea(a,"GPRMC,123519,A,4250.1234,N,07836.4567,W,000.5,054.7,211126,,,A"),lat,lon),
          "NMEA RMC in a locale with a decimal comma");
    setlocale(LC_NUMERIC,"C");
  } else
    printf("(no locale with a decimal comma here: that check not made)\n");
  {
    char packet[400];
    snprintf(packet,sizeof packet,"N0CALL>API705,DSTAR*:!4250.12N/07836.45W>%300s","z");
    check(none(dprs(a,packet)),"a D-PRS report longer than any (300 characters)");
  }

  double const plat = 42 + 50.12 / 60,plon = -(78 + 36.45 / 60);
  char const *packet = "N0CALL>API705,DSTAR*:!4250.12N/07836.45W>IC-705";
  // The CRC covers the packet and its CR, as live reports from the air showed (2026-11-21)
  check(position(dprs(a,packet),plat,plon),"D-PRS, CRC with the CR");
  check(none(dprs_as(a,packet,false,false)),"D-PRS, CRC without the CR: not D-PRS's");
  check(none(dprs_as(a,packet,true,true)),"D-PRS, CRC digits byte-swapped: not D-PRS's");
  dprs(a,packet);
  a[20] = 'X';
  check(none(a),"D-PRS with a wrong CRC");
  check(position(dprs(a,"N0CALL>API52,DSTAR*:/211437z4512.34S/07856.78W[/"),-(45 + 12.34 / 60),-(78 + 56.78 / 60)),
        "D-PRS with a time, in an ID-52's form (a made-up position)");
  check(position(dprs(a,"N0CALL>API705,DSTAR*:/123456z4250.12N/07836.45W>"),plat,plon),"D-PRS with a time");
  check(position(dprs(a,"N0CALL>API705,DSTAR*:=4250.  N/07836.  W>"),42 + 50.0 / 60,-(78 + 36.0 / 60)),
        "D-PRS with position ambiguity");
  check(position(dprs(a,"N0CALL>API705,DSTAR*:!/5L!!<*e7>{?!"),49.5,-72.75),"D-PRS compressed (the APRS spec's example)");
  check(none(dprs(a,"N0CALL>API705,DSTAR*:>status text only")),"D-PRS status, no position");
  check(position(dprs(a,"N0CALL>API705,DSTAR*:!4250.12N/07836.45W>cost $5 $GP"),plat,plon),"D-PRS with '$' in its comment");
  check(position(nmea(a,"GPRMC,000000,A,0000.0000,N,00000.0000,E,0,0,211126,,,A"),0,0),"NMEA with a fix at 0, 0");
  check(none(dprs(a,"N0CALL>API705,DSTAR*:!0000.00N/00000.00E>")),"D-PRS at 0, 0 (perhaps no fix): not taken");

  // A report that lost its line end runs into the next: the next is still taken
  dprs(a,"N0CALL>API705,DSTAR*:!4250.12N/07836.45W>first");
  dprs(b,"N0CALL>API705,DSTAR*:!4251.00N/07836.45W>second");
  a[strlen(a) - 3] = '\0';
  check(position(cat(c,a,b),42 + 51.0 / 60,plon),"D-PRS after one cut short, no line end between");
  dprs(a,"N0CALL>API705,DSTAR*:!4250.12N/07836.45W>first");
  a[30] = '\0';
  check(position(cat(c,a,nmea(b,"GPRMC,123519,A,4250.1234,N,07836.4567,W,0,0,211126,,,A")),lat,lon),
        "NMEA after a D-PRS report cut short");
  check(position(dprs(a,"N0CALL>API705,DSTAR*:!4250.12N/07836.45W>see $$CRC1234,x"),plat,plon),
        "a '$$CRC' in a valid report's comment: the report is still taken whole");
  {
    // Two long reports run together past a report's limit: the second, the latest, is taken
    sized(a,"N0CALL>API705,DSTAR*:!4250.12N/07836.45W>",136,'x');
    sized(b,"N0CALL>API705,DSTAR*:!4251.00N/07836.45W>",136,'x');
    check(strlen(a) + strlen(b) > DSTAR_GPS_REPORT,"two reports longer together than a report's limit");
    check(position(cat(c,a,b),42 + 51.0 / 60,plon),"the second (the latest) is taken");
    // A 255-byte report then another; and a "$$CRC" in the second of two run-together reports' comment
    sized(a,"N0CALL>API705,DSTAR*:!4250.12N/07836.45W>",255,'y');
    check(strlen(a) == 255,"a 255-byte report");
    dprs(b,"N0CALL>API705,DSTAR*:!4251.00N/07836.45W>next");
    check(position(cat(c,a,b),42 + 51.0 / 60,plon),"a 255-byte report, then another without a line end");
    sized(a,"N0CALL>API705,DSTAR*:!4250.12N/07836.45W>",142,'p');
    sized(b,"N0CALL>API705,DSTAR*:!4251.00N/07836.45W>see $$CRC1234,x",158,'q');
    check(strlen(a) == 142 && strlen(b) == 158,"142- and 158-byte reports");
    check(position(cat(c,a,b),42 + 51.0 / 60,plon),"and run together, the second with \"$$CRC\" in its comment");
  }
  {
    // Reports run together past the buffer, its boundary slid across the last one's "$$CRC": the
    // last is taken wherever the boundary falls (it starts at 1018 ... 1027)
    bool all = true;
    for(int shift=0; shift < 10; shift++){
      char run[Size] = "";
      for(int k=0; k < 3; k++)
        strcat(run,sized(a,"N0CALL>API705,DSTAR*:!4250.12N/07836.45W>",255,'r'));
      strcat(run,sized(a,"N0CALL>API705,DSTAR*:!4250.12N/07836.45W>",(size_t)(1018 + shift - 765),'r'));
      strcat(run,dprs(b,"N0CALL>API705,DSTAR*:!4251.00N/07836.45W>last"));
      all = all && position(run,42 + 51.0 / 60,plon);
    }
    check(all,"past the buffer, wherever its boundary falls in the last report's start");
  }
  {
    // A D-PRS report for 42.5 N whose comment holds a valid NMEA sentence for 49 N: the packet's own
    // position is taken
    nmea(a,"GPRMC,123519,A,4900.0000,N,07836.4567,W,0,0,211126,,,A");
    char p[Size];
    snprintf(p,sizeof p,"N0CALL>API705,DSTAR*:!4230.00N/07836.45W>see %s here",a);
    dprs(b,p);
    check(position(b,42.5,plon),"a checksummed sentence in a D-PRS comment doesn't override its position");
    b[strlen(b) - 4] = '\0';
    dprs(c,"N0CALL>API705,DSTAR*:!4251.00N/07836.45W>after");
    check(position(cat(d,b,c),42 + 51.0 / 60,plon),"that report cut short, then another: the other (the quoted sentence isn't taken)");
  }
  {
    char junk[700];
    memset(junk,'z',600);
    junk[600] = '\0';
    check(position(cat(a,junk,dprs(b,"N0CALL>API705,DSTAR*:!4250.12N/07836.45W>")),plat,plon),"a report after a long run of noise");
  }
  {
    struct dstar_gps g;
    dstar_gps_reset(&g);
    deliver(&g,nmea(a,"GPGGA,123519,4250.1234,N,07836.4567,W,1,08,0.9,245.4,M,-34.0,M,,"));
    deliver(&g,nmea(a,"GPRMC,123520,A,4251.0000,N,07836.4567,W,0,0,211126,,,A"));
    check(g.valid && near(g.latitude,42 + 51.0 / 60),"a later position replaces the earlier");
    deliver(&g,"garbage");
    check(g.valid && near(g.latitude,42 + 51.0 / 60),"a bad line keeps the last position");
    dstar_gps_reset(&g);
    check(!g.valid,"reset forgets it");
  }
  {
    struct dstar_gps g;
    dstar_gps_reset(&g);
    nmea(a,"GPRMC,123519,A,4250.1234,N,07836.4567,W,0,0,211126,,,A");
    snprintf(b,Size,"$GPGGA,12351%s\r",a); // a sentence whose end was lost, then one whole
    dstar_gps_feed(&g,(uint8_t const *)b,(int)strlen(b));
    check(g.valid && near(g.latitude,lat),"a sentence after one cut short");
  }
  // D-PRS names its sender; NMEA nobody
  {
    struct dstar_gps g;
    dstar_gps_reset(&g);
    dprs(a,"N0CALL-9>API705,DSTAR*:!4500.00S/07800.00W>");
    snprintf(b,Size,"%s\r",a);
    int const got = dstar_gps_feed(&g,(uint8_t const *)b,(int)strlen(b));
    check(got == DSTAR_GPS_POSITION && strcmp(g.source,"N0CALL-9") == 0,"D-PRS: its sender");
    nmea(a,"GPRMC,123519,A,4250.1234,N,07836.4567,W,0,0,211126,,,A");
    snprintf(b,Size,"%s\r",a);
    dstar_gps_feed(&g,(uint8_t const *)b,(int)strlen(b));
    check(g.valid && g.source[0] == '\0',"NMEA: no sender");
    static char const *const Bad[] = { "n0call>APRS", "N0CALLXX>APRS", "N0CALL-16>APRS", "N0CALL-05>APRS", "N0CALL->APRS",
      ">APRS", "N0-CALL>APRS" };
    for(size_t i=0; i < sizeof Bad / sizeof Bad[0]; i++){
      char packet[64];
      snprintf(packet,sizeof packet,"%s,DSTAR*:!4500.00S/07800.00W>",Bad[i]);
      dprs(a,packet);
      double lat,lon;
      char source[DSTAR_GPS_CALL + 1];
      snprintf(c,Size,"D-PRS from \"%s\": not a sender, not taken",Bad[i]);
      check(!dstar_gps_line(a,strlen(a),&lat,&lon,source),c);
    }
  }
  // An Icom GPS message line (NMEA mode): exactly a callsign in 8, a comma, the message in 20
  {
    struct dstar_gps g;
    dstar_gps_reset(&g);
    char const *line = "N0CALL  ,hello there         \r";
    int got = 0;
    for(size_t i=0; i < strlen(line); i += 5)
      got |= dstar_gps_feed(&g,(uint8_t const *)line + i,(int)(strlen(line) - i < 5 ? strlen(line) - i : 5));
    check(got == DSTAR_GPS_MESSAGE_LINE && strcmp(g.message,"hello there") == 0 && strcmp(g.message_source,"N0CALL") == 0,
          "Icom GPS message");
    check(!g.valid,"a message is no position");
    static char const *const Bad[] = {
      "N0CALL  ,hello there        ",   // 19
      "N0CALL  ,hello there          ", // 21
      "N0CALL   hello there         ",  // no comma
      "N0 CALL ,hello there         ",  // a space inside the callsign
      "n0call  ,hello there         ",
      "N0CALL  ,                    ",  // nothing said
      "N0CALL  ,hello\001there         ",
    };
    for(size_t i=0; i < sizeof Bad / sizeof Bad[0]; i++){
      char call[9],message[DSTAR_GPS_MESSAGE + 1];
      snprintf(c,Size,"not an Icom GPS message: \"%s\"",Bad[i]);
      check(!dstar_gps_message_line(Bad[i],strlen(Bad[i]),call,message),c);
    }
  }
  printf("%s: %d checks, %d failed\n",failures == 0 ? "passed" : "FAILED",checks,failures);
  return failures != 0;
}
