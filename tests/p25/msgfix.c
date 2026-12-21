// Crafted-message tests for the p25d message decoding fixes (B1-B9, C1, C2, D1, D2, D3).
// Some fields are read from the struct, the rest is checked in the log line.
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "p25msg.h"
#include "p25p1msg.h"
#include "p25p2mac.h"

static int Fails, Checks;

static void put(uint8_t *p, int off, int len, uint32_t v){
  for(int i = 0; i < len; i++){
    int const b = off + i;
    int const bitv = (v >> (len - 1 - i)) & 1;
    if(bitv)
      p[b >> 3] |= 0x80 >> (b & 7);
    else
      p[b >> 3] &= ~(0x80 >> (b & 7));
  }
}

static void check(char const *item, char const *what, int ok){
  Checks++;
  if(!ok)
    Fails++;
  printf("  %s %s: %s\n", ok ? "PASS" : "FAIL", item, what);
}
static void has(char const *item, char const *line, char const *s){
  char what[256];
  snprintf(what, sizeof what, "line has \"%s\"", s);
  check(item, what, strstr(line, s) != NULL);
}
static void lacks(char const *item, char const *line, char const *s){
  char what[256];
  snprintf(what, sizeof what, "line lacks \"%s\"", s);
  check(item, what, strstr(line, s) == NULL);
}

static char Line[1024];
static char const *fmt(struct p25_msg const *m){
  p25_format(Line, sizeof Line, m, NULL);
  printf("    %s\n", Line);
  return Line;
}
static char const *tsbk(struct p25_msg *m, uint8_t t[12]){
  p25_decode_tsbk(m, t);
  return fmt(m);
}
static void tsbk_init(uint8_t t[12], int opcode, int mfid){
  memset(t, 0, 12);
  t[0] = 0x80 | opcode;
  t[1] = mfid;
}

// A 12-octet AMBTC header and one data block
static void ambtc(uint8_t pdu[24], bool outbound, int mfid, uint32_t llid, int opcode, int svc){
  memset(pdu, 0, 24);
  put(pdu, 1, 1, 1);            // A/N
  put(pdu, 2, 1, outbound);     // I/O
  put(pdu, 3, 5, 0x17);         // format: AMBTC
  put(pdu, 8, 2, 3);
  put(pdu, 10, 6, 61);          // SAP: trunking control
  pdu[2] = mfid;
  put(pdu, 24, 24, llid);
  put(pdu, 48, 1, 1);
  put(pdu, 49, 7, 1);           // one block to follow
  put(pdu, 58, 6, opcode);
  put(pdu, 64, 8, svc);
}

// A SACCH MAC PDU (IDLE) with one structure at octet 1
static char const *mac_line(struct p25_mac_pdu *pdu, int index){
  p25_mac_format(Line, sizeof Line, pdu, index, NULL);
  printf("    %s\n", Line);
  return Line;
}
static void mac_init(uint8_t o[23], int type){
  memset(o, 0, 23);
  put(o, 0, 3, type);
  put(o, 3, 3, 7);
}

int main(void){
  struct p25_msg m;
  uint8_t t[12];
  uint8_t pdu[24];
  uint8_t lc[9];
  uint8_t o[23];
  struct p25_mac_pdu mp;

  printf("B1 AMBTC direction\n");
  ambtc(pdu, false, 0, 1234, 0x00, 0);        // inbound 0x00: a group voice service request
  put(pdu + 12, 16, 16, 0x1123);
  put(pdu + 12, 48, 16, 777);
  p25_decode_pdu(&m, pdu, 24);
  fmt(&m);
  check("B1", "inbound AMBTC 0x00 is not a grant", m.kind == P25_UNKNOWN);
  has("B1", Line, "MBT UNKNOWN");
  ambtc(pdu, true, 0, 1234, 0x00, 0);         // outbound: the grant
  put(pdu + 12, 16, 16, 0x1123);
  put(pdu + 12, 48, 16, 777);
  p25_decode_pdu(&m, pdu, 24);
  fmt(&m);
  check("B1", "outbound AMBTC 0x00 is still the grant", m.kind == P25_GRP_V_CH_GRANT && m.group == 777 && m.src == 1234);
  ambtc(pdu, false, 0x90, 1234, 0x02, 0);     // inbound Motorola 0x02
  p25_decode_pdu(&m, pdu, 24);
  fmt(&m);
  check("B1", "inbound Motorola AMBTC 0x02 is not a grant", m.kind == P25_UNKNOWN);

  printf("B2 AMBTC unit-to-unit source\n");
  for(int op = 0x04; op <= 0x06; op += 2){
    ambtc(pdu, true, 0, 1234, op, 0x40);      // header source address: the WUID 1234
    put(pdu + 12, 0, 20, 0xbee00);              // source WACN, system
    put(pdu + 12, 20, 12, 0x123);
    put(pdu + 12, 32, 24, 999999);              // source ID (the SUID's)
    put(pdu + 12, 56, 24, 5678);                // target address
    put(pdu + 12, 80, 16, 0x1123);              // channel (T)
    p25_decode_pdu(&m, pdu, 24);
    fmt(&m);
    check("B2", op == 4 ? "0x04 src is the header's source address" : "0x06 src is the header's source address", m.src == 1234);
    has("B2", Line, "src=1234 tgt=5678");
  }

  printf("B4 TIME_DATE_ANN\n");
  tsbk_init(t, 0x35, 0);
  put(t, 16, 1, 1); put(t, 17, 1, 1); put(t, 18, 1, 1);   // VD VT VL
  put(t, 20, 1, 1); put(t, 21, 11, 480);                   // subtract 480 minutes: UTC-8:00
  put(t, 32, 4, 11); put(t, 36, 5, 26); put(t, 41, 13, 26);
  put(t, 56, 5, 13); put(t, 61, 6, 45); put(t, 67, 6, 30);
  tsbk(&m, t);
  check("B4", "year, month, day", m.year == 2026 && m.month == 11 && m.day == 26);
  check("B4", "hour, minute", m.hour == 13 && m.minute == 45);
  has("B4", Line, "date=2026-11-26 time=13:45:30 utc_offset=-8:00");
  put(t, 16, 1, 0); put(t, 18, 1, 0); put(t, 20, 1, 0); put(t, 21, 11, 330);  // date and offset invalid
  tsbk(&m, t);
  lacks("B4", Line, "date=");
  lacks("B4", Line, "utc_offset=");
  has("B4", Line, "time=13:45:30");
  put(t, 16, 1, 1); put(t, 17, 1, 0); put(t, 18, 1, 1);    // time invalid, offset +5:30
  tsbk(&m, t);
  lacks("B4", Line, "time=");
  has("B4", Line, "date=2026-11-26 utc_offset=+5:30");

  printf("B5 TELE_INT_ANS_REQ\n");
  tsbk_init(t, 0x0a, 0);
  int const digits[10] = { 5, 5, 5, 1, 2, 3, 4, 5, 6, 7 };
  for(int i = 0; i < 10; i++)
    put(t, 16 + 4 * i, 4, digits[i]);
  put(t, 56, 24, 1234567);
  tsbk(&m, t);
  check("B5", "target from bits 56-79", m.tgt == 1234567);
  has("B5", Line, "unit=1234567 digits=5551234567");
  lacks("B5", Line, "timer=");
  int const special[10] = { 10, 11, 15, 0, 15, 3, 13, 14, 15, 15 };  // * # A D hookflash pause null
  for(int i = 0; i < 10; i++)
    put(t, 16 + 4 * i, 4, special[i]);
  tsbk(&m, t);
  has("B5", Line, "digits=*#AD!,");
  check("B5", "the digits are exactly *#AD!,", !strcmp(m.digits, "*#AD!,"));

  printf("B6/C1 U_REG_CMD, AUTH_CMD, ROAM_ADDR_CMD\n");
  tsbk_init(t, 0x2d, 0);
  put(t, 16, 16, 0xffff);   // reserved octets, set to catch a wrong offset
  put(t, 32, 24, 100001);
  put(t, 56, 24, 200002);
  tsbk(&m, t);
  check("B6", "U_REG_CMD target 32-55, source 56-79", m.tgt == 100001 && m.src == 200002);
  has("B6", Line, "src=200002 tgt=100001");
  mac_init(o, P25_MAC_IDLE);
  o[1] = 0x6d;                       // MAC U_REG_CMD: target 8-31, source 32-55 of the structure
  put(o, 16, 24, 100001);
  put(o, 40, 24, 200002);
  p25_mac_decode(&mp, P25_MAC_SACCH, o, 180);
  mac_line(&mp, 0);
  check("C1", "MAC 0x6d target and source", mp.s[0].msg.tgt == 100001 && mp.s[0].msg.src == 200002);
  has("C1", Line, "src=200002 tgt=100001");
  tsbk_init(t, 0x2e, 0);
  put(t, 16, 8, 0xff);
  put(t, 24, 20, 0xbee00);
  put(t, 44, 12, 0x123);
  put(t, 56, 24, 300003);
  tsbk(&m, t);
  check("B6", "AUTH_CMD WACN, system, target", m.tgt == 300003 && m.wacn == 0xbee00 && m.sysid == 0x123);
  has("B6", Line, "tgt=300003 wacn=0xbee00 sys=0x123");
  tsbk_init(t, 0x36, 0);
  put(t, 16, 8, 0x01);
  put(t, 24, 20, 0xbee00);
  put(t, 44, 12, 0x123);
  put(t, 56, 24, 300003);
  tsbk(&m, t);
  check("B6", "ROAM_ADDR_CMD WACN, system, target", m.tgt == 300003 && m.wacn == 0xbee00 && m.sysid == 0x123);
  has("B6", Line, "tgt=300003 stack_op=1 wacn=0xbee00 sys=0x123");
  mac_init(o, P25_MAC_IDLE);         // MAC 0x76: the line must not change
  o[1] = 0x76;
  put(o, 16, 8, 10);
  put(o, 24, 8, 1);
  put(o, 32, 20, 0xbee00);
  put(o, 52, 12, 0x123);
  put(o, 64, 24, 300003);
  p25_mac_decode(&mp, P25_MAC_SACCH, o, 180);
  mac_line(&mp, 0);
  has("B6", Line, "MAC ROAM_ADDR_CMD chan=sacch pdu=idle tgt=300003 wacn=0xbee00 sys=0x123");
  lacks("B6", Line, "stack_op");

  printf("B7 Motorola base station ID\n");
  tsbk_init(t, 0x0b, 0x90);
  char const *cs = "KA6SQG";
  for(int i = 0; cs[i]; i++)
    put(t, 16 + 6 * i, 6, cs[i] - 43);
  put(t, 64, 16, 0x1123);
  tsbk(&m, t);
  check("B7", "callsign KA6SQG", strcmp(m.cwid, "KA6SQG") == 0);
  has("B7", Line, "cwid=\"KA6SQG\"");
  tsbk_init(t, 0x0b, 0x90);
  cs = "W1AW/9";
  for(int i = 0; cs[i]; i++)
    put(t, 16 + 6 * i, 6, cs[i] - 43);
  tsbk(&m, t);
  has("B7", Line, "cwid=\"W1AW/9\"");

  printf("B8 ACK_RSP_FNE and Motorola ACK_RSP\n");
  for(int mf = 0; mf < 1; mf++){
    char const *it = "B8 0x20";
    tsbk_init(t, 0x20, 0);
    put(t, 16, 1, 1); put(t, 17, 1, 0); put(t, 18, 6, 0x05);
    put(t, 24, 8, 0xaa);                // reserved when EX=0
    put(t, 32, 24, 4444);
    put(t, 56, 24, 5555);
    tsbk(&m, t);
    has(it, Line, "tgt=5555 src=4444");
    lacks(it, Line, "wacn=");
    put(t, 17, 1, 1);                   // EX=1: WACN and system
    put(t, 24, 20, 0xbee00); put(t, 44, 12, 0x123);
    tsbk(&m, t);
    check(it, "AIV=1 EX=1 sets no source", m.src == 0);
    has(it, Line, "tgt=5555 wacn=0xbee00 sys=0x123");
    lacks(it, Line, "src=");
    put(t, 16, 1, 0);                   // AIV=0: nothing
    tsbk(&m, t);
    check(it, "AIV=0 sets no source", m.src == 0);
    lacks(it, Line, "src=");
    lacks(it, Line, "wacn=");
  }
  // Motorola 0x08 keeps its source whatever bits 16-17 say (unchanged: BBAD-A 3.98, sdrtrunk)
  tsbk_init(t, 0x08, 0x90);
  put(t, 16, 1, 1); put(t, 17, 1, 1); put(t, 18, 6, 0x05);
  put(t, 32, 24, 4444); put(t, 56, 24, 5555);
  tsbk(&m, t);
  has("B8 MOT 0x08", Line, "tgt=5555 src=4444 svc_type=0x05 aiv=1 ex=1");
  mac_init(o, P25_MAC_IDLE);           // MAC 0x60, ACK_RSP_FNE abbreviated: the TSBK less its MFID
  o[1] = 0x60;
  put(o, 16, 1, 1); put(o, 17, 1, 1); put(o, 18, 6, 0x05);
  put(o, 24, 20, 0xbee00); put(o, 44, 12, 0x123); put(o, 56, 24, 5555);
  p25_mac_decode(&mp, P25_MAC_SACCH, o, 180);
  mac_line(&mp, 0);
  has("B8 MAC 0x60", Line, "tgt=5555 wacn=0xbee00 sys=0x123 svc_type=0x05 aiv=1 ex=1");
  lacks("B8 MAC 0x60", Line, "src=");
  mac_init(o, P25_MAC_IDLE);           // MAC MFID90 ACK 0xa8 (BBAD-A 3.98) has no AIV: still a source
  o[1] = 0xa8; o[2] = 0x90; o[3] = 10;
  put(o, 34, 6, 0x05);
  put(o, 40, 24, 4444);
  put(o, 64, 24, 5555);
  p25_mac_decode(&mp, P25_MAC_SACCH, o, 180);
  mac_line(&mp, 0);
  has("B8 MAC 0xa8", Line, "src=4444");

  printf("B9 Channel (R) $FFFF\n");
  tsbk_init(t, 0x03, 0);
  put(t, 32, 16, 0x1123); put(t, 48, 16, 0xffff); put(t, 64, 16, 777);
  tsbk(&m, t);
  check("B9 0x03", "has_b false", !m.has_b);
  lacks("B9 0x03", Line, "ch_ul");
  put(t, 48, 16, 0x1124);
  tsbk(&m, t);
  check("B9 0x03", "a real Channel (R) still present", m.has_b);
  has("B9 0x03", Line, "ch_ul=1-292");
  tsbk_init(t, 0x16, 0);
  put(t, 24, 1, 1); put(t, 32, 16, 0x1123); put(t, 48, 16, 0xffff);
  tsbk(&m, t);
  check("B9 0x16", "has_b false", !m.has_b);
  lacks("B9 0x16", Line, "ch_ul");
  tsbk_init(t, 0x29, 0);
  put(t, 16, 8, 1); put(t, 24, 8, 2); put(t, 32, 16, 0x1123); put(t, 56, 16, 0xffff); put(t, 72, 8, 0x70);
  tsbk(&m, t);
  check("B9 0x29", "has_b false", !m.has_b);
  lacks("B9 0x29", Line, "ch_ul");
  tsbk_init(t, 0x16, 0x90);
  put(t, 32, 16, 0x1123); put(t, 48, 16, 0xffff);
  tsbk(&m, t);
  check("B9 MOT 0x16", "has_b false", !m.has_b);
  lacks("B9 MOT 0x16", Line, "ch_ul");
  tsbk_init(t, 0x14, 0);
  put(t, 24, 16, 0x1123); put(t, 40, 16, 0xffff); put(t, 56, 24, 42);
  tsbk(&m, t);
  check("B9 0x14", "$FFFF: has_b false", !m.has_b);
  lacks("B9 0x14", Line, "ch_ul");
  put(t, 40, 16, 0x1fff);
  tsbk(&m, t);
  check("B9 0x14", "1-4095 is a channel", m.has_b);
  has("B9 0x14", Line, "ch_ul=1-4095");
  memset(lc, 0, 9);
  lc[0] = 0x40 | 0x04;   // standard format: implicit MFID
  put(lc, 24, 16, 777); put(lc, 40, 16, 0x1123); put(lc, 56, 16, 0xffff);
  p25_decode_lc(&m, lc, false);
  fmt(&m);
  check("B9 LC 0x04", "has_b false", !m.has_b);
  lacks("B9 LC 0x04", Line, "ch_ul");
  int const lcop[4] = { 0x26, 0x27, 0x28, 0x29 }, lcul[4] = { 40, 48, 16, 56 };
  for(int i = 0; i < 4; i++){
    memset(lc, 0, 9);
    lc[0] = 0x40 | lcop[i];
    for(int k = 8; k < 72; k += 16)
      put(lc, k, 16, 0x1123);
    put(lc, lcul[i], 16, 0xffff);
    p25_decode_lc(&m, lc, false);
    fmt(&m);
    char it[32];
    snprintf(it, sizeof it, "B9 LC 0x%02x", lcop[i]);
    check(it, "has_b false", !m.has_b);
    lacks(it, Line, "ch_ul");
  }

  printf("C2 structure walk stops after Null Avoid Zero Bias\n");
  mac_init(o, P25_MAC_IDLE);
  o[1] = 0x08; o[2] = 0x03; o[3] = 0x88;     // AZB, length 3
  o[4] = 0x40; o[5] = 0x00;                  // what follows must not be read: a group voice grant
  put(o, 48, 16, 0x1123); put(o, 64, 16, 777); put(o, 80, 24, 1234);
  int n = p25_mac_decode(&mp, P25_MAC_SACCH, o, 180);
  for(int i = 0; i < mp.nstruct; i++)
    mac_line(&mp, i);
  check("C2", "one structure, no grant after the fill", n == 1 && mp.nstruct == 1);
  mac_init(o, P25_MAC_IDLE);
  o[1] = 0x08; o[2] = 0x02;                  // AZB, length 2, then 0x88 fill
  for(int i = 3; i < 21; i++)
    o[i] = 0x88;
  n = p25_mac_decode(&mp, P25_MAC_SACCH, o, 180);
  for(int i = 0; i < mp.nstruct; i++)
    mac_line(&mp, i);
  check("C2", "AZB then 0x88 fill: one structure", n == 1);
  mac_init(o, P25_MAC_IDLE);                 // a structure before the AZB is kept
  o[1] = 0x6d; put(o, 16, 24, 100001); put(o, 40, 24, 200002);
  o[8] = 0x08; o[9] = 0x0d;
  for(int i = 10; i < 21; i++)
    o[i] = 0x88;
  n = p25_mac_decode(&mp, P25_MAC_SACCH, o, 180);
  for(int i = 0; i < mp.nstruct; i++)
    mac_line(&mp, i);
  check("C2", "a structure, then the AZB: two", n == 2 && mp.s[0].msg.kind == P25_U_REG_CMD);

  printf("MAC 0x75 read as the TSBK 0x35 (years past 2000, VD/VT/VL), and the 0x4a line\n");
  mac_init(o, P25_MAC_IDLE);
  o[1] = 0x75;
  put(o, 16, 1, 1); put(o, 17, 1, 1); put(o, 18, 1, 1); put(o, 20, 12, 0x800 | 480);
  put(o, 32, 4, 11); put(o, 36, 5, 26); put(o, 41, 13, 26);
  put(o, 56, 5, 13); put(o, 61, 6, 45); put(o, 67, 6, 30);
  p25_mac_decode(&mp, P25_MAC_SACCH, o, 180);
  mac_line(&mp, 0);
  has("0x75", Line, "MAC TIME_DATE_ANN chan=sacch pdu=idle date=2026-11-26 time=13:45:30 utc_offset=-8:00");
  mac_init(o, P25_MAC_IDLE);
  o[1] = 0x4a;
  for(int i = 0; i < 10; i++)
    put(o, 16 + 4 * i, 4, digits[i]);
  put(o, 56, 24, 1234567);
  p25_mac_decode(&mp, P25_MAC_SACCH, o, 180);
  mac_line(&mp, 0);
  has("same", Line, "unit=1234567 digits=5551234567");

  // Link control against TIA-102.AABF-D 7.3: every field a distinct value
  printf("LC 0x0a, 0x05, 0x13, 0x27 (TIA-102.AABF-D 7.3.29, 7.3.5, 7.3.12, 7.3.25)\n");
  memset(lc, 0, 9);
  lc[0] = 0x40 | 0x0a; // unit to unit voice channel user, extended
  put(lc, 8, 8, 0x01); put(lc, 16, 8, 0xc4); put(lc, 24, 24, 0x123456); put(lc, 48, 24, 0x654321);
  p25_decode_lc(&m, lc, false);
  fmt(&m);
  check("LC 0x0a", "kind UU_V_CH_USR_EXT", m.kind == P25_LC_UU_V_CH_USR_EXT);
  check("LC 0x0a", "service options from octet 2 (0xc4), not octet 1's S bit (0x01)", m.svc == 0xc4);
  check("LC 0x0a", "target 0x123456 from octets 3-5", m.tgt == 0x123456);
  check("LC 0x0a", "source ID 0x654321 from octets 6-8", m.src == 0x654321);
  has("LC 0x0a", Line, "tgt=1193046 src=6636321");
  memset(lc, 0, 9);
  lc[0] = 0x40 | 0x05; // unit to unit answer request
  put(lc, 8, 8, 0xc4); put(lc, 16, 8, 0x01); put(lc, 24, 24, 0x234567); put(lc, 48, 24, 0x765432);
  p25_decode_lc(&m, lc, false);
  fmt(&m);
  check("LC 0x05", "kind UU_ANS_REQ", m.kind == P25_UU_ANS_REQ);
  check("LC 0x05", "service options from octet 1 (0xc4)", m.svc == 0xc4);
  check("LC 0x05", "target 0x234567", m.tgt == 0x234567);
  check("LC 0x05", "source 0x765432", m.src == 0x765432);
  has("LC 0x05", Line, "src=7754802 tgt=2311527");
  memset(lc, 0, 9);
  lc[0] = 0x40 | 0x13; // status query
  put(lc, 24, 24, 0x111111); put(lc, 48, 24, 0x222222);
  p25_decode_lc(&m, lc, false);
  fmt(&m);
  check("LC 0x13", "target 0x111111 and source 0x222222", m.kind == P25_STS_Q && m.tgt == 0x111111 && m.src == 0x222222);
  has("LC 0x13", Line, "src=2236962 tgt=1118481");
  memset(lc, 0, 9);
  lc[0] = 0x40 | 0x27; // adjacent site status broadcast, explicit
  put(lc, 8, 8, 0x33); put(lc, 16, 16, 0x1123); put(lc, 32, 8, 5); put(lc, 40, 8, 7);
  put(lc, 48, 16, 0x1456); put(lc, 64, 8, 0xa0);
  p25_decode_lc(&m, lc, false);
  fmt(&m);
  check("LC 0x27", "octet 8 0xa0 is the flags C=1 F=0 V=1 A=0", m.site_flags == 0xa);
  check("LC 0x27", "no service class", m.svc_class == 0);
  check("LC 0x27", "rfss 5 site 7", m.rfss == 5 && m.site == 7);
  has("LC 0x27", Line, "conv=1 fail=0 valid=1 net=0");
  lacks("LC 0x27", Line, "class=");

  // TIA-102.AABC-D Figure 5.2.2-2, p.69: the data block is Channel (T) in octets 0-1, Channel (R) in
  // 2-3, Group Address in 4-5, reserved in 6-7. The group voice grant (Figure 4.2.1-2, p.41) is
  // reserved, Channel (T), Channel (R), Group Address, which is what the code took this for.
  printf("D1 AMBTC group data channel grant (0x11) layout\n");
  ambtc(pdu, true, 0, 1234, 0x11, 0);
  put(pdu + 12, 0, 16, 0x1123);               // Channel (T): identifier 1, number 0x123
  put(pdu + 12, 16, 16, 0x2456);              // Channel (R): identifier 2, number 0x456
  put(pdu + 12, 32, 16, 0xabcd);              // Group Address
  p25_decode_pdu(&m, pdu, 24);
  fmt(&m);
  check("D1", "the message is the group data channel grant", m.kind == P25_GRP_DATA_CH_GRANT);
  check("D1", "the channel is Channel (T), 1-0x123", m.ch.iden == 1 && m.ch.num == 0x123);
  check("D1", "the group is 0xabcd", m.group == 0xabcd);
  has("D1", Line, "tg=43981");
  has("D1", Line, "ch=1-291");
  ambtc(pdu, true, 0, 1234, 0x11, 0);         // Channel (T) and (R) the same
  put(pdu + 12, 0, 16, 0x3789);
  put(pdu + 12, 16, 16, 0x3789);
  put(pdu + 12, 32, 16, 0x1234);
  p25_decode_pdu(&m, pdu, 24);
  fmt(&m);
  check("D1", "T = R: the channel is 3-0x789", m.ch.iden == 3 && m.ch.num == 0x789);
  check("D1", "T = R: the group is 0x1234", m.group == 0x1234);
  ambtc(pdu, true, 0, 1234, 0x00, 0);         // the group voice grant keeps its own layout
  put(pdu + 12, 16, 16, 0x1123);
  put(pdu + 12, 32, 16, 0x2456);
  put(pdu + 12, 48, 16, 0xabcd);
  p25_decode_pdu(&m, pdu, 24);
  fmt(&m);
  check("D1", "AMBTC 0x00 still reads Channel (T) at octets 2-3 and the group at 6-7",
	m.kind == P25_GRP_V_CH_GRANT && m.ch.iden == 1 && m.ch.num == 0x123 && m.group == 0xabcd);

  // TIA-102.AABC-D Table 2.3.13-1, p.13: after an escape (%1111), %0000-%0011 are DTMF A-D,
  // %0100-%1110 are reserved and %1111 is DTMF null. 4.1.4, p.36: unused digits may be %1111.
  printf("D2 digits after an escape\n");
  static const struct { int d[10]; char const *want; char const *what; } dg[] = {
    { { 15, 15, 5, 0, 3, 15, 15, 15, 15, 15 }, "503", "escape, escape is DTMF null: F F 5 0 3 and five F is 503" },
    { { 1, 2, 15, 4, 3, 15, 0, 15, 3, 9 }, "12?3AD9", "escape, 4 is reserved: 1 2 F 4 3 F 0 F 3 9 is 12?3AD9" },
    { { 15, 15, 15, 15, 15, 15, 15, 15, 15, 15 }, "", "ten F, all unused, is no digits" },
    { { 1, 2, 3, 4, 5, 6, 7, 8, 9, 15 }, "123456789", "an escape with nothing after it writes nothing" },
  };
  for(unsigned c = 0; c < sizeof dg / sizeof dg[0]; c++){
    tsbk_init(t, 0x0a, 0);
    for(int i = 0; i < 10; i++)
      put(t, 16 + 4 * i, 4, dg[c].d[i]);
    tsbk(&m, t);
    check("D2", dg[c].what, !strcmp(m.digits, dg[c].want));
  }
  int reserved_ok = 1;
  for(int v = 4; v <= 14; v++){               // every reserved escape definition
    tsbk_init(t, 0x0a, 0);
    for(int i = 0; i < 10; i++)
      put(t, 16 + 4 * i, 4, 15);
    put(t, 16 + 4, 4, v);
    put(t, 16 + 8, 4, 7);
    p25_decode_tsbk(&m, t);
    if(strcmp(m.digits, "?7")){
      printf("    escape, %d: \"%s\"\n", v, m.digits);
      reserved_ok = 0;
    }
  }
  check("D2", "escape then each of 4 to 14 is reserved, written ?", reserved_ok);

  // TIA-102.BBAD-A 3.12, p.34-35: the MAC form has the same ten digit fields and no coding of
  // its own, so Table 2.3.13-1 is the digits' meaning there too.
  printf("D3 the MAC answer request (0x4a) reads its digits as the TSBK does\n");
  for(unsigned c = 0; c < sizeof dg / sizeof dg[0]; c++){
    mac_init(o, P25_MAC_IDLE);
    o[1] = 0x4a;
    for(int i = 0; i < 10; i++)
      put(o, 16 + 4 * i, 4, dg[c].d[i]);
    put(o, 56, 24, 1234567);
    p25_mac_decode(&mp, P25_MAC_SACCH, o, 180);
    mac_line(&mp, 0);
    check("D3", dg[c].what, !strcmp(mp.s[0].digits, dg[c].want));
  }
  mac_init(o, P25_MAC_IDLE);
  o[1] = 0x4a;
  for(int i = 0; i < 10; i++)
    put(o, 16 + 4 * i, 4, special[i]);
  put(o, 56, 24, 1234567);
  p25_mac_decode(&mp, P25_MAC_SACCH, o, 180);
  mac_line(&mp, 0);
  check("D3", "* # A D hookflash pause null is *#AD!,", !strcmp(mp.s[0].digits, "*#AD!,"));
  has("D3", Line, "unit=1234567 digits=*#AD!,");

  printf("%d of %d checks failed\n", Fails, Checks);
  return Fails != 0;
}
