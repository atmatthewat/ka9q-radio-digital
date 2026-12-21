// The ETSI-audit fixes in dmrcsbk.c and dmrmsg.c: built CSBKs and Short LCs, parsed and described
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrfec.h"
#include "dmrcsbk.h"
#include "dmrmsg.h"
static uint8_t B[96];
static void reset(int opcode){ memset(B,0,sizeof B); for(int i=0;i<6;i++) B[2+i] = (opcode >> (5-i)) & 1; }
static void set(int pos,int n,unsigned v){ for(int i=0;i<n;i++) B[pos+i] = (v >> (n-1-i)) & 1; }
static int Bad;
static void check(char const *name,char const *want,bool present){
  struct dmr_csbk_message m;
  dmr_crc_ccitt_append(B,80,DMR_CRC_MASK_CSBK);
  dmr_csbk_parse(&m,B,1,1,0,DMR_CRC_MASK_CSBK,false);
  char text[512]; dmr_csbk_describe(text,sizeof text,&m);
  bool const has = strstr(text,want) != NULL;
  printf("%s %-28s %s\n",has == present ? "ok  " : "FAIL",name,text);
  Bad += has != present;
}
int main(void){
  // TD_GRANT (52): bit 29 HI_RATE, bit 31 offset timing
  reset(52); set(16,12,5); set(29,1,1); set(32,24,100); set(56,24,200); check("TD_GRANT bit 29 hi-rate","hi-rate",true);
  reset(52); set(16,12,5); set(31,1,1); set(32,24,100); set(56,24,200); check("TD_GRANT bit 31 not hi-rate","hi-rate",false);
  reset(52); set(16,12,5); set(31,1,1); set(32,24,100); set(56,24,200); check("TD_GRANT bit 31 offset","offset",true);
  // TV_GRANT (49): bit 29 late entry
  reset(49); set(16,12,5); set(29,1,1); set(32,24,100); set(56,24,200); check("TV_GRANT bit 29 late-entry","late-entry",true);
  // C_ALOHA (25): bit 17 TSCCAS
  reset(25); set(17,1,1); check("ALOHA bit 17 tsccas","tsccas",true);
  // C_BCAST (40) type 0 Ann_WD_TSCC: AW_FLAG 0 = add; type at 16-20
  reset(40); set(16,5,0); set(33,1,0); set(56,12,7); check("Ann_WD flag 0 = add","add LCN 7",true);
  reset(40); set(16,5,0); set(33,1,1); set(56,12,7); check("Ann_WD flag 1 = withdraw","withdraw LCN 7",true);
  // C_BCAST type 3 Local_Time: offset 30-33, sign 34, fraction 76-77
  reset(40); set(16,5,3); set(30,4,8); set(34,1,1); set(76,2,2); check("Local_Time -8:30","utc-offset=-8:30",true);
  reset(40); set(16,5,3); set(30,4,15); check("Local_Time 15 = none","utc-offset=none",true);
  // CSBKO 38 NACK_Rsp: reason 24-31, source 32-55, target 56-79
  reset(38); set(16,1,1); set(24,8,0x21); set(32,24,1111); set(56,24,2222); check("NACK_Rsp layout","to=2222 from=1111",true);
  // C_ACKD (32) reason 0xA1 at 23-30
  reset(32); set(23,8,0xA1); set(32,24,1); set(56,24,2); check("reason 0xA1 queued for busy","queued for busy",true);
  // Short LC P_SYS_Parms (SLCO 3) bit 18: composite control channel, not registration
  uint8_t s[28] = {0}; s[2] = s[3] = 1; s[18] = 1;
  struct dmr_short_lc slc; dmr_slc_parse(&slc,s); char t[256]; dmr_slc_describe(t,sizeof t,&slc);
  bool ok = strstr(t,"composite-cc") && !strstr(t,"registration");
  printf("%s %-28s %s\n",ok ? "ok  " : "FAIL","P_SYS_Parms bit 18",t); Bad += !ok;
  s[3] = 0; dmr_slc_parse(&slc,s); dmr_slc_describe(t,sizeof t,&slc);   // SLCO 2 C_SYS_Parms
  ok = strstr(t,"registration") && !strstr(t,"composite-cc");
  printf("%s %-28s %s\n",ok ? "ok  " : "FAIL","C_SYS_Parms bit 18",t); Bad += !ok;
  printf("%d failures\n",Bad);
  return Bad != 0;
}
