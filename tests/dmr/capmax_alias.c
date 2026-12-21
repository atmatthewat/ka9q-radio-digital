// Talker alias: Capacity Max's header and blocks (FID 0x10, FLCO 0x14-0x17) and the standard's (FID 0,
// 0x04-0x07), UTF-8 lengths counted in characters or octets, the strings of sdrtrunk's
// TalkerAliasAssemblerTest (9359f523); nothing reported before the alias is whole; ISO 8859-1 unchanged
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrmsg.h"

static int Bad;
// The LCs of an alias: header and blocks 1-3, the 217 alias bits split 49 + 56 x 3
static int fragments(struct dmr_lc lc[4],int fid,int base,int format,int length,char const *text){
  uint8_t alias[217] = {0};
  int const offset = format == 0 ? 0 : 1, unit = format == 0 ? 7 : 8;
  int const n = (int)strlen(text);
  for(int o=0; o < n && offset + (o + 1) * unit <= 217; o++)
    for(int i=0; i < unit; i++)
      alias[offset + o * unit + i] = ((uint8_t)text[o] >> (unit - 1 - i)) & 1;
  int const bits = offset + n * unit;
  int const count = bits <= 49 ? 1 : 1 + (bits - 49 + 55) / 56;
  for(int f=0; f < count; f++){
    uint8_t b[72] = {0};
    int const flco = base + f;
    for(int i=0; i < 6; i++) b[2 + i] = (flco >> (5 - i)) & 1;
    for(int i=0; i < 8; i++) b[8 + i] = (fid >> (7 - i)) & 1;
    if(f == 0){
      for(int i=0; i < 2; i++) b[16 + i] = (format >> (1 - i)) & 1;
      for(int i=0; i < 5; i++) b[18 + i] = (length >> (4 - i)) & 1;
      for(int i=0; i < 49; i++) b[23 + i] = alias[i];
    } else {
      for(int i=0; i < 56; i++) b[16 + i] = alias[49 + 56 * (f - 1) + i];
    }
    dmr_lc_parse_bits(&lc[f],b);
  }
  return count;
}
static void check(char const *name,int fid,int base,int format,int length,char const *text,char const *want){
  struct dmr_lc lc[4];
  int const count = fragments(lc,fid,base,format,length,text);
  struct dmr_ta_assembler a;
  dmr_ta_reset(&a);
  struct dmr_talker_alias al;
  int reports = 0,at = -1;
  char got[sizeof al.text] = "";
  for(int f=0; f < count; f++)
    if(dmr_ta_on_lc(&a,&al,&lc[f])){
      reports++;
      at = f;
      strcpy(got,al.text);
    }
  bool const ok = reports == 1 && at == count - 1 && strcmp(got,want) == 0;
  printf("%s %s: %d fragment(s), %d report(s), \"%s\"\n",ok ? "ok  " : "FAIL",name,count,reports,got);
  Bad += !ok;
}
int main(void){
  char const *t = "\xd0\xa2\xd0\x95\xd0\xa0\xd0\x9d\xd0\x90\xd0\x92\xd0\x90"; // ТЕРНАВА, 7 characters, 14 octets
  char const *s = "\xd0\xa1\xd0\x90\xd0\x9b\xd0\x90\xd0\x9c\xd0\x90\xd0\x9d\xd0\x94\xd0\xa0\xd0\x90"; // САЛАМАНДРА, 10, 20
  for(int k=0; k < 2; k++){
    int const fid = k == 0 ? 0x10 : 0x00, base = k == 0 ? 0x14 : 0x04;
    char name[64];
    snprintf(name,sizeof name,"%s TERNAVA length 7 (characters)",k == 0 ? "capmax" : "standard");  check(name,fid,base,2,7,t,t);
    snprintf(name,sizeof name,"%s TERNAVA length 14 (octets)",k == 0 ? "capmax" : "standard");     check(name,fid,base,2,14,t,t);
    snprintf(name,sizeof name,"%s SALAMANDRA length 10",k == 0 ? "capmax" : "standard");           check(name,fid,base,2,10,s,s);
    snprintf(name,sizeof name,"%s SALAMANDRA length 20",k == 0 ? "capmax" : "standard");           check(name,fid,base,2,20,s,s);
    snprintf(name,sizeof name,"%s DISPATCH 1 UTF-8",k == 0 ? "capmax" : "standard");               check(name,fid,base,2,10,"DISPATCH 1","DISPATCH 1");
    snprintf(name,sizeof name,"%s W6ABC ISO 8859-1",k == 0 ? "capmax" : "standard");               check(name,fid,base,1,5,"W6ABC","W6ABC");
    snprintf(name,sizeof name,"%s 7-bit",k == 0 ? "capmax" : "standard");                          check(name,fid,base,0,8,"KA6SQG 1","KA6SQG 1");
  }
  // A partial alias is not reported: header and block 1 of SALAMANDRA (13 octets, a character cut off)
  struct dmr_lc lc[4];
  fragments(lc,0x10,0x14,2,10,s);
  struct dmr_ta_assembler a;
  dmr_ta_reset(&a);
  struct dmr_talker_alias al;
  bool const r0 = dmr_ta_on_lc(&a,&al,&lc[0]),r1 = dmr_ta_on_lc(&a,&al,&lc[1]);
  printf("%s partial SALAMANDRA (header and block 1) not reported\n",!r0 && !r1 ? "ok  " : "FAIL");
  Bad += r0 || r1;
  bool const r2 = dmr_ta_on_lc(&a,&al,&lc[2]);
  bool const again = dmr_ta_on_lc(&a,&al,&lc[2]);
  printf("%s with block 2: \"%s\"; a repeat not reported again\n",r2 && strcmp(al.text,s) == 0 && !again ? "ok  " : "FAIL",r2 ? al.text : "");
  Bad += !r2 || strcmp(al.text,s) != 0 || again;
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
