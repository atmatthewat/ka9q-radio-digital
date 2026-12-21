// Talker alias fragments of two vendors (a review, P2): a block may come before its header, so
// the FID compared is that of whatever is held, header or blocks. Blocks of one FID used to be kept when
// a header of another came after them, or when blocks of another came with no header, and the alias
// was stitched from both
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrmsg.h"

static int Bad;
static void check(char const *what,bool ok){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  Bad += !ok;
}
// The LCs of an alias, 8-bit format: header and blocks 1-3, 217 bits split 49 + 56 x 3 (capmax_alias.c)
static int fragments(struct dmr_lc lc[4],int fid,int base,char const *text){
  uint8_t alias[217] = {0};
  int const n = (int)strlen(text);
  for(int o=0; o < n && 1 + (o + 1) * 8 <= 217; o++)
    for(int i=0; i < 8; i++)
      alias[1 + o * 8 + i] = ((uint8_t)text[o] >> (7 - i)) & 1;
  int const bits = 1 + n * 8;
  int const count = bits <= 49 ? 1 : 1 + (bits - 49 + 55) / 56;
  for(int f=0; f < count; f++){
    uint8_t b[72] = {0};
    int const flco = base + f;
    for(int i=0; i < 6; i++) b[2 + i] = (flco >> (5 - i)) & 1;
    for(int i=0; i < 8; i++) b[8 + i] = (fid >> (7 - i)) & 1;
    if(f == 0){
      b[16] = 0; b[17] = 1; // 8-bit
      for(int i=0; i < 5; i++) b[18 + i] = (n >> (4 - i)) & 1;
      for(int i=0; i < 49; i++) b[23 + i] = alias[i];
    } else {
      for(int i=0; i < 56; i++) b[16 + i] = alias[49 + 56 * (f - 1) + i];
    }
    dmr_lc_parse_bits(&lc[f],b);
  }
  return count;
}
// Feed the LCs in order; the last alias reported, or "" for none
static char const *feed(struct dmr_lc const *const *lcs,int n){
  static char got[DMR_TALKER_ALIAS_TEXT];
  struct dmr_ta_assembler a;
  dmr_ta_reset(&a);
  got[0] = '\0';
  for(int i=0; i < n; i++){
    struct dmr_talker_alias al;
    if(dmr_ta_on_lc(&a,&al,lcs[i]))
      strcpy(got,al.text);
  }
  return got;
}
int main(void){
  struct dmr_lc s[4],m[4];
  // Same length, different text: a stitched alias shows as a mix
  int const ns = fragments(s,0x00,0x04,"STANDARD ALIAS ONE");
  int const nm = fragments(m,0x10,0x14,"CAPMAX ALIAS TWO!!");
  check("both aliases take a header and two blocks",ns == 3 && nm == 3);
  {
    struct dmr_lc const *seq[] = { &s[0],&s[1],&s[2] };
    check("standard alone: whole",strcmp(feed(seq,3),"STANDARD ALIAS ONE") == 0);
  }
  {
    // Capacity Max blocks 1 and 2 first, then the standard header: nothing whole yet
    struct dmr_lc const *seq[] = { &m[1],&m[2],&s[0] };
    char const *g = feed(seq,3);
    printf("     got \"%s\"\n",g);
    check("FID 0x10 blocks, then a FID 0x00 header: not stitched",g[0] == '\0');
  }
  {
    // ... then the standard blocks complete the standard alias
    struct dmr_lc const *seq[] = { &m[1],&m[2],&s[0],&s[1],&s[2] };
    check("... and the FID 0x00 blocks then make the standard alias",strcmp(feed(seq,5),"STANDARD ALIAS ONE") == 0);
  }
  {
    // No header yet: a standard block 1, then a Capacity Max block 2, then the Capacity Max header
    struct dmr_lc const *seq[] = { &s[1],&m[2],&m[0] };
    char const *g = feed(seq,3);
    printf("     got \"%s\"\n",g);
    check("blocks of two FIDs with no header, then a header: not stitched",g[0] == '\0');
  }
  {
    struct dmr_lc const *seq[] = { &s[1],&m[2],&m[0],&m[1] };
    check("... the FID 0x10 block 1 then makes the Capacity Max alias",strcmp(feed(seq,4),"CAPMAX ALIAS TWO!!") == 0);
  }
  {
    // Blocks first, header last, one FID: still assembled
    struct dmr_lc const *seq[] = { &m[1],&m[2],&m[0] };
    check("one FID, blocks before the header: whole",strcmp(feed(seq,3),"CAPMAX ALIAS TWO!!") == 0);
  }
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
