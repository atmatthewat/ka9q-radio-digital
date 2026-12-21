// What link control words say about encryption (dmr_lc_privacy): FID 0x10 FLCO 0x20 by its service
// options' privacy bit, as other voice LCs; the encryption parameters LC always encrypted
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include "dmrmsg.h"
static int Bad;
static void check(char const *name,uint8_t flco,uint8_t fid,uint8_t options,enum dmr_lc_privacy want){
  uint8_t lc9[9] = {flco,fid,options,0,0,7,0,0x10,0x7B};
  struct dmr_lc lc;
  dmr_lc_parse(&lc,lc9);
  enum dmr_lc_privacy const got = dmr_lc_privacy(&lc);
  printf("%s %s: %d\n",got == want ? "ok  " : "FAIL",name,(int)got);
  Bad += got != want;
}
int main(void){
  check("Cap+ 0x20, options 0x00",0x20,0x10,0x00,DMR_LC_CLEAR);
  check("Cap+ 0x20, options 0x40",0x20,0x10,0x40,DMR_LC_ENCRYPTED);
  check("standard group voice, 0x00",0x00,0x00,0x00,DMR_LC_CLEAR);
  check("standard group voice, 0x40",0x00,0x00,0x40,DMR_LC_ENCRYPTED);
  check("Motorola group voice, 0x40",0x00,0x10,0x40,DMR_LC_ENCRYPTED);
  check("encryption parameters 0x21",0x21,0x10,0x00,DMR_LC_ENCRYPTED);
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
