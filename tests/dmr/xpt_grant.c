// Hytera XPT channel grant (FID 0x68 FLCO 0x09) on sdrtrunk's own capture, 49 68 50 10 00 34 00 2A F9:
// LCN 5, free repeater 1, group, talkgroup 52, source 11001 (16-bit addresses at 32-47 and 56-71)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include "dmrmsg.h"
int main(void){
  uint8_t const lc9[9] = {0x49,0x68,0x50,0x10,0x00,0x34,0x00,0x2A,0xF9};
  struct dmr_lc lc;
  dmr_lc_parse(&lc,lc9);
  struct dmr_lc_hytera_xpt_grant const *g = &lc.u.xpt_grant;
  char text[256];
  dmr_lc_describe(text,sizeof text,&lc);
  printf("%s\n",text);
  bool const ok = lc.body == DMR_LCB_HYTERA_XPT_GRANT && g->channel == 5 && g->free_repeater == 1 && g->handshake == 0
    && g->group && g->target == 52 && g->source == 11001;
  printf("%s %s\n",ok ? "ok  " : "FAIL","XPT grant fields");
  printf("%s\n",ok ? "ALL PASS" : "FAILED");
  return !ok;
}
