// dmr_msg_options_init() sets every field (review S4): over garbage, mask learning comes out off
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrmsg.h"
int main(void){
  struct dmr_msg_options o;
  memset(&o,0xA5,sizeof o);
  dmr_msg_options_init(&o);
  unsigned char raw;
  memcpy(&raw,&o.learn_crc_masks,1);
  bool const ok = raw == 0 && o.slot_gap_dibits == 4800 && o.hidden_iv_max_golay_errors == 3;
  printf("%s options init over garbage: learn_crc_masks byte %u\n%s\n",ok ? "ok  " : "FAIL",raw,ok ? "ALL PASS" : "FAILED");
  return !ok;
}
