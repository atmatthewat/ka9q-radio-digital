// A multi-block CSBK whose continuation carries absolute parameters (CG_AP) must carry its header's
// CSBKO (TS 102 361-4 tables 7.16, 7.18, 7.21, 7.72): with it the message completes, without it the
// pair is refused (both with good CRCs)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrcsbk.h"
#include "dmrfec.h"
static void put(uint8_t *b,int at,int n,uint32_t v){ for(int i=0; i < n; i++) b[at + i] = (v >> (n - 1 - i)) & 1; }
static void crc(uint8_t *b,uint16_t mask){ put(b,80,16,dmr_crc_ccitt(b,80,mask)); }
static int run(int continuation_opcode){
  struct dmr_mbc_assembler a;
  dmr_mbc_init(&a,DMR_MBC_MAX_BLOCK_GAP_US);
  uint8_t h[96] = {0},c[96] = {0};
  put(h,0,1,0);                     // LB 0: a continuation follows
  put(h,2,6,DMR_CSBKO_CLEAR);       // P_CLEAR, FID 0
  crc(h,DMR_CRC_MASK_MBC_HEADER);
  put(c,0,1,1);                     // LB 1: the last block
  put(c,2,6,(uint32_t)continuation_opcode);
  crc(c,DMR_CRC_MASK_NONE);
  struct dmr_mbc_event e;
  dmr_mbc_on_burst(&a,&e,DMR_DT_MBC_HEADER,h,1,0,1000,false);
  if(e.status != DMR_MBC_HEADER_ACCEPTED)
    return -1;
  dmr_mbc_on_burst(&a,&e,DMR_DT_MBC_CONTINUATION,c,1,0,31000,false);
  return (int)e.status;
}
int main(void){
  int const same = run(DMR_CSBKO_CLEAR),other = run(DMR_CSBKO_CLEAR + 1);
  bool const ok1 = same == DMR_MBC_COMPLETE,ok2 = other == DMR_MBC_OPCODE_MISMATCH;
  printf("%s continuation with the header's CSBKO: status %d\n",ok1 ? "ok  " : "FAIL",same);
  printf("%s continuation with another CSBKO: status %d\n",ok2 ? "ok  " : "FAIL",other);
  printf("%s\n",ok1 && ok2 ? "ALL PASS" : "FAILED");
  return !(ok1 && ok2);
}
