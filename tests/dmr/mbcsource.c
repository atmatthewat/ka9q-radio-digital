// A CSBKO 56 multi-block message: a data grant from a base station, BS_Dwn_Act from a mobile
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <stdio.h>
#include <string.h>
#include "dmrfec.h"
#include "dmrcsbk.h"

static int run(bool mobile){
  uint8_t h[96],k[96];
  memset(h,0,sizeof h); memset(k,0,sizeof k);
  int const op = 56;                   // CSBKO in bits 2-7, LB 0, PF 0, FID 0
  for(int i=0; i < 6; i++) h[2 + i] = (op >> (5 - i)) & 1;
  for(int i=16; i < 80; i++) h[i] = (i * 7 + 3) % 5 == 0;
  dmr_crc_ccitt_append(h,80,DMR_CRC_MASK_MBC_HEADER);
  k[0] = 1;                            // the last block
  for(int i=1; i < 80; i++) k[i] = (i * 3) % 7 == 0;
  for(int i=0; i < 6; i++) k[2 + i] = (op >> (5 - i)) & 1; // a CG_AP repeats its header's CSBKO (TS 102 361-4 table 7.18)
  dmr_crc_ccitt_append(k,80,DMR_CRC_MASK_NONE);
  struct dmr_mbc_assembler a;
  dmr_mbc_init(&a,DMR_MBC_MAX_BLOCK_GAP_US);
  struct dmr_mbc_event e;
  dmr_mbc_on_burst(&a,&e,DMR_DT_MBC_HEADER,h,1,1,1000,mobile);
  if(e.status != DMR_MBC_HEADER_ACCEPTED){ printf("header refused %d\n",e.status); return -1; }
  dmr_mbc_on_burst(&a,&e,DMR_DT_MBC_CONTINUATION,k,1,1,31000,mobile);
  if(!e.has_message){ printf("not complete %d\n",e.status); return -1; }
  printf("%s: kind %d, CG_AP %s\n",mobile ? "mobile" : "base station",e.message.kind,e.message.has_absolute ? "yes" : "no");
  if(e.message.has_absolute == mobile) return -1;  // a base station's 56 carries a CG_AP, a mobile's does not
  return e.message.kind;
}

int main(void){
  int const bs = run(false), ms = run(true);
  printf("base station: kind %d (grant %d)  mobile: kind %d (BS_Dwn_Act %d)\n",bs,DMR_CSBK_GRANT,ms,DMR_CSBK_BS_DOWNLINK_ACTIVATION);
  return bs == DMR_CSBK_GRANT && ms == DMR_CSBK_BS_DOWNLINK_ACTIVATION ? 0 : 1;
}
