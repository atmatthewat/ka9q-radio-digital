// CRC mask learning: LC headers with a non-standard RS mask through the data decoder, CSBKs with a
// non-standard CRC mask through the control plane; the first sighting refused, the second accepted
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrfec.h"
#include "dmrmsg.h"
#include "dmrcsbk.h"
#include "dmrsite.h"
static int Bad;
static void expect(char const *what,bool ok){ printf("%s %s\n",ok ? "ok  " : "FAIL",what); Bad += !ok; }
static int Learned;
static void learned(void *a,enum dmr_crc_check k,uint8_t op,uint8_t fid,uint32_t r){ (void)a; Learned++; printf("     learned %s %u/0x%02X 0x%X\n",dmr_crc_check_name(k),op,fid,r); }
static void lc_burst(struct dmr_burst *b,uint8_t mask,uint64_t t){
  uint8_t info[96] = {0};
  // Group voice LC: FLCO 0, FID 0, service options 0 (clear), TG 3 at 24-47, source 1301 at 48-71
  for(int i=0;i<24;i++){ info[24+i] = (3 >> (23-i)) & 1; info[48+i] = (1301 >> (23-i)) & 1; }
  dmr_rs129_encode_bits(info,mask);
  uint8_t bits196[196];
  dmr_bptc196_encode(info,bits196,NULL);
  dmr_burst_init(b);
  dmr_bptc196_to_burst(bits196,b->bits);
  for(int i=0;i<264;i++) b->confidence[i] = 1;
  b->kind = DMR_KIND_DATA; b->slot_type_valid = true; b->data_type = DMR_DT_VOICE_LC_HEADER; b->slot = 1; b->timestamp_us = t;
}
int main(void){
  // ---- RS(12,9) learned on voice LC headers ----
  struct dmr_crc_learner l; dmr_crc_learner_init(&l); l.learned = learned;
  struct dmr_burst b; struct dmr_data_burst d;
  lc_burst(&b,0x55,1000000); dmr_data_decode_learning(&d,&b,NULL,&l);
  expect("LC with mask 0x55, first: check failed",d.status == DMR_DATA_CHECK_FAILED);
  lc_burst(&b,0x55,2000000); dmr_data_decode_learning(&d,&b,NULL,&l);
  expect("LC with mask 0x55, second: valid, learned",d.status == DMR_DATA_VALID && d.learned_mask && d.has_lc && !d.lc_uncorrected);
  char text[512]; dmr_data_describe(text,sizeof text,&d); printf("     %s\n",text);
  expect("described as learned",strstr(text,"learned rs mask") != NULL);
  lc_burst(&b,0x55,2000000); dmr_data_decode(&d,&b,NULL);
  expect("without a learner: still failed",d.status == DMR_DATA_CHECK_FAILED);
  lc_burst(&b,DMR_RS_MASK_VOICE_LC_HEADER,3000000); dmr_data_decode_learning(&d,&b,NULL,&l);
  expect("standard mask: valid, not learned",d.status == DMR_DATA_VALID && !d.learned_mask && d.lc_uncorrected);
  lc_burst(&b,0x55,200000000); dmr_data_decode_learning(&d,&b,NULL,&l);
  expect("same residual after the 2 min window: forgotten, refused",d.status == DMR_DATA_CHECK_FAILED);

  // ---- CSBK learned in the control plane ----
  struct dmr_cplane_options po; dmr_cplane_options_init(&po); po.learn_crc_masks = true; po.learned = learned;
  struct dmr_site_context ctx; memset(&ctx,0,sizeof ctx); strcpy(ctx.channel_id,"t");
  struct dmr_cplane *cp = dmr_cplane_create(&ctx,NULL,NULL,&po);
  for(int n=0;n<3;n++){
    struct dmr_burst cb; dmr_burst_init(&cb); cb.kind = DMR_KIND_DATA; cb.slot_type_valid = true; cb.data_type = DMR_DT_CSBK; cb.slot = 1;
    cb.timestamp_us = 1000000u * (n + 1);
    struct dmr_burst_messages m; memset(&m,0,sizeof m); m.slot = 1; m.has_data = true; m.data.data_type = DMR_DT_CSBK;
    m.data.status = DMR_DATA_UNCHECKED; m.superframe_position = -1;
    uint8_t *k = m.data.info; memset(k,0,96);
    int const op = 62; for(int i=0;i<6;i++) k[2+i] = (op >> (5-i)) & 1;  // CAP+ Site Status, FID 0x10
    for(int i=0;i<8;i++) k[8+i] = (0x10 >> (7-i)) & 1;
    k[19+3] = 1; // rest LSN 2-ish
    dmr_crc_ccitt_append(k,80,0x1234);
    dmr_cplane_burst(cp,&cb,&m);
  }
  expect("CSBK with mask 0x1234: accepted from the second",dmr_cplane_learned_csbks(cp) == 2);
  dmr_cplane_destroy(cp);
  expect("each residual announced once (lc, csbk)",Learned == 2);
  char sum[256]; dmr_crc_learner_summary(sum,sizeof sum,&l); printf("     %s\n",sum);
  printf("%d failures\n",Bad);
  return Bad != 0;
}
