// A Motorola MNIS LRRP packet captured on the air (lwvmobile/dsd-fme#283, as dsd-neo's
// tests/protocol/dmr/test_dmr_event_crc.c carries it): it completes only with MNIS's CRC-32 span, and
// its LRRP then parses (a triggered location near 51.42 N 21.97 E)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "dmrdata.h"
#include "dmrdataapp.h"
static int Packets,Bad;
static void tobits(unsigned char const *o,int n,uint8_t *b){ for(int i=0; i < 8 * n; i++) b[i] = (o[i / 8] >> (7 - i % 8)) & 1; }
static void on_packet(void *arg,struct dmr_data_packet const *p){
  (void)arg;
  Packets++;
  char buf[1024];
  dmr_data_packet_describe(buf,sizeof buf,p);
  printf("%s\n",buf);
  bool ok = p->complete && p->crc_ok && p->crc_mnis_span && p->app != NULL && p->app->kind == DMR_APP_MOTOROLA_LRRP
    && p->app->status == DMR_APP_PARSED;
  if(p->app != NULL){
    dmr_data_app_describe(buf,sizeof buf,p->app);
    printf("%s\n",buf);
    struct dmr_lrrp const *l = &p->app->u.lrrp;
    ok = ok && dmr_lrrp_has_position(l) && fabs(l->latitude - 51.42) < 0.01 && fabs(l->longitude - 21.97) < 0.01;
    printf("  latitude %.4f longitude %.4f\n",l->latitude,l->longitude);
  }
  printf("%s MNIS LRRP packet complete and parsed\n",ok ? "ok  " : "FAIL");
  Bad += !ok;
}
int main(void){
  unsigned char const hdr[12] = {0x02,0x99,0,0,0x64,0,0x04,0x42,0x84,0,0xF4,0xF0};
  unsigned char const ext[12] = {0x1F,0x10,0x02,0x01,0x11,0xF7,0x32,0x0D,0x18,0x23,0x8F,0x80};
  unsigned char const blocks[36] = {0x41,0x34,0x1F,0x9A,0x36,0x71,0xCF,0x51,0x49,0x22,0x23,0x00,0x0F,0xA0,0x02,0x0E,0x21,
                                    0x26,0x6C,0x00,0x25,0x56,0x00,0x00,0,0,0,0,0,0,0,0,0x0F,0xE8,0x1D,0x14};
  struct dmr_data_handlers h = {0};
  h.on_packet = on_packet;
  struct dmr_data_assembler *a = dmr_data_create(&h,NULL);
  unsigned char const *seq[5] = {hdr,ext,blocks,blocks + 12,blocks + 24};
  for(int i=0; i < 5; i++){
    struct dmr_burst b;
    static struct dmr_burst_messages m;
    memset(&b,0,sizeof b);
    memset(&m,0,sizeof m);
    b.slot = 1;
    b.kind = DMR_KIND_DATA;
    b.slot_type_valid = true;
    b.dibit_clock = 1000 + 288ull * i;
    b.data_type = i < 2 ? DMR_DT_DATA_HEADER : DMR_DT_RATE12_DATA;
    m.has_data = true;
    m.data.data_type = b.data_type;
    m.data.bptc_ok = true;
    tobits(seq[i],12,m.data.info);
    dmr_data_on_burst(a,&b,&m);
  }
  dmr_data_flush(a);
  dmr_data_destroy(a);
  Bad += Packets != 1;
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
