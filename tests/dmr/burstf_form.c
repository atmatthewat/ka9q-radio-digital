// Burst F's form chosen by the EMB's PI (TS 102 361-1 9.3.2, 6.4.2): each form decoded under the PI
// that selects it, and under the other PI (not decoded, the mismatch counted); an RC burst never gives
// encryption parameters
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrfec.h"
#include "dmrmsg.h"

static int Bad;
static void check(char const *name,uint32_t info,bool rc_form,bool pi,bool want_decoded,int want_kind,bool want_mismatch){
  struct dmr_burst b;
  dmr_burst_init(&b);
  b.kind = DMR_KIND_VOICE_F;
  b.emb_valid = true;
  b.emb_pi = pi;
  b.emb_lcss = DMR_LCSS_SINGLE;
  uint8_t bits[32];
  dmr_single_burst_encode(info,bits,rc_form);
  for(int i=0; i < 264; i++)
    b.confidence[i] = 1.0f;
  for(int i=0; i < 32; i++)
    b.bits[116 + i] = bits[i];
  struct dmr_single_burst s;
  memset(&s,0,sizeof s);
  bool mismatch = false;
  bool const decoded = dmr_single_burst_decode_burst(&s,&b,DMR_SINGLE_BURST_MAX_CORRECTED,b.emb_pi,&mismatch);
  bool const ok = decoded == want_decoded && (!decoded || (int)s.kind == want_kind) && mismatch == want_mismatch;
  printf("%s %s: decoded %d kind %d mismatch %d\n",ok ? "ok  " : "FAIL",name,decoded,decoded ? (int)s.kind : -1,mismatch);
  Bad += !ok;
}
int main(void){
  // RC: 4 RC bits and their CRC-7, as dmr_single_burst_parse() reads them
  uint8_t rcbits[11] = {1,0,1,1};
  uint32_t const rc = (0xBu << 7) | dmr_crc7(rcbits,4,0);
  uint32_t const encryption = (7u << 3) | 4u; // key 7, AES-128
  check("null, PI=0",0,false,false,true,DMR_SB_NULL,false);
  check("null form, PI=1",0,false,true,false,0,true);
  check("encryption parameters, PI=0",encryption,false,false,true,DMR_SB_ENCRYPTION_PARAMETERS,false);
  check("encryption parameters form, PI=1",encryption,false,true,false,0,true);
  check("reverse channel, PI=1",rc,true,true,true,DMR_SB_REVERSE_CHANNEL,false);
  check("reverse channel form, PI=0",rc,true,false,false,0,true);
  // Through the message decoder: an RC burst F with PI = 1 is RC, counted, never encryption
  struct dmr_msg_decoder d;
  dmr_msg_init(&d,NULL);
  struct dmr_burst b;
  dmr_burst_init(&b);
  b.kind = DMR_KIND_VOICE_F;
  b.slot = 1;
  b.emb_valid = true;
  b.emb_pi = true;
  b.emb_lcss = DMR_LCSS_SINGLE;
  uint8_t bits[32];
  dmr_single_burst_encode(rc,bits,true);
  for(int i=0; i < 264; i++)
    b.confidence[i] = 1.0f;
  for(int i=0; i < 32; i++)
    b.bits[116 + i] = bits[i];
  static struct dmr_burst_messages m;
  dmr_msg_decode(&d,&m,&b);
  bool const ok = m.has_single_burst && m.single_burst.kind == DMR_SB_REVERSE_CHANNEL && !m.single_burst_form_mismatch
    && d.counters.single_bursts == 1;
  printf("%s message decoder: RC burst with PI=1 is reverse channel (kind %d)\n",ok ? "ok  " : "FAIL",(int)m.single_burst.kind);
  Bad += !ok;
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
