// CSBK bit 1 is PF (TS 102 361-1 9.1.8, 9.3.10: reserved, 0): a CSBK or MBC header with it set has
// protected contents, logged but neither parsed nor acted on (sdrtrunk issue 2967). Hytera XPT's
// site state and adjacent sites (FID 0x68 CSBKO 10, 11) use bits 0-1 as a sequence number: exempt.
// Written to compile against the code before the fix too, where the protected checks fail
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrsite.h"
#include "dmrcsbk.h"
#include "dmrfec.h"

static int Bad;
static void check(char const *what,bool ok){ printf("%s %s\n",ok ? "ok  " : "FAIL",what); Bad += !ok; }
static void put(uint8_t *b,int at,int n,uint32_t v){ for(int i=0; i < n; i++) b[at + i] = (v >> (n - 1 - i)) & 1; }
static void crc(uint8_t *b,uint16_t mask){ put(b,80,16,dmr_crc_ccitt(b,80,mask)); }

// A single-block CSBK, LB 1, with PF as given
static void block(uint8_t b[96],bool pf,uint8_t opcode,uint8_t fid){
  memset(b,0,96);
  put(b,0,1,1);
  put(b,1,1,pf);
  put(b,2,6,opcode);
  put(b,8,8,fid);
}
// Capacity Plus Site Status, one segment, rest LSN 1, no activity
static void site_status(uint8_t b[96],bool pf,uint16_t mask){
  block(b,pf,DMR_CSBKO_CAP_PLUS_SITE_STATUS,DMR_FID_MOTOROLA);
  put(b,16,2,3);
  put(b,19,5,1);
  crc(b,mask);
}
// Tier III talkgroup voice grant, LCN 5 TS1, tg 1234 from 5678
static void tv_grant(uint8_t b[96],bool pf){
  block(b,pf,DMR_CSBKO_TV_GRANT,DMR_FID_STANDARD);
  put(b,16,12,5);
  put(b,28,1,0);
  put(b,32,24,1234);
  put(b,56,24,5678);
  crc(b,DMR_CRC_MASK_CSBK);
}

static int Follows;
static void follow(void *arg,struct dmr_site *s,struct dmr_follow const *f){ (void)arg; (void)s; (void)f; Follows++; }
static struct dmr_site *cap_plus(struct dmr_site_channel_config ch[2],int *handle){
  for(int i=0; i < 2; i++){
    dmr_site_channel_config_init(&ch[i]);
    ch[i].lcn = (uint16_t)(i + 1);
    ch[i].frequency_hz = 453000000u + 25000u * (uint64_t)i;
    snprintf(ch[i].channel_id,sizeof ch[i].channel_id,"%.4f",ch[i].frequency_hz * 1e-6);
  }
  struct dmr_site_config sc;
  dmr_site_config_init(&sc);
  strcpy(sc.system_name,"T");
  strcpy(sc.site_name,"1");
  sc.type = DMR_SYSTEM_CAPACITY_PLUS;
  sc.nchannels = 2;
  sc.channels = ch;
  struct dmr_site_options so;
  dmr_site_options_init(&so);
  so.warnings_to_stderr = false;
  struct dmr_site_handlers h = { .follow = follow };
  struct dmr_site *S = dmr_site_create(&sc,NULL,&so,&h);
  struct dmr_site_context c;
  memset(&c,0,sizeof c);
  strcpy(c.channel_id,ch[1].channel_id);
  c.lcn = 2;
  c.frequency_hz = ch[1].frequency_hz;
  *handle = dmr_site_attach(S,&c);
  return S;
}
static bool describes(struct dmr_csbk_message const *m,char const *what){
  char d[DMR_CSBK_DESCRIBE_MAX];
  dmr_csbk_describe(d,sizeof d,m);
  printf("     %s\n",d);
  return strstr(d,what) != NULL;
}

int main(void){
  uint8_t b[96];
  struct dmr_csbk_message m;
  struct dmr_grant g[DMR_MAX_GRANTS];

  // A single CSBK, as the site gets it
  {
    struct dmr_site_channel_config ch[2];
    int h;
    struct dmr_site *S = cap_plus(ch,&h);
    site_status(b,false,DMR_CRC_MASK_CSBK);
    dmr_csbk_parse(&m,b,1,0,1000,DMR_CRC_MASK_CSBK,false);
    Follows = 0;
    dmr_site_csbk(S,h,&m);
    check("Site Status, PF 0: parsed, and the site follows its rest channel",m.kind == DMR_CSBK_CAP_PLUS_SITE_STATUS && Follows > 0);
    dmr_site_destroy(S);
    S = cap_plus(ch,&h);
    site_status(b,true,DMR_CRC_MASK_CSBK);
    dmr_csbk_parse(&m,b,1,0,1000,DMR_CRC_MASK_CSBK,false);
    Follows = 0;
    dmr_site_csbk(S,h,&m);
    check("Site Status, PF 1: not taken as a Site Status",dmr_csbk_parsed(&m) && m.kind != DMR_CSBK_CAP_PLUS_SITE_STATUS);
    check("Site Status, PF 1: the site follows nothing",Follows == 0);
    check("Site Status, PF 1: logged as protected, with its CSBKO and FID",describes(&m,"PROTECTED") && describes(&m,"csbko=62 fid=0x10"));
    dmr_site_destroy(S);
  }
  // A grant
  tv_grant(b,false);
  dmr_csbk_parse(&m,b,1,0,1000,DMR_CRC_MASK_CSBK,false);
  check("TV_GRANT, PF 0: one grant",m.kind == DMR_CSBK_GRANT && dmr_csbk_grants(g,&m) == 1);
  tv_grant(b,true);
  dmr_csbk_parse(&m,b,1,0,1000,DMR_CRC_MASK_CSBK,false);
  check("TV_GRANT, PF 1: no grant",m.kind != DMR_CSBK_GRANT && dmr_csbk_grants(g,&m) == 0);

  // PF read only after the CRC: a bit error that sets or clears it fails the check
  tv_grant(b,false);
  b[1] ^= 1;
  dmr_csbk_parse(&m,b,1,0,1000,DMR_CRC_MASK_CSBK,false);
  check("TV_GRANT with PF set by a bit error: CRC fails, nothing parsed",!dmr_csbk_parsed(&m) && dmr_csbk_grants(g,&m) == 0);
  tv_grant(b,true);
  b[1] ^= 1;
  dmr_csbk_parse(&m,b,1,0,1000,DMR_CRC_MASK_CSBK,false);
  check("protected TV_GRANT with PF cleared by a bit error: CRC fails, nothing parsed",!dmr_csbk_parsed(&m) && dmr_csbk_grants(g,&m) == 0);

  // A learned (vendor) mask goes through the same gate
  site_status(b,true,0x1234);
  dmr_csbk_parse(&m,b,1,0,1000,0x1234,false);
  check("Site Status with a learned mask, PF 1: not taken as a Site Status",dmr_csbk_parsed(&m) && m.kind != DMR_CSBK_CAP_PLUS_SITE_STATUS);

  // Hytera XPT: bits 0-1 are a sequence number
  for(int op=DMR_CSBKO_HYTERA_XPT_SITE_STATE; op <= DMR_CSBKO_HYTERA_XPT_ADJACENT_SITES; op++){
    block(b,true,(uint8_t)op,DMR_FID_HYTERA_68);
    put(b,16,4,2);
    crc(b,DMR_CRC_MASK_CSBK);
    dmr_csbk_parse(&m,b,1,0,1000,DMR_CRC_MASK_CSBK,false);
    bool const ok = op == DMR_CSBKO_HYTERA_XPT_SITE_STATE
      ? m.kind == DMR_CSBK_HYTERA_XPT_SITE_STATE && m.u.hytera_xpt_site_state.sequence == 3
      : m.kind == DMR_CSBK_HYTERA_XPT_ADJACENT_SITES && m.u.hytera_xpt_adjacent_sites.sequence == 3;
    check(op == DMR_CSBKO_HYTERA_XPT_SITE_STATE ? "XPT site state, bits 0-1 = 3: parsed, sequence 3"
          : "XPT adjacent sites, bits 0-1 = 3: parsed, sequence 3",ok);
  }
  block(b,true,DMR_CSBKO_HYTERA_68_ALOHA,DMR_FID_HYTERA_68);
  crc(b,DMR_CRC_MASK_CSBK);
  dmr_csbk_parse(&m,b,1,0,1000,DMR_CRC_MASK_CSBK,false);
  check("another FID 0x68 CSBK, PF 1: not exempt",describes(&m,"PROTECTED"));

  // An MBC: P_CLEAR header with a CG_AP continuation
  for(int pf=0; pf < 2; pf++){
    struct dmr_mbc_assembler a;
    dmr_mbc_init(&a,DMR_MBC_MAX_BLOCK_GAP_US);
    uint8_t h[96] = {0},c[96] = {0};
    put(h,1,1,(uint32_t)pf);
    put(h,2,6,DMR_CSBKO_CLEAR);
    crc(h,DMR_CRC_MASK_MBC_HEADER);
    put(c,0,1,1);
    put(c,2,6,DMR_CSBKO_CLEAR);
    put(c,22,12,7);                 // LCN 7
    put(c,57,10,453);               // 453 MHz down
    put(c,34,10,458);               // 458 MHz up
    crc(c,DMR_CRC_MASK_NONE);
    struct dmr_mbc_event e;
    dmr_mbc_on_burst(&a,&e,DMR_DT_MBC_HEADER,h,1,0,1000,false);
    dmr_mbc_on_burst(&a,&e,DMR_DT_MBC_CONTINUATION,c,1,0,31000,false);
    if(pf == 0)
      check("MBC P_CLEAR, header PF 0: a P_CLEAR with its CG_AP",e.status == DMR_MBC_COMPLETE && e.has_message
            && e.message.kind == DMR_CSBK_CLEAR && e.message.has_absolute);
    else {
      check("MBC P_CLEAR, header PF 1: completes, but not a P_CLEAR and no CG_AP",e.status == DMR_MBC_COMPLETE && e.has_message
            && e.message.kind != DMR_CSBK_CLEAR && !e.message.has_absolute);
      check("MBC P_CLEAR, header PF 1: logged as protected",describes(&e.message,"PROTECTED"));
    }
  }
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
