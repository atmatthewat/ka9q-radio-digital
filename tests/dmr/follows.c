// What the site hands a follower (review S2, S6):
// - every channel a Capacity Plus Site Status names: the rest channel and up to 16 busy LSNs, not 8;
// - with two decoders on one repeater (two radiods, or a duplicate), the repeater is attached while
//   either is, so the follower isn't told to ask for it again when the first goes
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrsite.h"

static int Bad;
static int Follows,Rest,Max_lsn,Attached;
static void follow(void *arg,struct dmr_site *s,struct dmr_follow const *f){
  (void)arg; (void)s;
  Follows++;
  Rest += f->rest;
  Attached += f->attached;
  int const lsn = f->lcn != 0 && f->timeslot != 0 ? 2 * (f->lcn - 1) + f->timeslot : 0;
  if(lsn > Max_lsn)
    Max_lsn = lsn;
}
static void check(char const *what,bool ok){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  Bad += !ok;
}
static struct dmr_site *cap_plus(int repeaters,struct dmr_site_channel_config *ch){
  for(int i=0; i < repeaters; i++){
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
  sc.system_color_code = 0;
  sc.nchannels = repeaters;
  sc.channels = ch;
  struct dmr_site_options so;
  dmr_site_options_init(&so);
  so.warnings_to_stderr = false;
  struct dmr_site_handlers h = { .follow = follow };
  return dmr_site_create(&sc,NULL,&so,&h);
}
static void site_status(struct dmr_site *S,int handle,int busy){
  struct dmr_csbk_message m;
  memset(&m,0,sizeof m);
  m.block.slot = 1;
  m.block.crc_ok = true;
  m.kind = DMR_CSBK_CAP_PLUS_SITE_STATUS;
  m.u.cap_plus_site_status.segment = 3;
  m.u.cap_plus_site_status.rest_lsn = 1;
  m.u.cap_plus_site_status.activity_count = busy;
  for(int k=0; k < busy; k++){
    m.u.cap_plus_site_status.activity[k].lsn = (uint8_t)(k + 2);
    m.u.cap_plus_site_status.activity[k].id = (uint16_t)(k + 1);
    m.u.cap_plus_site_status.activity[k].id_known = true;
  }
  Follows = Rest = Max_lsn = Attached = 0;
  dmr_site_csbk(S,handle,&m);
}
int main(void){
  // S2
  {
    struct dmr_site_channel_config ch[8];
    struct dmr_site *S = cap_plus(8,ch);
    struct dmr_site_context c;
    memset(&c,0,sizeof c);
    strcpy(c.channel_id,ch[0].channel_id);
    c.lcn = 1;
    c.frequency_hz = ch[0].frequency_hz;
    int const h = dmr_site_attach(S,&c);
    site_status(S,h,12);
    printf("     rest + 12 busy: %d announced (%d rest), highest LSN %d\n",Follows,Rest,Max_lsn);
    check("a Site Status of the rest channel and 12 busy LSNs: all 13 announced",Follows == 13 && Rest == 1 && Max_lsn == 13);
    site_status(S,h,15);
    printf("     rest + 15 busy: %d announced (%d rest), highest LSN %d\n",Follows,Rest,Max_lsn);
    check("the rest channel and every other LSN of 8 repeaters (15 busy): all 16 announced",Follows == 16 && Rest == 1 && Max_lsn == 16);
    dmr_site_destroy(S);
  }
  // S6
  {
    struct dmr_site_channel_config ch[2];
    struct dmr_site *S = cap_plus(2,ch);
    struct dmr_site_context c1,c2;
    memset(&c1,0,sizeof c1);
    strcpy(c1.channel_id,ch[0].channel_id);
    c1.lcn = 1;
    c1.frequency_hz = ch[0].frequency_hz;
    memset(&c2,0,sizeof c2);
    strcpy(c2.channel_id,ch[1].channel_id);
    c2.lcn = 2;
    c2.frequency_hz = ch[1].frequency_hz;
    int const h1 = dmr_site_attach(S,&c1);
    int const a = dmr_site_attach(S,&c2), b = dmr_site_attach(S,&c2); // two decoders on LCN 2
    struct dmr_short_lc slc;
    memset(&slc,0,sizeof slc);
    slc.body = DMR_SLCB_CAP_PLUS_REST_CHANNEL;
    slc.u.rest.site = 1;
    slc.u.rest.rest_lsn = 3; // LCN 2 TS1
    Follows = Attached = 0;
    dmr_site_short_lc(S,h1,0,&slc);
    check("rest channel on LCN 2, both its decoders attached: announced attached",Follows == 1 && Attached == 1);
    dmr_site_detach_handle(S,a);
    Follows = Attached = 0;
    slc.u.rest.rest_lsn = 4; // a new announcement (LCN 2 TS2), not a repeat
    dmr_site_short_lc(S,h1,0,&slc);
    check("the first of LCN 2's decoders gone, the second still on it: still attached",Follows == 1 && Attached == 1);
    dmr_site_detach_handle(S,b);
    Follows = Attached = 0;
    slc.u.rest.rest_lsn = 3;
    dmr_site_short_lc(S,h1,0,&slc);
    check("both gone: not attached",Follows == 1 && Attached == 0);
    dmr_site_destroy(S);
  }
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
