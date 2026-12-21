// Two live decoders on one LCN get entries and handles of their own; a channel the configuration does
// not list gets the site's colour code setting (pinned 1), not first-seen tracking
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrsite.h"
static int Bad;
static void expect(char const *w,bool ok){ printf("%s %s\n",ok ? "ok  " : "FAIL",w); Bad += !ok; }
int main(void){
  struct dmr_site_channel_config ch; dmr_site_channel_config_init(&ch); ch.lcn = 1; ch.frequency_hz = 453425000; strcpy(ch.channel_id,"old");
  struct dmr_site_config sc; dmr_site_config_init(&sc); strcpy(sc.system_name,"T"); strcpy(sc.site_name,"1");
  sc.type = DMR_SYSTEM_TIER3; sc.system_color_code = 1; sc.nchannels = 1; sc.channels = &ch;
  struct dmr_site_options so; dmr_site_options_init(&so); so.warnings_to_stderr = false;
  struct dmr_site *s = dmr_site_create(&sc,NULL,&so,NULL);
  struct dmr_site_context a; memset(&a,0,sizeof a); strcpy(a.channel_id,"old"); a.lcn = 1; a.frequency_hz = 453425000;
  struct dmr_site_context b = a; strcpy(b.channel_id,"new");
  int const ha = dmr_site_attach(s,&a), hb = dmr_site_attach(s,&b);
  expect("second decoder on the same LCN: its own handle",ha >= 0 && hb >= 0 && ha != hb);
  expect("detach the second by handle",dmr_site_detach_handle(s,hb));
  expect("the first is still attached",!dmr_site_detach_handle(s,hb) && dmr_site_detach_handle(s,ha));
  struct dmr_site_context u; memset(&u,0,sizeof u); strcpy(u.channel_id,"unlisted"); u.frequency_hz = 460000000;
  int const hu = dmr_site_attach(s,&u);
  struct dmr_site_report r;
  dmr_site_report_get(s,&r);
  int cc = -9;
  for(int i=0;i<r.nchannels;i++) if(strcmp(r.channels[i].channel_id,"unlisted") == 0) cc = r.channels[i].expected_color_code;
  printf("     unlisted channel (handle %d): expected colour code %d\n",hu,cc);
  expect("an unlisted channel on a system pinned to CC1 expects CC1",cc == 1);
  dmr_site_report_free(&r);
  dmr_site_destroy(s);
  printf("%d failures\n",Bad); return Bad != 0;
}
