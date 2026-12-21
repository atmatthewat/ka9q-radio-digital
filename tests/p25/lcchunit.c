// lcchunit: test (a). LCCH MAC structures, laid out from sdrtrunk's structure classes (field
// offsets in the comments; cross-checked against OP25 tk_p25.py where it reads the opcode), are
// put in LCCH MAC_SIGNAL PDUs, parsed by p25_mac_decode(), turned into the messages the trunking
// logic takes by p25_mac_trunk_msgs() (what p25d's mac_to_trunk() feeds p25_trunk_lcch()), and
// checked field by field; then fed to p25_trunk_lcch() and the trunking logic's events checked.
// Test tool only.
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include "p25p2mac.h"
#include "p25trunk.h"
#include "p25p1.h"

static int Pass,Fail;
static char Case[64];
static void check(int ok,char const *fmt,...){
  va_list ap; va_start(ap,fmt);
  if(ok) Pass++;
  else {
    Fail++;
    printf("FAIL %s: ",Case); vprintf(fmt,ap); printf("\n");
  }
  va_end(ap);
}
#define EQ(a,b) check((long long)(a) == (long long)(b),"%s = %lld, want %lld",#a,(long long)(a),(long long)(b))

// A PDU: 180 bits, MAC_SIGNAL, structures from bit 8, color code at 152
struct pdu { uint8_t o[23]; int at; };
static void put(struct pdu *p,int bit,uint64_t v,int n){
  for(int i=0;i<n;i++){
    int const b = bit + i;
    if((v >> (n - 1 - i)) & 1) p->o[b >> 3] |= 0x80 >> (b & 7);
    else p->o[b >> 3] &= ~(0x80 >> (b & 7));
  }
}
static void begin(struct pdu *p){ memset(p,0,sizeof *p); p->at = 8; put(p,152,0x443,12); }
static void f(struct pdu *p,int off,uint64_t v,int n){ put(p,p->at + off,v,n); }
static void next(struct pdu *p,int octets){ p->at += 8 * octets; }
static int chan(int iden,int num){ return iden << 12 | num; }

static struct p25_mac_pdu Pdu;
static struct p25_msg M[3];
static int Nm;
// Parse; the structure 'index' to messages
static void parse(struct pdu *p,int index){
  int const n = p25_mac_decode(&Pdu,P25_MAC_LCCH,p->o,180);
  check(n > index,"parsed %d structures",n);
  EQ(Pdu.lcch_nac,0x443);
  Nm = n > index ? p25_mac_trunk_msgs(&Pdu.s[index],M) : 0;
  for(int i=0;i<Nm;i++)
    EQ(M[i].family,P25_FAMILY_MAC);
}

// Trunking events
static struct p25_trunk_event Ev[64];
static int Nev;
static void handler(void *arg,struct p25_trunk_event const *e){ (void)arg; if(Nev < 64) Ev[Nev++] = *e; }
static struct p25_trunk_event const *find_ev(enum p25_trunk_event_type type,uint32_t flags){
  for(int i=0;i<Nev;i++) if(Ev[i].type == type && (Ev[i].flags & flags) == flags) return &Ev[i];
  return NULL;
}
static struct p25_trunk *T;
static int64_t Now = 1000000000;
static void feed(void){
  Nev = 0;
  for(int i=0;i<Nm;i++) p25_trunk_lcch(T,&M[i],0x443,Now += 1000000);
}

int main(void){
  struct p25_trunk_config cfg = { .follow_encrypted = true, .follow_data = false };
  T = create_p25_trunk(&cfg,handler,NULL);
  struct pdu p;

  // ---- Band plan first: identifier updates
  strcpy(Case,"0x7d IDEN_UP");          // TSBK 0x3d less 8: iden 8-11, bw 12-20, offset 21-29, spacing 30-39, base 40-71
  begin(&p); f(&p,0,0x7d,8); f(&p,8,1,4); f(&p,12,12500/125,9); f(&p,21,0x000 | (45 * 4),9); f(&p,30,12500/125,10); f(&p,40,769006250/5,32); next(&p,9);
  parse(&p,0); EQ(Nm,1); EQ(M[0].kind,P25_IDEN_UP); EQ(M[0].iden,1); EQ(M[0].base_hz,769006250); EQ(M[0].spacing_hz,12500);
  EQ(M[0].bw_hz,12500); EQ(M[0].tx_offset_hz,-45000000);
  feed();
  check(find_ev(P25_TRUNK_CONTROL,0) != NULL && !(find_ev(P25_TRUNK_CONTROL,0)->flags & P25_TRUNK_F_LOST),"an LCCH structure is control channel activity: CONTROL acquired");
  EQ(p25_trunk_site(T)->control_up,1);
  EQ(p25_trunk_bandplan(T)->band[1].valid,1); EQ(p25_trunk_bandplan(T)->band[1].base_hz,769006250);

  strcpy(Case,"0x73 IDEN_UP_TDMA");     // FrequencyBandUpdateTDMAAbbreviated: iden 8, type 12, offset sign 16 + 13, spacing 30, base 40
  begin(&p); f(&p,0,0x73,8); f(&p,8,3,4); f(&p,12,3,4); f(&p,16,1,1); f(&p,17,30000000/12500,13); f(&p,30,12500/125,10); f(&p,40,762006250/5,32); next(&p,9);
  parse(&p,0); EQ(Nm,1); EQ(M[0].kind,P25_IDEN_UP_TDMA); EQ(M[0].iden,3); EQ(M[0].iden_tdma,1); EQ(M[0].iden_slots,2);
  EQ(M[0].base_hz,762006250); EQ(M[0].spacing_hz,12500); EQ(M[0].tx_offset_hz,30000000);
  feed();
  EQ(p25_trunk_bandplan(T)->band[3].tdma,1); EQ(p25_trunk_bandplan(T)->band[3].slots,2);
  check(find_ev(P25_TRUNK_CONTROL,0) == NULL,"CONTROL acquired reported once only");

  strcpy(Case,"0xf3 IDEN_UP_TDMA explicit"); // FrequencyBandUpdateTDMAExtended: the abbreviated fields from 16, WACN 80, system 100
  begin(&p); f(&p,0,0xf3,8); f(&p,16,4,4); f(&p,20,3,4); f(&p,24,0,1); f(&p,25,10,13); f(&p,38,12500/125,10); f(&p,48,851006250/5,32);
  f(&p,80,0xbee00,20); f(&p,100,0x445,12); next(&p,14);
  parse(&p,0); EQ(Nm,1); EQ(M[0].kind,P25_IDEN_UP_TDMA); EQ(M[0].iden,4); EQ(M[0].base_hz,851006250); EQ(M[0].tx_offset_hz,-125000);
  EQ(M[0].wacn,0xbee00); EQ(M[0].sysid,0x445);
  feed(); EQ(p25_trunk_bandplan(T)->band[4].valid,1);

  strcpy(Case,"0x74 IDEN_UP_VU");       // FrequencyBandUpdateVUHF: iden 8, bw code 12, offset sign 16 + 13, spacing 30, base 40
  begin(&p); f(&p,0,0x74,8); f(&p,8,5,4); f(&p,12,5,4); f(&p,16,1,1); f(&p,17,600000/6250,13); f(&p,30,6250/125,10); f(&p,40,150000000/5,32); next(&p,9);
  parse(&p,0); EQ(Nm,1); EQ(M[0].kind,P25_IDEN_UP_VU); EQ(M[0].iden,5); EQ(M[0].base_hz,150000000); EQ(M[0].spacing_hz,6250); EQ(M[0].tx_offset_hz,600000);
  feed(); EQ(p25_trunk_bandplan(T)->band[5].valid,1);

  // ---- Site
  strcpy(Case,"0x7a RFSS_STS_BCST");    // RfssStatusBroadcastImplicit: LRA 8, flags 16, system 20, RFSS 32, site 40, channel 48, class 64
  begin(&p); f(&p,0,0x7a,8); f(&p,8,0x12,8); f(&p,16,1,4); f(&p,20,0x445,12); f(&p,32,1,8); f(&p,40,2,8); f(&p,48,chan(3,1360),16); f(&p,64,0x70,8); next(&p,9);
  parse(&p,0); EQ(M[0].kind,P25_RFSS_STS_BCST); EQ(M[0].sysid,0x445); EQ(M[0].rfss,1); EQ(M[0].site,2); EQ(M[0].ch.iden,3); EQ(M[0].ch.num,1360); EQ(M[0].lra,0x12);
  feed();
  { struct p25_trunk_event const *e = find_ev(P25_TRUNK_SITE,0);
    check(e != NULL && e->sysid == 0x445 && e->rfss == 1 && e->site == 2 && e->freq_hz == 770506250,"SITE event: system 445 RFSS 1 site 2 control 770.50625 MHz"); }
  EQ(p25_trunk_site(T)->control_hz,770506250);

  strcpy(Case,"0xfa RFSS_STS_BCST explicit"); // RfssStatusBroadcastExplicit: as implicit, transmit 48, receive 64, class 80
  begin(&p); f(&p,0,0xfa,8); f(&p,16,1,4); f(&p,20,0x445,12); f(&p,32,1,8); f(&p,40,3,8); f(&p,48,chan(3,1370),16); f(&p,64,chan(3,1370),16); f(&p,80,0x70,8); next(&p,11);
  parse(&p,0); EQ(M[0].kind,P25_RFSS_STS_BCST_EXP); EQ(M[0].sysid,0x445); EQ(M[0].site,3); EQ(M[0].ch.num,1370); EQ(M[0].ch_b.num,1370);
  feed();
  check(find_ev(P25_TRUNK_SITE,0) != NULL && p25_trunk_site(T)->site == 3,"the explicit RFSS status is acted on (site 3)");

  strcpy(Case,"0x7b NET_STS_BCST");     // NetworkStatusBroadcastImplicit: LRA 8, WACN 16, system 36, channel 48, class 64, color code 76
  begin(&p); f(&p,0,0x7b,8); f(&p,16,0xbee00,20); f(&p,36,0x445,12); f(&p,48,chan(3,1360),16); f(&p,64,0x70,8); f(&p,76,0x443,12); next(&p,11);
  parse(&p,0); EQ(M[0].kind,P25_NET_STS_BCST); EQ(M[0].wacn,0xbee00); EQ(M[0].sysid,0x445); EQ(Pdu.s[0].nac,0x443); EQ(Pdu.s[0].has_nac,1);
  feed();
  { struct p25_trunk_event const *e = find_ev(P25_TRUNK_SITE,P25_TRUNK_F_NETWORK);
    check(e != NULL && e->wacn == 0xbee00 && e->sysid == 0x445,"SITE NETWORK event: WACN BEE00 system 445"); }
  EQ(p25_trunk_site(T)->network_known,1);

  strcpy(Case,"0xfb NET_STS_BCST explicit"); // NetworkStatusBroadcastExplicit: WACN 16, system 36, transmit 48, receive 64, class 80, color code 92
  begin(&p); f(&p,0,0xfb,8); f(&p,16,0xbee01,20); f(&p,36,0x446,12); f(&p,48,chan(3,1360),16); f(&p,64,chan(3,1360),16); f(&p,80,0x70,8); f(&p,92,0x443,12); next(&p,13);
  parse(&p,0); EQ(M[0].kind,P25_NET_STS_BCST_EXP); EQ(M[0].wacn,0xbee01); EQ(M[0].sysid,0x446); EQ(Pdu.s[0].nac,0x443);
  feed();
  check(p25_trunk_site(T)->wacn == 0xbee01 && p25_trunk_site(T)->net_sysid == 0x446,"the explicit network status is acted on");
  // back to the scene's network for what follows
  begin(&p); f(&p,0,0x7b,8); f(&p,16,0xbee00,20); f(&p,36,0x445,12); f(&p,48,chan(3,1360),16); next(&p,11); parse(&p,0); feed();

  strcpy(Case,"0x7c ADJ_STS_BCST");     // AdjacentStatusBroadcastImplicit: LRA 8, flags 16, system 20, RFSS 32, site 40, channel 48, class 64
  begin(&p); f(&p,0,0x7c,8); f(&p,16,0x2,4); f(&p,20,0x445,12); f(&p,32,1,8); f(&p,40,7,8); f(&p,48,chan(1,100),16); f(&p,64,0x70,8); next(&p,9);
  parse(&p,0); EQ(M[0].kind,P25_ADJ_STS_BCST); EQ(M[0].site,7); EQ(M[0].ch.num,100); EQ(M[0].site_flags,2);
  feed();
  { struct p25_trunk_event const *e = find_ev(P25_TRUNK_SITE,P25_TRUNK_F_ADJACENT);
    check(e != NULL && e->site == 7 && e->freq_hz == 770256250,"SITE ADJACENT event: site 7 on 770.25625 MHz"); }

  strcpy(Case,"0xfc ADJ_STS_BCST explicit"); // AdjacentStatusBroadcastExplicit: as implicit, transmit 48, receive 64, class 80
  begin(&p); f(&p,0,0xfc,8); f(&p,20,0x445,12); f(&p,32,1,8); f(&p,40,8,8); f(&p,48,chan(1,101),16); f(&p,64,chan(1,101),16); f(&p,80,0x70,8); next(&p,11);
  parse(&p,0); EQ(M[0].kind,P25_ADJ_STS_BCST_EXP); EQ(M[0].site,8); EQ(M[0].ch.num,101);
  feed(); check(find_ev(P25_TRUNK_SITE,P25_TRUNK_F_ADJACENT) != NULL,"explicit adjacent status acted on");

  strcpy(Case,"0xfe ADJ_STS_BCST extended explicit"); // TIA-102.BBAD-A Figure 55: length octet, LRA 16, system 28, RFSS 40, site 48, channels 56/72, class 88, WACN 96 (as sdrtrunk; OP25's layout is 8 bits earlier)
  begin(&p); f(&p,0,0xfe,8); f(&p,8,15,8); f(&p,28,0x446,12); f(&p,40,2,8); f(&p,48,9,8); f(&p,56,chan(1,102),16); f(&p,72,chan(1,102),16); f(&p,96,0xbee01,20); next(&p,15);
  parse(&p,0); EQ(M[0].kind,P25_ADJ_STS_BCST_EXP); EQ(M[0].sysid,0x446); EQ(M[0].site,9); EQ(M[0].wacn,0xbee01);
  feed(); check(find_ev(P25_TRUNK_SITE,P25_TRUNK_F_ADJACENT) != NULL,"extended adjacent status acted on");

  strcpy(Case,"0x79 SCCB");             // SecondaryControlChannelBroadcastImplicit: RFSS 8, site 16, channel 24, class 40, channel 48, class 64
  begin(&p); f(&p,0,0x79,8); f(&p,8,1,8); f(&p,16,2,8); f(&p,24,chan(3,1362),16); f(&p,40,0x70,8); f(&p,48,chan(3,1364),16); f(&p,64,0x70,8); next(&p,9);
  parse(&p,0); EQ(M[0].kind,P25_SCCB); EQ(M[0].ch.num,1362); EQ(M[0].ch_b.num,1364);
  feed();
  { int n = 0; for(int i=0;i<Nev;i++) n += Ev[i].type == P25_TRUNK_CONTROL && (Ev[i].flags & P25_TRUNK_F_SECONDARY);
    EQ(n,2); }

  strcpy(Case,"0xe9 SCCB explicit");    // SecondaryControlChannelBroadcastExplicit: RFSS 8, site 16, transmit 24, receive 40, class 56
  begin(&p); f(&p,0,0xe9,8); f(&p,8,1,8); f(&p,16,2,8); f(&p,24,chan(3,1366),16); f(&p,40,chan(3,1366),16); f(&p,56,0x70,8); next(&p,8);
  parse(&p,0); EQ(M[0].kind,P25_SCCB_EXP); EQ(M[0].ch.num,1366);
  feed(); check(find_ev(P25_TRUNK_CONTROL,P25_TRUNK_F_SECONDARY) != NULL && find_ev(P25_TRUNK_CONTROL,P25_TRUNK_F_SECONDARY)->freq_hz == 770543750,"secondary control channel 770.54375 MHz");

  // ---- Grants
  struct p25_trunk_event const *e;
  strcpy(Case,"0x40 GRP_V_CH_GRANT");   // GroupVoiceChannelGrantImplicit: SO 8, band/channel 16, group 32, source 48
  begin(&p); f(&p,0,0x40,8); f(&p,8,0x04,8); f(&p,16,chan(3,1361),16); f(&p,32,3001,16); f(&p,48,3001001,24); next(&p,9);
  parse(&p,0); EQ(M[0].kind,P25_GRP_V_CH_GRANT); EQ(M[0].svc,0x04); EQ(M[0].ch.iden,3); EQ(M[0].ch.num,1361); EQ(M[0].group,3001); EQ(M[0].src,3001001);
  feed();
  e = find_ev(P25_TRUNK_CALL_START,0);
  check(e != NULL,"CALL_START");
  if(e){ EQ(e->call_type,P25_TRUNK_GROUP); EQ(e->talkgroup,3001); EQ(e->source,3001001); EQ(e->freq_hz,770506250); EQ(e->slot,1);
    check((e->flags & (P25_TRUNK_F_FOLLOW | P25_TRUNK_F_TDMA)) == (P25_TRUNK_F_FOLLOW | P25_TRUNK_F_TDMA) && !(e->flags & P25_TRUNK_F_ENCRYPTED),"followed, TDMA, clear"); }

  strcpy(Case,"0xc0 GRP_V_CH_GRANT explicit"); // GroupVoiceChannelGrantExplicit: SO 8, transmit 16, receive 32, group 48, source 64
  begin(&p); f(&p,0,0xc0,8); f(&p,8,0x40,8); f(&p,16,chan(3,1264),16); f(&p,32,chan(3,1264),16); f(&p,48,3002,16); f(&p,64,3002002,24); next(&p,11);
  parse(&p,0); EQ(M[0].kind,P25_GRP_V_CH_GRANT); EQ(M[0].svc,0x40); EQ(M[0].ch.num,1264); EQ(M[0].ch_b.num,1264); EQ(M[0].group,3002); EQ(M[0].src,3002002);
  feed();
  e = find_ev(P25_TRUNK_CALL_START,0);
  check(e != NULL && e->talkgroup == 3002 && e->freq_hz == 769906250 && e->slot == 0 && (e->flags & P25_TRUNK_F_ENCRYPTED),"CALL_START tg 3002 769.90625 slot 0, encrypted by its service options");

  strcpy(Case,"0x42 GRP_V_CH_GRANT_UPDT"); // GroupVoiceChannelGrantUpdateImplicit: channel 8, group 24, channel 40, group 56
  begin(&p); f(&p,0,0x42,8); f(&p,8,chan(3,1361),16); f(&p,24,3001,16); f(&p,40,chan(3,1265),16); f(&p,56,3003,16); next(&p,9);
  parse(&p,0); EQ(M[0].kind,P25_GRP_V_CH_GRANT_UPDT); EQ(M[0].ch.num,1361); EQ(M[0].group,3001); EQ(M[0].ch_b.num,1265); EQ(M[0].group_b,3003); EQ(M[0].has_b,1);
  feed();
  check(find_ev(P25_TRUNK_CALL_UPDATE,P25_TRUNK_F_GRANT) != NULL,"the update refreshes the call on 3-1361");
  e = find_ev(P25_TRUNK_CALL_START,0);
  check(e != NULL && e->talkgroup == 3003 && e->slot == 1 && e->freq_hz == 769906250,"the second update starts tg 3003 on 3-1265");

  strcpy(Case,"0xc3 GRP_V_CH_GRANT_UPDT explicit"); // GroupVoiceChannelGrantUpdateExplicit: SO 8, transmit 16, receive 32, group 48
  begin(&p); f(&p,0,0xc3,8); f(&p,8,0x00,8); f(&p,16,chan(4,10),16); f(&p,32,chan(4,10),16); f(&p,48,3004,16); next(&p,8);
  parse(&p,0); EQ(M[0].kind,P25_GRP_V_CH_GRANT_UPDT_EXP); EQ(M[0].ch.iden,4); EQ(M[0].ch.num,10); EQ(M[0].group,3004); EQ(M[0].svc,0);
  feed();
  e = find_ev(P25_TRUNK_CALL_START,0);
  check(e != NULL && e->talkgroup == 3004 && e->freq_hz == 851068750 && e->slot == 0,"CALL_START tg 3004 on 851.06875 slot 0");

  strcpy(Case,"0x05 GRP_V_CH_GRANT_UPDT_MULT"); // GroupVoiceChannelGrantUpdateMultipleImplicit: (SO, channel, group) x3 at 8, 48, 88
  begin(&p); f(&p,0,0x05,8);
  f(&p,8,0x00,8); f(&p,16,chan(3,1361),16); f(&p,32,3001,16);
  f(&p,48,0x40,8); f(&p,56,chan(4,12),16); f(&p,72,3005,16);
  f(&p,88,0x00,8); f(&p,96,chan(4,13),16); f(&p,112,3006,16); next(&p,16);
  parse(&p,0); EQ(Nm,3);
  EQ(M[0].kind,P25_GRP_V_CH_GRANT_UPDT); EQ(M[0].group,3001); EQ(M[0].ch.num,1361); EQ(M[0].opcode,0x05);
  EQ(M[1].group,3005); EQ(M[1].ch.num,12); EQ(M[1].svc,0x40); EQ(M[2].group,3006); EQ(M[2].ch.num,13); EQ(M[2].has_b,0);
  feed();
  { int n = 0; for(int i=0;i<Nev;i++) n += Ev[i].type == P25_TRUNK_CALL_START; EQ(n,2); }

  strcpy(Case,"0x25 GRP_V_CH_GRANT_UPDT_MULT explicit"); // GroupVoiceChannelGrantUpdateMultipleExplicit: (SO, transmit, receive, group) x2 at 8, 64
  begin(&p); f(&p,0,0x25,8);
  f(&p,8,0x00,8); f(&p,16,chan(4,14),16); f(&p,32,chan(4,14),16); f(&p,48,3007,16);
  f(&p,64,0x00,8); f(&p,72,chan(4,15),16); f(&p,88,chan(4,15),16); f(&p,104,3008,16); next(&p,15);
  parse(&p,0); EQ(Nm,2); EQ(M[0].kind,P25_GRP_V_CH_GRANT_UPDT_EXP); EQ(M[0].group,3007); EQ(M[0].ch.num,14); EQ(M[0].ch_b.num,14); EQ(M[0].has_b,1);
  EQ(M[1].group,3008); EQ(M[1].ch.num,15);
  feed();
  { int n = 0; for(int i=0;i<Nev;i++) n += Ev[i].type == P25_TRUNK_CALL_START; EQ(n,2); }

  strcpy(Case,"0x44 UU_V_CH_GRANT");    // UnitToUnitVoiceServiceChannelGrantAbbreviated: channel 8, target 24, source 48
  begin(&p); f(&p,0,0x44,8); f(&p,8,chan(4,16),16); f(&p,24,700001,24); f(&p,48,700002,24); next(&p,9);
  parse(&p,0); EQ(M[0].kind,P25_UU_V_CH_GRANT); EQ(M[0].ch.num,16); EQ(M[0].tgt,700001); EQ(M[0].src,700002);
  feed();
  e = find_ev(P25_TRUNK_CALL_START,0);
  check(e != NULL && e->call_type == P25_TRUNK_UNIT && e->target == 700001 && e->source == 700002,"CALL_START unit 700002 to 700001");

  strcpy(Case,"0x46 UU_V_CH_GRANT_UPDT"); // UnitToUnitVoiceChannelGrantUpdateAbbreviated: channel 8, target 24, source 48
  begin(&p); f(&p,0,0x46,8); f(&p,8,chan(4,16),16); f(&p,24,700001,24); f(&p,48,700002,24); next(&p,9);
  parse(&p,0); EQ(M[0].kind,P25_UU_V_CH_GRANT_UPDT); EQ(M[0].tgt,700001); EQ(M[0].src,700002);
  feed(); check(find_ev(P25_TRUNK_CALL_UPDATE,P25_TRUNK_F_GRANT) != NULL,"the update refreshes the unit call");

  strcpy(Case,"0xc4 UU_V_CH_GRANT extended VCH"); // UnitToUnitVoiceServiceChannelGrantExtendedVCH: transmit 8, receive 24, SUID 40 (WACN, system, unit 72), target 96
  begin(&p); f(&p,0,0xc4,8); f(&p,8,chan(4,18),16); f(&p,24,chan(4,18),16); f(&p,40,0xbee00,20); f(&p,60,0x445,12); f(&p,72,700004,24); f(&p,96,700003,24); next(&p,15);
  parse(&p,0); EQ(M[0].kind,P25_UU_V_CH_GRANT); EQ(M[0].ch.num,18); EQ(M[0].src,700004); EQ(M[0].tgt,700003); EQ(M[0].wacn,0xbee00);
  feed(); e = find_ev(P25_TRUNK_CALL_START,0);
  check(e != NULL && e->target == 700003 && e->source == 700004,"CALL_START unit 700004 to 700003");

  strcpy(Case,"0xc6 UU_V_CH_GRANT_UPDT extended VCH");
  begin(&p); f(&p,0,0xc6,8); f(&p,8,chan(4,18),16); f(&p,24,chan(4,18),16); f(&p,72,700004,24); f(&p,96,700003,24); next(&p,15);
  parse(&p,0); EQ(M[0].kind,P25_UU_V_CH_GRANT_UPDT); EQ(M[0].tgt,700003);
  feed(); check(find_ev(P25_TRUNK_CALL_UPDATE,P25_TRUNK_F_GRANT) != NULL,"refreshes");

  strcpy(Case,"0x48 TELE_INT_CH_GRANT"); // TelephoneInterconnectVoiceChannelGrantImplicit: SO 8, channel 24, timer 40, target 56
  begin(&p); f(&p,0,0x48,8); f(&p,8,0x00,8); f(&p,24,chan(4,20),16); f(&p,40,300,16); f(&p,56,700005,24); next(&p,10);
  parse(&p,0); EQ(M[0].kind,P25_TELE_INT_CH_GRANT); EQ(M[0].ch.num,20); EQ(M[0].timer,300); EQ(M[0].tgt,700005);
  feed(); e = find_ev(P25_TRUNK_CALL_START,0);
  check(e != NULL && e->call_type == P25_TRUNK_TELEPHONE && e->target == 700005,"CALL_START telephone 700005");

  strcpy(Case,"0x49 TELE_INT_CH_GRANT_UPDT");
  begin(&p); f(&p,0,0x49,8); f(&p,24,chan(4,20),16); f(&p,56,700005,24); next(&p,10);
  parse(&p,0); EQ(M[0].kind,P25_TELE_INT_CH_GRANT_UPDT); EQ(M[0].tgt,700005);
  feed(); check(find_ev(P25_TRUNK_CALL_UPDATE,P25_TRUNK_F_GRANT) != NULL,"refreshes");

  strcpy(Case,"0xc8 TELE_INT_CH_GRANT explicit"); // TelephoneInterconnectVoiceChannelGrantExplicit: SO 8, transmit 24, receive 40, timer 56, target 72
  begin(&p); f(&p,0,0xc8,8); f(&p,24,chan(4,22),16); f(&p,40,chan(4,22),16); f(&p,56,200,16); f(&p,72,700006,24); next(&p,12);
  parse(&p,0); EQ(M[0].kind,P25_TELE_INT_CH_GRANT); EQ(M[0].ch.num,22); EQ(M[0].timer,200); EQ(M[0].tgt,700006);
  feed(); check(find_ev(P25_TRUNK_CALL_START,0) != NULL,"CALL_START telephone 700006");

  strcpy(Case,"0xc9 TELE_INT_CH_GRANT_UPDT explicit");
  begin(&p); f(&p,0,0xc9,8); f(&p,24,chan(4,22),16); f(&p,40,chan(4,22),16); f(&p,72,700006,24); next(&p,12);
  parse(&p,0); EQ(M[0].kind,P25_TELE_INT_CH_GRANT_UPDT);
  feed(); check(find_ev(P25_TRUNK_CALL_UPDATE,P25_TRUNK_F_GRANT) != NULL,"refreshes");

  strcpy(Case,"0x54 SN_DATA_CH_GRANT"); // SNDCPDataChannelGrant: transmit 16, receive 32, target 48
  begin(&p); f(&p,0,0x54,8); f(&p,16,chan(4,24),16); f(&p,32,chan(4,24),16); f(&p,48,700007,24); next(&p,9);
  parse(&p,0); EQ(M[0].kind,P25_SN_DATA_CH_GRANT); EQ(M[0].ch.num,24); EQ(M[0].tgt,700007);
  feed(); check(find_ev(P25_TRUNK_OTHER,0) != NULL && find_ev(P25_TRUNK_CALL_START,0) == NULL,"a data grant is logged, never a voice call");

  // ---- Patches (Motorola, L3Harris)
  strcpy(Case,"Motorola 0x81 GRG_ADD"); // MotorolaGroupRegroupAdd: MFID 8, length 18, supergroup 24, talkgroups from 40
  for(int k=0;k<2;k++){
    begin(&p); f(&p,0,0x81,8); f(&p,8,0x90,8); f(&p,18,9,6); f(&p,24,65000,16); f(&p,40,3010,16); f(&p,56,3011,16); next(&p,9);
    parse(&p,0); EQ(M[0].kind,P25_MOT_GRG_ADD); EQ(M[0].group,65000); EQ(M[0].nmembers,2); EQ(M[0].members[0],3010); EQ(M[0].members[1],3011);
    feed();
  }
  check(find_ev(P25_TRUNK_PATCH,P25_TRUNK_F_JOIN) != NULL,"members join on the second add");

  strcpy(Case,"Motorola 0xa3 GRG_CH_GRANT"); // MotorolaGroupRegroupChannelGrantImplicit: SO 24, channel 32, supergroup 48, source 64
  begin(&p); f(&p,0,0xa3,8); f(&p,8,0x90,8); f(&p,18,11,6); f(&p,24,0,8); f(&p,32,chan(4,26),16); f(&p,48,65000,16); f(&p,64,700008,24); next(&p,11);
  parse(&p,0); EQ(M[0].kind,P25_MOT_GRG_CH_GRANT); EQ(M[0].mfid,0x90); EQ(M[0].ch.num,26); EQ(M[0].group,65000); EQ(M[0].src,700008);
  feed(); e = find_ev(P25_TRUNK_CALL_START,0);
  check(e != NULL && e->talkgroup == 65000 && (e->flags & P25_TRUNK_F_PATCHED) && e->nmembers == 3,"CALL_START on supergroup 65000, patched, three talkgroups");

  strcpy(Case,"Motorola 0xa4 GRG_CH_GRANT explicit"); // MotorolaGroupRegroupChannelGrantExplicit: SO 24, transmit 32, receive 48, supergroup 64, source 80
  begin(&p); f(&p,0,0xa4,8); f(&p,8,0x90,8); f(&p,18,13,6); f(&p,32,chan(4,28),16); f(&p,48,chan(4,28),16); f(&p,64,65000,16); f(&p,80,700009,24); next(&p,13);
  parse(&p,0); EQ(M[0].kind,P25_MOT_GRG_CH_GRANT); EQ(M[0].ch.num,28); EQ(M[0].group,65000); EQ(M[0].src,700009);
  feed(); check(find_ev(P25_TRUNK_CALL_START,0) != NULL,"CALL_START");

  strcpy(Case,"Motorola 0xa5 GRG_CH_UPDT"); // MotorolaGroupRegroupChannelGrantUpdate: channel 24, supergroup 40, channel 56, supergroup 72
  begin(&p); f(&p,0,0xa5,8); f(&p,8,0x90,8); f(&p,18,11,6); f(&p,24,chan(4,28),16); f(&p,40,65000,16); f(&p,56,chan(4,30),16); f(&p,72,65001,16); next(&p,11);
  parse(&p,0); EQ(M[0].kind,P25_MOT_GRG_CH_UPDT); EQ(M[0].ch.num,28); EQ(M[0].group,65000); EQ(M[0].ch_b.num,30); EQ(M[0].group_b,65001);
  feed(); check(find_ev(P25_TRUNK_CALL_START,0) != NULL && find_ev(P25_TRUNK_CALL_START,0)->talkgroup == 65001,"the second entry starts supergroup 65001");

  strcpy(Case,"Motorola 0x89 GRG_DEL");
  begin(&p); f(&p,0,0x89,8); f(&p,8,0x90,8); f(&p,18,7,6); f(&p,24,65000,16); f(&p,40,3011,16); next(&p,7);
  parse(&p,0); EQ(M[0].kind,P25_MOT_GRG_DEL); EQ(M[0].group,65000); EQ(M[0].members[0],3011);
  feed(); check(find_ev(P25_TRUNK_PATCH,P25_TRUNK_F_LEAVE) != NULL,"3011 leaves");

  strcpy(Case,"L3Harris 0xb0 GRG_EXENC_CMD"); // the TSBK (MFID A4 opcode 0x30) after the vendor octets: options 24, supergroup 32, key 48, algorithm 64, talkgroup 72
  for(int k=0;k<2;k++){
    begin(&p); f(&p,0,0xb0,8); f(&p,8,0xa4,8); f(&p,18,11,6); f(&p,24,0x60 | 3,8); f(&p,32,64000,16); f(&p,48,0x1234,16); f(&p,64,0x84,8); f(&p,72,3020,16); next(&p,11);
    parse(&p,0); EQ(M[0].kind,P25_HARRIS_GRG_EXENC_CMD); EQ(M[0].group,64000); EQ(M[0].group_b,3020); EQ(M[0].regroup_opts,0x63);
    feed();
  }
  check(find_ev(P25_TRUNK_PATCH,P25_TRUNK_F_JOIN) != NULL,"3020 joins L3Harris regroup 64000");

  // ---- Not control channel activity on a voice channel, and the control timeslot
  strcpy(Case,"voice channel MAC");
  delete_p25_trunk(T);
  T = create_p25_trunk(&cfg,handler,NULL);
  begin(&p); f(&p,0,0x7b,8); f(&p,16,0xbee00,20); f(&p,36,0x445,12); next(&p,11);
  Pdu.chan = P25_MAC_SACCH;
  parse(&p,0); Nev = 0;
  p25_trunk_control(T,&M[0],0x443,Now += 1000000);
  check(find_ev(P25_TRUNK_CONTROL,0) == NULL && !p25_trunk_site(T)->control_up,"a MAC network status by p25_trunk_control() is not control activity");
  EQ(p25_trunk_site(T)->network_known,1);

  strcpy(Case,"control timeslot");
  // Band plan, control up on 770.50625 slot 0; voice on slot 1 is traffic, voice on slot 0 means control moved
  begin(&p); f(&p,0,0x73,8); f(&p,8,3,4); f(&p,12,3,4); f(&p,16,1,1); f(&p,17,2400,13); f(&p,30,100,10); f(&p,40,762006250/5,32); next(&p,9);
  parse(&p,0); feed();
  p25_trunk_set_control(T,770506250,0);
  p25_trunk_set_control_slot(T,0);
  begin(&p); f(&p,0,0x40,8); f(&p,16,chan(3,1361),16); f(&p,32,3001,16); f(&p,48,3001001,24); next(&p,9);
  parse(&p,0); feed();
  struct p25_msg lc; memset(&lc,0,sizeof lc);
  lc.family = P25_FAMILY_LC; lc.kind = P25_LC_GRP_V_CH_USR; lc.group = 3001; lc.src = 3001001;
  Nev = 0;
  p25_trunk_voice_msg(T,770506250,1,&lc,Now += 1000000);
  p25_trunk_voice_unit(T,770506250,1,P25_DUID_LDU1,Now);
  check(find_ev(P25_TRUNK_CONTROL,P25_TRUNK_F_LOST) == NULL && p25_trunk_site(T)->control_up,"voice on the control carrier's other slot: control not lost");
  EQ(p25_trunk_label(T)->call_id != 0,1);
  Nev = 0;
  p25_trunk_voice_msg(T,770506250,0,&lc,Now += 1000000);
  p25_trunk_voice_unit(T,770506250,0,P25_DUID_LDU1,Now);
  check(find_ev(P25_TRUNK_CONTROL,P25_TRUNK_F_LOST) != NULL,"voice on the control timeslot itself: control lost (it has moved)");
  p25_trunk_set_control_slot(T,-1);
  begin(&p); f(&p,0,0x7b,8); next(&p,11); parse(&p,0); feed(); // control back
  Nev = 0;
  p25_trunk_voice_msg(T,770506250,1,&lc,Now += 1000000);
  p25_trunk_voice_unit(T,770506250,1,P25_DUID_LDU1,Now);
  check(find_ev(P25_TRUNK_CONTROL,P25_TRUNK_F_LOST) != NULL,"with no control slot set (-1) any voice on the carrier means control moved, as before");

  delete_p25_trunk(T);
  printf("%s lcchunit: %d field and event checks passed, %d failed\n",Fail ? "FAIL" : "PASS",Pass,Fail);
  return Fail != 0;
}
