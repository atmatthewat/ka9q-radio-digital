// The 2026-12-05 read-across from other decoders, message layer: Motorola private-call LCs and FLCO 0x20 and 0x23,
// the Motorola P_HEAD's encryption nibble, the Connect Plus call type, Tier III channel numbers 0 and
// 4095 and the CG_AP range, protected talker alias LCs, and the MI's per-superframe step with the
// hidden IV on GopherTrunk's on-air vector (Apache-2.0; issue 1187, capture by mrscanner2008:
// internal/radio/dmr/voice/testdata/ep_issue1187_ptt1.json)
// -DOLD: built against the revision before (names it lacks are worked around; its answers fail)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrmsg.h"
#include "dmrcsbk.h"
#include "dmrdata.h"
#include "dmrfec.h"

static int Failures;
static void check(bool ok,char const *what){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  if(!ok)
    Failures++;
}
static void put(uint8_t *b,int at,int n,uint32_t v){ for(int i=0; i < n; i++) b[at + i] = (v >> (n - 1 - i)) & 1; }

// ---- Motorola LCs
static bool identity(uint8_t flco,uint8_t const body[7],struct dmr_voice_identity *id){
  uint8_t lc9[9] = {flco,0x10};
  memcpy(lc9 + 2,body,7);
  struct dmr_lc lc;
  dmr_lc_parse(&lc,lc9);
  return dmr_lc_voice_identity(&lc,id);
}
static void motorola_lcs(void){
  struct dmr_voice_identity id;
  // options 0x40 (privacy), destination 0x012345, source 0x0ABCDE
  uint8_t const std[7] = {0x40,0x01,0x23,0x45,0x0A,0xBC,0xDE};
  bool ok = identity(0x03,std,&id);
  check(ok && !id.group && id.destination == 0x012345 && id.source == 0x0ABCDE && id.address_bits == 24
        && dmr_so_privacy(id.options),"FLCO 0x03: unit-to-unit, 24-bit, privacy from the options");
  ok = identity(0x13,std,&id);
  check(ok && !id.group && id.destination == 0x012345 && id.source == 0x0ABCDE,"FLCO 0x13: unit-to-unit");
  // 0x07: target 24-47, unknown 48-51, rest LSN 52-55, 16-bit source 56-71
  uint8_t const p7[7] = {0x00,0x00,0x12,0x34,0x93,0x56,0x78};
  ok = identity(0x07,p7,&id);
  check(ok && !id.group && id.destination == 0x1234 && id.source == 0x5678,"FLCO 0x07: Cap+ private, target and 16-bit source");
  uint8_t lc9[9] = {0x07,0x10};
  memcpy(lc9 + 2,p7,7);
  struct dmr_lc lc;
  dmr_lc_parse(&lc,lc9);
  char text[256];
  dmr_lc_describe(text,sizeof text,&lc);
  printf("     %s\n",text);
#ifndef OLD
  check(lc.u.cap_plus_private.rest_lsn == 3 && lc.u.cap_plus_private.unknown == 9,"FLCO 0x07: rest LSN and the unknown nibble");
#endif
  // 0x20 with octets 3 and 6 non-zero: 24-bit group call
  uint8_t const ras[7] = {0x00,0x01,0x00,0x95,0x02,0x13,0x8E};
  ok = identity(0x20,ras,&id);
  check(ok && id.group && id.destination == 0x010095 && id.source == 0x02138E && id.address_bits == 24,
        "FLCO 0x20: group call, 24-bit addresses");
  uint8_t const ras0[7] = {0x00,0x00,0x00,0x95,0x00,0x13,0x8E};
  ok = identity(0x20,ras0,&id);
  check(ok && id.destination == 0x95 && id.source == 0x138E,"FLCO 0x20 with octets 3 and 6 zero: sdrtrunk's numbers");
  ok = identity(0x23,std,&id);
  check(ok && !id.group && id.destination == 0x012345 && id.source == 0x0ABCDE,"FLCO 0x23: unit-to-unit");
  uint8_t const enc[7] = {0x05,0x11,0x22,0x33,0x44,0x00,0x07};
  uint8_t e9[9] = {0x21,0x10};
  memcpy(e9 + 2,enc,7);
  dmr_lc_parse(&lc,e9);
  check(lc.kind == DMR_LC_MOTOROLA_ENCRYPTION_PARAMETERS && lc.u.encryption.mi == 0x11223344,"FLCO 0x21 is still the encryption parameters");
}

// ---- Motorola P_HEAD
static bool phead_encrypted(uint8_t algorithm_octet){
  uint8_t b[96] = {0};
  put(b,0,4,4);                     // SAP 4 (IP), not MNIS
  put(b,4,4,DMR_DPF_PROPRIETARY);
  put(b,8,8,DMR_FID_MOTOROLA);
  put(b,16,8,algorithm_octet);
  put(b,24,8,7);
  put(b,48,32,0x01020304);
  put(b,80,16,dmr_crc_ccitt(b,80,DMR_CRC_MASK_DATA_HEADER));
  struct dmr_data_header h;
  dmr_data_header_parse(&h,b,true);
  return h.kind == DMR_DH_MOTOROLA_ENCRYPTION && h.marks_encrypted;
}
static void phead(void){
  int wrong = 0;
  for(int o=0; o < 256; o++)
    if(phead_encrypted((uint8_t)o) != ((o & 0x0f) == 1))
      wrong++;
  printf("     %d of 256 algorithm octets labelled wrongly\n",wrong);
  check(wrong == 0,"Motorola P_HEAD: encrypted only when bits 20-23 are 1");
}

// ---- Connect Plus voice channel user
static void con_plus(void){
  for(int type=2; type <= 3; type++){
    uint8_t b[96] = {0};
    put(b,0,1,1);                   // LB
    put(b,2,6,DMR_CSBKO_CON_PLUS_VOICE_CHANNEL_USER);
    put(b,8,8,DMR_FID_CONNECT_PLUS);
    put(b,16,24,1234);              // source
    put(b,40,24,5678);              // group, or the called radio
    put(b,64,5,0x0B);               // the channel field
    put(b,72,8,(uint32_t)type);
    put(b,80,16,dmr_crc_ccitt(b,80,DMR_CRC_MASK_CSBK));
    struct dmr_csbk_message m;
    dmr_csbk_parse(&m,b,1,1,1000,DMR_CRC_MASK_CSBK,false);
    struct dmr_grant g[DMR_MAX_GRANTS];
    int const n = dmr_csbk_grants(g,&m);
    char text[256];
    dmr_csbk_describe(text,sizeof text,&m);
    printf("     %s\n",text);
    bool const priv = type == 3;
    check(n == 1 && g[0].kind == (priv ? DMR_GRANT_UNIT_VOICE : DMR_GRANT_GROUP_VOICE) && g[0].destination == 5678
          && g[0].destination_is_group == !priv,priv ? "Con+ call type 3: a unit voice grant" : "Con+ call type 2: a group voice grant");
  }
}

// ---- Tier III channel numbers
static struct dmr_channel_ref tv_grant_channel(int lpcn){
  uint8_t b[96] = {0};
  put(b,0,1,1);
  put(b,2,6,DMR_CSBKO_TV_GRANT);
  put(b,16,12,(uint32_t)lpcn);
  put(b,28,1,1);                    // TS2
  put(b,32,24,100);                 // talkgroup
  put(b,56,24,200);                 // source
  put(b,80,16,dmr_crc_ccitt(b,80,DMR_CRC_MASK_CSBK));
  struct dmr_csbk_message m;
  dmr_csbk_parse(&m,b,1,1,1000,DMR_CRC_MASK_CSBK,false);
  struct dmr_grant g[DMR_MAX_GRANTS];
  int const n = dmr_csbk_grants(g,&m);
  return n == 1 ? g[0].channel : dmr_chref_none();
}
static void tier3_channels(void){
  struct dmr_channel_ref c0 = tv_grant_channel(0),c4095 = tv_grant_channel(4095),c1 = tv_grant_channel(1),
    c4094 = tv_grant_channel(4094);
  check(c0.kind == DMR_CHREF_NONE,"Tier III grant LPCN 0 names no channel");
  check(c4095.kind == DMR_CHREF_NONE,"Tier III grant LPCN 4095 names no channel");
  check(c1.kind != DMR_CHREF_NONE && c1.lcn == 1 && c4094.kind != DMR_CHREF_NONE && c4094.lcn == 4094,
        "Tier III grant LPCN 1 and 4094 do");
  struct dmr_cgap p;
  memset(&p,0,sizeof p);
  int const mhz[4] = {49,1000,50,999};
  bool const want[4] = {false,false,true,true};
  bool all = true;
  for(int i=0; i < 4; i++){
    p.downlink_mhz = (uint16_t)mhz[i];
    if(dmr_cgap_plausible(&p) != want[i])
      all = false;
  }
  check(all,"CG_AP downlink 50-999 MHz only");
}

// ---- Talker alias
static void alias_lc(struct dmr_lc *lc,bool protect,uint8_t fid,int flco,int format,int length,char const *text,int skip){
  uint8_t bits[72] = {0};
  put(bits,0,1,protect);
  put(bits,2,6,(uint32_t)flco);
  put(bits,8,8,fid);
  int at = 16;
  if(flco == 4){
    put(bits,16,2,(uint32_t)format);
    put(bits,18,5,(uint32_t)length);
    at = 24;                        // 8-bit formats: bit 23 is pad
  }
  for(int i=0; text[skip + i] != '\0' && at + 8 <= 72; i++,at += 8)
    put(bits,at,8,(uint8_t)text[skip + i]);
  dmr_lc_parse_bits(lc,bits);
}
static void talker_alias(void){
  struct dmr_ta_assembler a;
  struct dmr_talker_alias al;
  struct dmr_lc lc;
  dmr_ta_reset(&a);
  alias_lc(&lc,false,0x00,4,1,6,"KA6SQG",0);
  bool got = dmr_ta_on_lc(&a,&al,&lc);
  check(got && strcmp(al.text,"KA6SQG") == 0,"an alias in its header alone");
  dmr_ta_reset(&a);
  alias_lc(&lc,true,0x00,4,1,6,"KA6SQG",0);
  got = dmr_ta_on_lc(&a,&al,&lc);
  check(!got,"a protected header gives no alias");
  // header (FID 0) + block 1 under FID 0x68: another alias, so nothing completes
  dmr_ta_reset(&a);
  alias_lc(&lc,false,0x00,4,1,9,"ABCDEFGHI",0);
  got = dmr_ta_on_lc(&a,&al,&lc);
  struct dmr_lc block;
  alias_lc(&block,false,0x68,5,0,0,"ABCDEFGHI",6);
  bool const got2 = dmr_ta_on_lc(&a,&al,&block);
  check(!got && !got2,"a block of another FID than its header's completes nothing");
  dmr_ta_reset(&a);
  alias_lc(&lc,false,0x00,4,1,9,"ABCDEFGHI",0);
  dmr_ta_on_lc(&a,&al,&lc);
  alias_lc(&block,false,0x00,5,0,0,"ABCDEFGHI",6);
  got = dmr_ta_on_lc(&a,&al,&block);
  check(got && strcmp(al.text,"ABCDEFGHI") == 0,"... and of the same FID completes it");
}

// ---- The MI and the hidden IV
#ifdef OLD
static uint32_t dmr_mi_next(uint32_t mi){
  uint64_t l = mi;
  for(int i=0; i < 32; i++)
    l = (l << 1) | (((l >> 31) ^ (l >> 3) ^ (l >> 1)) & 1);
  return (uint32_t)l;
}
static uint32_t dmr_mi_previous(uint32_t mi){
  uint32_t l = mi;
  for(int i=0; i < 32; i++)
    l = (l >> 1) | (((l ^ (l >> 2) ^ (l >> 4)) & 1) << 31);
  return l;
}
#endif
static uint8_t hexnib(char c){ return (uint8_t)(c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10); }
// The first three superframes of the first transmission: 18 on-air AMBE+2 frames each, bursts A-F
static char const *const Frames[3][18] = {
  {"e0eac944230297e0ac","4a03cc384b0ad76c5d","1b5ceccd5fb4f539fd","52b3c574ac17b39acf","629baf126294af9ea3",
   "5222747fab894c1ffb","2fe30f45e79e8440c9","f9e9a73fa120b9f89d","e586b76872fc37b528","edcbe58157f6afd4f7",
   "e9badd7a268feaf01a","d02125ec56f20166ab","69f8c5af3a298397dc","9f9d248a830d24e230","18eb6143e019d4a9cb",
   "9906c18be3d6a035ef","89dbdea539702252c7","05cdb2e05c411ccf1b"},
  {"2cd27c31e91030b9e2","bf63e1094c86843d0e","f2e4e5ac2afdf9f256","0a7619beb9f8e615d0","2ed022b3d66755f37e",
   "3cb43d1dc392419879","d00a55f49eb776ff08","b1adaf37ffb64f35f0","4946f45a68c6590b46","e3245243c6d920504a",
   "a1387f4c48590dbd0f","dfb683199aa296bcba","15c4fb92e7b5309b24","8a47cb9a18d770c303","0adee8cd3106593e67",
   "403ab5e20af9b66f8d","7cd036da2047af76bf","f1294780cb8572da38"},
  {"ded3e4dfd76d0ba64b","b4d3eff9ffd24fe095","70851d8e4091eaa77f","598b4aa2bb5265c2fd","8178589de6a57dbc21",
   "d5d4514bbc9d6af6af","609b90f3254d7e4a71","f999dd6c458baec40d","cb89137a06bd136177","c49615ca0fad8978bc",
   "c698a3de6fe3163f5e","7684b124b263045909","7c228356983704c3d4","86c8c7d84eb8f13fc2","ce9c640a1c8e86d7d3",
   "589aca138712f87978","70544e1c9c129678f0","38a11010d39f0f481c"},
};
static void mi(void){
  uint32_t const pi_mi = 0x3b77735f,ivs[3] = {0x098c9dff,0x3733775d,0x8ccc98e9};
  uint32_t m = pi_mi;
  bool chain = true,back = true;
  for(int i=0; i < 3; i++){
    m = dmr_mi_next(m);
    if(m != ivs[i])
      chain = false;
    if(dmr_mi_previous(ivs[i]) != (i == 0 ? pi_mi : ivs[i - 1]))
      back = false;
  }
  check(chain,"each hidden IV of the capture is the step from the MI before (PI header's first)");
  check(back,"... and steps back to it");
  // Each superframe's hidden IV from its frames as sent
  bool all = true;
  for(int sf=0; sf < 3; sf++){
    uint8_t nibbles[6][3];
    for(int burst=0; burst < 6; burst++){
      struct dmr_burst b;
      dmr_burst_init(&b);
      for(int f=0; f < 3; f++){
        char const *h = Frames[sf][burst * 3 + f];
        for(int bit=0; bit < 72; bit++)
          b.bits[dmr_voice_bit_position(f,bit)] = (hexnib(h[bit / 4]) >> (3 - bit % 4)) & 1;
      }
      dmr_hidden_iv_nibbles(nibbles[burst],&b);
    }
    struct dmr_hidden_iv iv;
    bool const ok = dmr_hidden_iv_decode(&iv,(uint8_t const (*)[3])nibbles);
    printf("     superframe %d: hidden IV %08x, %d Golay corrections\n",sf + 1,ok ? iv.iv : 0,ok ? iv.golay_errors : -1);
    if(!ok || iv.iv != ivs[sf])
      all = false;
  }
  check(all,"the three superframes' hidden IVs from the on-air frames");
}

int main(void){
  motorola_lcs();
  phead();
  con_plus();
  tier3_channels();
  talker_alias();
  mi();
  printf("%s\n",Failures == 0 ? "ALL PASS" : "FAILED");
  return Failures != 0;
}
