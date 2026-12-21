// Unit tests of the DMR packet data decoder (src/dmrdata.c, src/dmrdataapp.c), one function per case:
// data headers, whole packets, the application dispatch and the Motorola applications. The cases were
// first written in C++ for the decoder these files were ported from, and carried over with them.
// Inputs come from builder.c; every burst goes through dmr_msg_decode() and then dmr_data_on_burst(),
// as in dmrd.
//
// Seeded cases draw from an mt19937 with the C++ cases' seeds (builder.c has mt19937), so the packets
// and the flipped bits are theirs. The Gaussian noise is libc++'s normal_distribution<float> written
// again (builder.c), so on macOS the noise is the same too and the printed counts can be compared.
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dmrfec.h"
#include "builder.h"

// ---------------- Checks ----------------

static long Checks, Failed;
static char const *Test_name = "";
static char Ctx[256];

static void ctx(char const *fmt,...) __attribute__((format(printf,1,2)));
static void ctx(char const *fmt,...){
  va_list ap;
  va_start(ap,fmt);
  vsnprintf(Ctx,sizeof Ctx,fmt,ap);
  va_end(ap);
}

static void where(char const *file,int line){
  fprintf(stderr,"%s:%d: %s%s%s: ",file,line,Test_name,Ctx[0] ? " [" : "",Ctx);
  if(Ctx[0])
    fprintf(stderr,"]: ");
}

static bool check_(bool ok,char const *file,int line,char const *expr){
  Checks++;
  if(!ok){
    Failed++;
    where(file,line);
    fprintf(stderr,"CHECK(%s) failed\n",expr);
  }
  return ok;
}
static bool check_eq_(long long a,long long b,bool want_equal,char const *file,int line,char const *ea,char const *eb){
  Checks++;
  if((a == b) != want_equal){
    Failed++;
    where(file,line);
    fprintf(stderr,"CHECK_%s(%s, %s) failed: %lld (0x%llX) vs %lld (0x%llX)\n",want_equal ? "EQ" : "NE",ea,eb,a,
            (unsigned long long)a,b,(unsigned long long)b);
    return false;
  }
  return true;
}
static bool check_near_(double a,double b,double eps,char const *file,int line,char const *ea,char const *eb){
  Checks++;
  if(!(fabs(a - b) <= eps)){
    Failed++;
    where(file,line);
    fprintf(stderr,"CHECK_NEAR(%s, %s) failed: %.9g vs %.9g\n",ea,eb,a,b);
    return false;
  }
  return true;
}
static bool check_has_(char const *s,char const *part,bool want,char const *file,int line){
  Checks++;
  if((strstr(s,part) != NULL) != want){
    Failed++;
    where(file,line);
    fprintf(stderr,"%s \"%s\" in: %s\n",want ? "missing" : "unexpected",part,s);
    return false;
  }
  return true;
}
static bool check_str_(char const *s,char const *want,char const *file,int line) __attribute__((unused));
static bool check_str_(char const *s,char const *want,char const *file,int line){
  Checks++;
  if(strcmp(s,want) != 0){
    Failed++;
    where(file,line);
    fprintf(stderr,"\"%s\", wanted \"%s\"\n",s,want);
    return false;
  }
  return true;
}
static void hexdump(uint8_t const *p,size_t n){
  for(size_t i=0; i < n && i < 64; i++)
    fprintf(stderr,"%02X",p[i]);
  if(n > 64)
    fprintf(stderr,"...");
}
static bool mem_eq(uint8_t const *a,size_t na,uint8_t const *b,size_t nb){
  return na == nb && (na == 0 || memcmp(a,b,na) == 0);
}
static bool check_mem_(uint8_t const *a,size_t na,uint8_t const *b,size_t nb,bool want,char const *file,int line,
                       char const *ea,char const *eb){
  Checks++;
  if(mem_eq(a,na,b,nb) != want){
    Failed++;
    where(file,line);
    fprintf(stderr,"CHECK_MEM%s(%s, %s) failed: %zu octets ",want ? "" : "_NE",ea,eb,na);
    hexdump(a,na);
    fprintf(stderr," vs %zu octets ",nb);
    hexdump(b,nb);
    fprintf(stderr,"\n");
    return false;
  }
  return true;
}
static bool check_text_(struct dmr_app_text const *t,char const *s,char const *file,int line){
  Checks++;
  if(!mem_eq((uint8_t const *)t->utf8,t->length,(uint8_t const *)s,strlen(s))){
    Failed++;
    where(file,line);
    fprintf(stderr,"text \"%.*s\" (%zu octets), wanted \"%s\"\n",(int)t->length,t->utf8,t->length,s);
    return false;
  }
  return true;
}

#define CHECK(c) check_((c),__FILE__,__LINE__,#c)
#define CHECK_EQ(a,b) check_eq_((long long)(a),(long long)(b),true,__FILE__,__LINE__,#a,#b)
#define CHECK_NE(a,b) check_eq_((long long)(a),(long long)(b),false,__FILE__,__LINE__,#a,#b)
#define CHECK_NEAR(a,b,eps) check_near_((a),(b),(eps),__FILE__,__LINE__,#a,#b)
#define CHECK_HAS(s,part) check_has_((s),(part),true,__FILE__,__LINE__)
#define CHECK_LACKS(s,part) check_has_((s),(part),false,__FILE__,__LINE__)
#define CHECK_MEM(a,na,b,nb) check_mem_((a),(na),(b),(nb),true,__FILE__,__LINE__,#a,#b)
#define CHECK_MEM_NE(a,na,b,nb) check_mem_((a),(na),(b),(nb),false,__FILE__,__LINE__,#a,#b)
#define CHECK_TEXT(t,s) check_text_((t),(s),__FILE__,__LINE__)
// The packet's payload against an octet string
#define CHECK_PAYLOAD(p,o) CHECK_MEM((p)->payload,(p)->payload_length,(o)->v,(o)->n)
#define CHECK_STR(a,b) check_str_((a),(b),__FILE__,__LINE__)  // exact string
// gtest's ASSERT: the rest of the test is skipped
#define REQUIRE(c) do { if(!CHECK(c)) return; } while(0)
#define REQUIRE_EQ(a,b) do { if(!CHECK_EQ(a,b)) return; } while(0)

// ---------------- Describe lines, decoded bursts ----------------

static char Desc[8][1024];
static int Desc_next;
static char *desc_slot(void){ return Desc[Desc_next++ % 8]; }
static char const *hdesc(struct dmr_data_header const *h){ char *b = desc_slot(); dmr_data_header_describe(b,1024,h); return b; }
static char const *pdesc(struct dmr_data_packet const *p){ char *b = desc_slot(); dmr_data_packet_describe(b,1024,p); return b; }
static char const *adesc(struct dmr_data_message const *m){ char *b = desc_slot(); dmr_data_app_describe(b,1024,m); return b; }
static char const *udesc(struct dmr_usbd const *u){ char *b = desc_slot(); dmr_usbd_describe(b,1024,u); return b; }
static char const *hex(uint8_t const *p,size_t n){
  char *b = desc_slot();
  for(size_t i=0; i < n && 2 * i + 2 < 1024; i++)
    snprintf(b + 2 * i,3,"%02X",p[i]);
  if(n == 0)
    b[0] = '\0';
  return b;
}

// What dmrmsg makes of one burst (a fresh decoder each time)
static struct dmr_burst_messages *msg_of(struct dmr_burst const *b){
  static struct dmr_msg_decoder dec;
  static struct dmr_burst_messages m;
  dmr_msg_init(&dec,NULL);
  dmr_msg_decode(&dec,&m,b);
  return &m;
}

static enum dmr_data_rate c_rate(enum trate r){
  return r == T_HALF ? DMR_DATA_RATE_12 : r == T_34 ? DMR_DATA_RATE_34 : DMR_DATA_RATE_1;
}
static enum trate const Rates[3] = {T_HALF, T_34, T_FULL};

static struct dmr_data_config config_default(void){
  struct dmr_data_config c;
  dmr_data_config_init(&c);
  return c;
}

// =====================================================================================================
// ---- Data headers
// =====================================================================================================

static void parse_hdr(struct dmr_data_header *h,hdr80 b){
  uint8_t info[96];
  header_info(&b,info);
  dmr_data_header_parse(h,info,true);
}

// DmrDataHeader, Unconfirmed
static void test_DmrDataHeader_Unconfirmed(void){
  struct pkt_fields f;
  pkt_fields_init(&f);
  f.group = true;
  f.response_requested = false;
  f.sap = 4;
  f.destination = 0xABCDEF;
  f.source = 0x123456;
  f.blocks_to_follow = 0x55;
  f.pad_octets = 21;  // needs the fifth bit
  f.full_message = true;
  f.fragment_seq = 9;
  struct dmr_data_header h;
  parse_hdr(&h,unconfirmed_header(&f));
  REQUIRE(h.valid);
  CHECK(h.crc_ok);
  CHECK_EQ(h.crc_observed_mask,0xCCCC);
  CHECK_EQ(h.kind,DMR_DH_UNCONFIRMED);
  CHECK_EQ(h.dpf,DMR_DPF_UNCONFIRMED);
  CHECK(h.group);
  CHECK(!h.response_requested);
  CHECK_EQ(h.sap,DMR_SAP_IP_PACKET);
  CHECK_EQ(h.destination,0xABCDEF);
  CHECK_EQ(h.source,0x123456);
  CHECK_EQ(h.blocks_to_follow,0x55);
  CHECK_EQ(h.pad_octets,21);
  CHECK(h.full_message);
  CHECK_EQ(h.fragment_seq,9);
  CHECK(h.kind != DMR_DH_CONFIRMED);  // isConfirmed()
  CHECK(!dmr_data_header_is_proprietary(&h));
  CHECK(!h.marks_encrypted);

  char const *text = hdesc(&h);
  CHECK_HAS(text,"unconfirmed");
  CHECK_HAS(text,"src=1193046");
  CHECK_HAS(text,"dst=TG 11259375");
  CHECK_HAS(text,"blocks=85");
  CHECK_HAS(text,"pad=21");

  // Each flag on its own
  pkt_fields_init(&f);
  f.response_requested = true;
  f.full_message = false;
  struct dmr_data_header h2;
  parse_hdr(&h2,unconfirmed_header(&f));
  REQUIRE(h2.valid);
  CHECK(!h2.group);
  CHECK(h2.response_requested);
  CHECK(!h2.full_message);
  CHECK_EQ(h2.pad_octets,0);
}

// DmrDataHeader, Confirmed
static void test_DmrDataHeader_Confirmed(void){
  struct pkt_fields f;
  pkt_fields_init(&f);
  f.group = false;
  f.response_requested = true;
  f.sap = 4;
  f.destination = 1001;
  f.source = 2002;
  f.blocks_to_follow = 7;
  f.pad_octets = 5;
  f.full_message = true;
  f.fragment_seq = 8;
  f.resync = true;
  f.send_seq = 5;
  struct dmr_data_header h;
  parse_hdr(&h,confirmed_header(&f));
  REQUIRE(h.valid);
  CHECK_EQ(h.kind,DMR_DH_CONFIRMED);
  CHECK(h.kind == DMR_DH_CONFIRMED);  // isConfirmed()
  CHECK(!h.group);
  CHECK(h.response_requested);
  CHECK_EQ(h.destination,1001);
  CHECK_EQ(h.source,2002);
  CHECK_EQ(h.blocks_to_follow,7);
  CHECK_EQ(h.pad_octets,5);
  CHECK(h.full_message);
  CHECK_EQ(h.fragment_seq,8);
  CHECK(h.resync);
  CHECK_EQ(h.send_seq,5);
  char const *text = hdesc(&h);
  CHECK_HAS(text,"confirmed");
  CHECK_HAS(text,"ns=5");
  CHECK_HAS(text,"resync");

  f.resync = false;
  f.send_seq = 2;
  f.fragment_seq = 15;
  struct dmr_data_header h2;
  parse_hdr(&h2,confirmed_header(&f));
  CHECK(!h2.resync);
  CHECK_EQ(h2.send_seq,2);
  CHECK_EQ(h2.fragment_seq,15);
}

// DmrDataHeader, Response
static void test_DmrDataHeader_Response(void){
  struct dmr_data_header h;
  // ACK: class 0, type 1, status = N(S)
  parse_hdr(&h,response_header(4,3003,4004,0,0,1,6));
  REQUIRE(h.valid);
  CHECK_EQ(h.kind,DMR_DH_RESPONSE);
  CHECK_EQ(h.sap,4);
  CHECK_EQ(h.destination,3003);
  CHECK_EQ(h.source,4004);
  CHECK_EQ(h.blocks_to_follow,0);
  CHECK_EQ(h.response_class,DMR_RESPONSE_ACK);
  CHECK_EQ(h.response_type,1);
  CHECK_EQ(h.response_status,6);
  CHECK_HAS(hdesc(&h),"ACK packet N(S)=6 received");

  // NACK, packet CRC failed
  parse_hdr(&h,response_header(4,1,2,0,1,1,3));
  CHECK_EQ(h.response_class,DMR_RESPONSE_NACK);
  CHECK_EQ(h.response_type,1);
  CHECK_EQ(h.response_status,3);
  CHECK_HAS(hdesc(&h),"NACK packet CRC failed");

  // SACK with one block of retry flags to follow
  parse_hdr(&h,response_header(4,1,2,1,2,0,4));
  CHECK_EQ(h.response_class,DMR_RESPONSE_SACK);
  CHECK_EQ(h.blocks_to_follow,1);
  CHECK_EQ(h.response_status,4);
  CHECK_HAS(hdesc(&h),"SACK");
}

// DmrDataHeader, ShortData
static void test_DmrDataHeader_ShortData(void){
  struct short_fields f;
  short_fields_init(&f);
  f.group = true;
  f.response_requested = true;
  f.appended_blocks = 0x2B;  // uses both high bits
  f.sap = 10;
  f.destination = 77;
  f.source = 88;
  f.sarq = true;
  f.full_message = false;
  f.bit_padding = 0xA7;
  f.defined_format = 0x13;
  f.source_port = 5;
  f.destination_port = 3;
  f.status = 0x2C5;

  struct dmr_data_header h;
  parse_hdr(&h,defined_short_header(&f));
  REQUIRE(h.valid);
  CHECK_EQ(h.kind,DMR_DH_DEFINED_SHORT_DATA);
  CHECK(h.group);
  CHECK(h.response_requested);
  CHECK_EQ(h.sap,DMR_SAP_SHORT_DATA);
  CHECK_EQ(h.destination,77);
  CHECK_EQ(h.source,88);
  CHECK_EQ(h.blocks_to_follow,0x2B);
  CHECK_EQ(h.defined_format,0x13);
  CHECK(h.sarq);
  CHECK(!h.resync);
  CHECK(dmr_data_header_uses_confirmed_blocks(&h));
  CHECK(!h.full_message);
  CHECK_EQ(h.bit_padding,0xA7);
  CHECK_HAS(hdesc(&h),"sarq confirmed");

  parse_hdr(&h,raw_short_header(&f));
  REQUIRE(h.valid);
  CHECK_EQ(h.kind,DMR_DH_RAW_SHORT_DATA);
  CHECK_EQ(h.blocks_to_follow,0x2B);
  CHECK_EQ(h.source_port,5);
  CHECK_EQ(h.destination_port,3);
  CHECK(h.sarq);
  CHECK(dmr_data_header_uses_confirmed_blocks(&h));
  CHECK(!h.full_message);
  CHECK_EQ(h.bit_padding,0xA7);
  f.response_requested = false;
  parse_hdr(&h,raw_short_header(&f));
  CHECK(!dmr_data_header_uses_confirmed_blocks(&h));
  parse_hdr(&h,defined_short_header(&f));
  CHECK(!dmr_data_header_uses_confirmed_blocks(&h));
  f.response_requested = true;

  parse_hdr(&h,status_precoded_header(f));
  REQUIRE(h.valid);
  CHECK_EQ(h.kind,DMR_DH_STATUS_PRECODED);
  CHECK_EQ(h.blocks_to_follow,0);
  CHECK_EQ(h.source_port,5);
  CHECK_EQ(h.destination_port,3);
  CHECK_EQ(h.status,0x2C5);
  CHECK_EQ(h.destination,77);
  CHECK_EQ(h.source,88);
  CHECK_HAS(hdesc(&h),"status=709");
}

// DmrDataHeader, Udt
static void test_DmrDataHeader_Udt(void){
  struct udt_fields f;
  udt_fields_init(&f);
  f.group = true;
  f.response_requested = true;
  f.format = 7;
  f.destination = 0x00FFEE;
  f.source = 0x00DDCC;
  f.pad_nibbles = 0x15;
  f.appended_blocks = 3;
  f.supplementary = true;
  f.protect = false;
  f.opcode = 0x2A;
  struct dmr_data_header h;
  parse_hdr(&h,udt_header(&f));
  REQUIRE(h.valid);
  CHECK_EQ(h.kind,DMR_DH_UDT);
  CHECK_EQ(h.dpf,DMR_DPF_UDT);
  CHECK_EQ(h.sap,DMR_SAP_UDT);
  CHECK(h.group);
  CHECK(h.response_requested);
  CHECK_EQ(h.udt_format,7);
  CHECK_EQ(h.destination,0x00FFEE);
  CHECK_EQ(h.source,0x00DDCC);
  CHECK_EQ(h.udt_pad_nibbles,0x15);
  CHECK_EQ(h.blocks_to_follow,3);  // UAB counts from one
  CHECK(h.udt_supplementary);
  CHECK(!h.udt_protect);
  CHECK_EQ(h.udt_opcode,0x2A);
}

// DmrDataHeader, Proprietary
static void test_DmrDataHeader_Proprietary(void){
  struct dmr_data_header h;
  // An unknown vendor: only SAP, MFID and the raw octets
  uint8_t const vendor[8] = {1, 2, 3, 4, 5, 6, 7, 8};
  parse_hdr(&h,proprietary_header(9,0x58,vendor));
  REQUIRE(h.valid);
  CHECK_EQ(h.kind,DMR_DH_PROPRIETARY);
  CHECK(dmr_data_header_is_proprietary(&h));
  CHECK_EQ(h.sap,9);
  CHECK_EQ(h.mfid,0x58);
  CHECK_MEM(h.vendor_data,8,vendor,8);
  CHECK(!h.marks_encrypted);
  CHECK_EQ(h.source,0);  // a proprietary header has no addresses

  // Motorola data encryption header
  parse_hdr(&h,motorola_encryption_header(4,0x21,0x9C,0xDEADBEEF,0x10));
  REQUIRE(h.valid);
  CHECK_EQ(h.kind,DMR_DH_MOTOROLA_ENCRYPTION);
  CHECK_EQ(h.mfid,0x10);
  CHECK_EQ(h.sap,4);
  CHECK_EQ(h.algorithm,0x21);
  CHECK_EQ(h.key_id,0x9C);
  CHECK_EQ(h.iv,0xDEADBEEF);
  CHECK(h.marks_encrypted);
  CHECK_HAS(hdesc(&h),"ENCRYPTED");
  CHECK_HAS(hdesc(&h),"iv=DEADBEEF");

  // The same with the Connect Plus MFID (0x41: AES-128, bits 20-23 = 1)
  parse_hdr(&h,motorola_encryption_header(9,0x41,7,0x01020304,0x06));
  CHECK_EQ(h.kind,DMR_DH_MOTOROLA_ENCRYPTION);
  CHECK_EQ(h.mfid,0x06);
  CHECK(h.marks_encrypted);
  // Bits 20-23 other than 1: not encryption (DSD-FME, dsd-neo; sdrtrunk took every one as encryption)
  parse_hdr(&h,motorola_encryption_header(9,0x24,7,0x01020304,0x06));
  CHECK_EQ(h.kind,DMR_DH_MOTOROLA_ENCRYPTION);
  CHECK_EQ(h.algorithm,0x24);
  CHECK(!h.marks_encrypted);
  CHECK_HAS(hdesc(&h),"clear");

  // Motorola on SAP 1 is MNIS, not encryption
  parse_hdr(&h,mnis_header(0x42,0x33,0xBEEF,0xAA,0xBB,0xCC));
  REQUIRE(h.valid);
  CHECK_EQ(h.kind,DMR_DH_MOTOROLA_MNIS);
  CHECK_EQ(h.sap,DMR_SAP_MOTOROLA_MNIS);
  CHECK_EQ(h.mnis_message_type,0x42);
  CHECK_EQ(h.mnis_application_type,0x33);
  CHECK_EQ(h.mnis_packet_number,0xBEEF);
  uint8_t const prefix[3] = {0xAA, 0xBB, 0xCC};
  CHECK_MEM(h.mnis_prefix,3,prefix,3);
  CHECK(!h.marks_encrypted);

  // Hytera: encrypted unless the algorithm is 0
  parse_hdr(&h,hytera_encryption_header(10,0x02,0x11,0xCAFEF00D));
  REQUIRE(h.valid);
  CHECK_EQ(h.kind,DMR_DH_HYTERA_ENCRYPTION);
  CHECK_EQ(h.mfid,0x68);
  CHECK_EQ(h.algorithm,0x02);
  CHECK_EQ(h.key_id,0x11);
  CHECK_EQ(h.iv,0xCAFEF00D);
  CHECK(h.marks_encrypted);
  parse_hdr(&h,hytera_encryption_header(10,0x00,0,0));
  CHECK_EQ(h.kind,DMR_DH_HYTERA_ENCRYPTION);
  CHECK(!h.marks_encrypted);
  CHECK_HAS(hdesc(&h),"clear");
}

// DmrDataHeader, CrcFailureIsNotParsed
static void test_DmrDataHeader_CrcFailureIsNotParsed(void){
  struct pkt_fields f;
  pkt_fields_init(&f);
  f.destination = 1234;
  f.source = 5678;
  f.blocks_to_follow = 4;
  hdr80 const bits = unconfirmed_header(&f);
  uint8_t good[96];
  header_info(&bits,good);
  struct dmr_data_header h;
  dmr_data_header_parse(&h,good,true);
  REQUIRE(h.valid);

  for(int bit=0; bit < 96; bit++){
    ctx("bit %d",bit);
    uint8_t bad[96];
    memcpy(bad,good,96);
    bad[bit] ^= 1u;
    dmr_data_header_parse(&h,bad,true);
    CHECK(!h.valid);
    CHECK(!h.crc_ok);
    CHECK_EQ(h.kind,DMR_DH_INVALID);
    CHECK_EQ(h.source,0);
    CHECK_EQ(h.destination,0);
    CHECK_EQ(h.blocks_to_follow,0);
  }
  ctx("%s","");

  // The right CRC with another data type's mask (a CSBK's) is not a data header
  uint8_t csbk_masked[96];
  with_crc(&bits,0xA5A5,csbk_masked);
  dmr_data_header_parse(&h,csbk_masked,true);
  CHECK(!h.valid);
  CHECK_EQ(h.crc_observed_mask,0xA5A5);
  // The complement of the right CRC (residual 0xFFFF) is not accepted
  uint8_t inverted[96];
  with_crc(&bits,(uint16_t)~0xCCCC,inverted);
  dmr_data_header_parse(&h,inverted,true);
  CHECK(!h.valid);

  // A good CRC on bits the BPTC decode did not vouch for is not valid either
  dmr_data_header_parse(&h,good,false);
  CHECK(!h.valid);
  CHECK(h.crc_ok);
  CHECK_EQ(h.kind,DMR_DH_INVALID);
  CHECK_HAS(hdesc(&h),"INVALID");

  // A reserved packet format with a good CRC: nothing to read
  hdr80 reserved = bits;
  reserved.o[0] = (uint8_t)((reserved.o[0] & 0xF0) | 0x7);
  parse_hdr(&h,reserved);
  CHECK(h.crc_ok);
  CHECK(!h.valid);
}

static void decode_header_burst(struct dmr_data_header *h,struct dmr_burst const *b){
  dmr_data_header_from_burst(h,b,&msg_of(b)->data);
}

// DmrDataHeader, FromBurstWithErrors
static void test_DmrDataHeader_FromBurstWithErrors(void){
  struct pkt_fields f;
  pkt_fields_init(&f);
  f.group = true;
  f.destination = 9;
  f.source = 3120001;
  f.blocks_to_follow = 3;
  f.pad_octets = 2;
  f.send_seq = 1;
  struct maker const mk = {2, 7};
  hdr80 const hb = confirmed_header(&f);
  struct tb truth;
  tb_header(&truth,&mk,&hb);

  static struct dmr_burst burst, noisy;
  as_sink_burst(&truth,0,&burst);
  struct dmr_data_header h;
  decode_header_burst(&h,&burst);
  REQUIRE(h.valid);
  CHECK_EQ(h.slot,2);
  CHECK_EQ(h.color_code,7);
  CHECK_EQ(h.timestamp_us,burst.timestamp_us);
  CHECK_EQ(h.source,3120001);
  CHECK_EQ(h.fec_corrected,0);

  // Four bit errors in the BPTC field are inside its guaranteed radius
  struct mt rng;
  mt_seed(&rng,99);
  int valid = 0;
  for(int trial=0; trial < 50; trial++){
    noisy = burst;
    int flipped = 0;
    while(flipped < 4){
      size_t const at = mt_next(&rng) % 264;
      if(at >= 98 && at < 166)
        continue;  // not the slot type or sync
      if(noisy.bits[at] != burst.bits[at])
        continue;
      noisy.bits[at] ^= 1u;
      flipped++;
    }
    decode_header_burst(&h,&noisy);
    if(h.valid && h.source == 3120001u && h.destination == 9u && h.blocks_to_follow == 3)
      valid++;
  }
  CHECK_EQ(valid,50);

  // Random bits where the header was: not a header
  int accepted = 0;
  for(int trial=0; trial < 2000; trial++){
    noisy = burst;
    for(size_t i=0; i < 264; i++){
      if(i >= 98 && i < 166)
        continue;
      noisy.bits[i] = (uint8_t)(mt_next(&rng) & 1u);
      noisy.confidence[i] = (float)(mt_next(&rng) % 1000) / 1000.0f;
    }
    decode_header_burst(&h,&noisy);
    if(h.valid)
      accepted++;
  }
  CHECK_EQ(accepted,0);  // of 2000 random header bursts
}

// DmrDataHeader, CommonFieldsAgreeWithOp25
static void test_DmrDataHeader_CommonFieldsAgreeWithOp25(void){
  struct mt rng;
  mt_seed(&rng,31337);
  for(int trial=0; trial < 200; trial++){
    ctx("trial %d",trial);
    struct pkt_fields f;
    pkt_fields_init(&f);
    f.group = (mt_next(&rng) & 1u) != 0;
    f.response_requested = (mt_next(&rng) & 1u) != 0;
    f.sap = (uint8_t)(mt_next(&rng) & 0xFu);
    f.destination = mt_next(&rng) & 0xFFFFFFu;
    f.source = mt_next(&rng) & 0xFFFFFFu;
    f.blocks_to_follow = mt_next(&rng) & 0x7Fu;
    f.pad_octets = mt_next(&rng) & 0x1Fu;
    f.full_message = (mt_next(&rng) & 1u) != 0;
    f.fragment_seq = mt_next(&rng) & 0xFu;
    f.resync = (mt_next(&rng) & 1u) != 0;
    f.send_seq = mt_next(&rng) & 7u;
    bool const confirmed = (mt_next(&rng) & 1u) != 0;
    hdr80 const b = confirmed ? confirmed_header(&f) : unconfirmed_header(&f);
    uint8_t info[96];
    header_info(&b,info);
    struct dmr_data_header h;
    dmr_data_header_parse(&h,info,true);
    // OP25's reading (dmr_slot.cc decode_pdp_header, dmr_slot.h get_dhdr_*)
    unsigned const gf = info[0] & 1u;
    unsigned const dpf = (unsigned)get_bits(info + 4,4);
    unsigned const sap = (unsigned)get_bits(info + 8,4);
    unsigned const poc = (unsigned)get_bits(info + 12,4);
    unsigned const bf = (unsigned)get_bits(info + 65,7);
    unsigned const dst = (unsigned)get_bits(info + 16,24);
    unsigned const src = (unsigned)get_bits(info + 40,24);
    REQUIRE(h.valid);
    CHECK_EQ(h.group ? 1u : 0u,gf);
    CHECK_EQ(h.dpf,dpf);
    CHECK_EQ(h.sap,sap);
    CHECK_EQ(h.blocks_to_follow,bf);
    CHECK_EQ(h.destination,dst);
    CHECK_EQ(h.source,src);
    CHECK_EQ(h.pad_octets & 0xFu,poc);
    CHECK_EQ(h.pad_octets,f.pad_octets);
    CHECK_EQ(h.full_message,f.full_message);
    CHECK_EQ(h.fragment_seq,f.fragment_seq);
    if(confirmed){
      CHECK_EQ(h.resync,f.resync);
      CHECK_EQ(h.send_seq,f.send_seq);
    }
  }
}

// DmrDataHeader, UnifiedSingleBlock
static void test_DmrDataHeader_UnifiedSingleBlock(void){
  hdr80 bits = {{0x90, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0x0A, 0x0B, 0x0C}};  // service 9; 48 bits; target
  struct maker const mk = {1, 3};
  uint8_t info[96];
  usb_info(&bits,info);
  struct tb t;
  tb_bptc(&t,&mk,DMR_DT_USB,info);
  struct dmr_burst burst;
  as_sink_burst(&t,0,&burst);
  struct dmr_usbd u;
  dmr_usbd_from_burst(&u,&burst,&msg_of(&burst)->data);
  REQUIRE(u.valid);
  CHECK_EQ(u.service_type,9);
  CHECK_EQ(u.target,0x0A0B0C);
  CHECK_EQ(u.slot,1);
  CHECK_HAS(udesc(&u),"USBD ok");

  // With a data header's mask it is not one
  header_info(&bits,info);
  tb_bptc(&t,&mk,DMR_DT_USB,info);
  as_sink_burst(&t,0,&burst);
  dmr_usbd_from_burst(&u,&burst,&msg_of(&burst)->data);
  CHECK(!u.valid);
  CHECK(u.fec_ok);
  CHECK(!u.crc_ok);
}

// The header test's own udpDatagram: IPv4 + UDP around a payload, identification 0x1234
static void hdr_udp_datagram(oct *ip,uint32_t src,uint32_t dst,uint16_t sport,uint16_t dport,oct const *payload,bool with_checksum){
  uint16_t const udp_length = (uint16_t)(8 + payload->n);
  uint16_t const total = (uint16_t)(20 + udp_length);
  oct_clear(ip);
  OCT_ADD(ip,0x45,0x00,(uint8_t)(total >> 8),(uint8_t)total,0x12,0x34,0x00,0x00,0x40,17,0x00,0x00);
  oct_be32(ip,src);
  oct_be32(ip,dst);
  uint16_t const header_sum = ones_checksum(ip->v,20,0);
  ip->v[10] = (uint8_t)(header_sum >> 8);
  ip->v[11] = (uint8_t)header_sum;
  oct *udp = oct_new();
  OCT_ADD(udp,(uint8_t)(sport >> 8),(uint8_t)sport,(uint8_t)(dport >> 8),(uint8_t)dport,(uint8_t)(udp_length >> 8),(uint8_t)udp_length,0,0);
  oct_cat(udp,payload);
  if(with_checksum){
    oct *pseudo = oct_new();
    oct_add(pseudo,ip->v + 12,8);
    OCT_ADD(pseudo,0,17,(uint8_t)(udp_length >> 8),(uint8_t)udp_length);
    oct_cat(pseudo,udp);
    uint16_t sum = ones_checksum(pseudo->v,pseudo->n,0);
    if(sum == 0)
      sum = 0xFFFF;
    udp->v[6] = (uint8_t)(sum >> 8);
    udp->v[7] = (uint8_t)sum;
  }
  oct_cat(ip,udp);
}

// DmrIpUdp, SplitsIpv4Udp
static void test_DmrIpUdp_SplitsIpv4Udp(void){
  oct *payload = oct_new();
  OCT_ADD(payload,0x0D,0x1F,0x22,0x04,0x03,0x0B,0xAD,0xC0,0xDE);  // odd length
  oct *datagram = oct_new();
  hdr_udp_datagram(datagram,0x0C000102,0x0D000064,4001,4001,payload,true);
  struct dmr_ip_udp r;
  dmr_ip_udp_split_ipv4(&r,datagram->v,datagram->n);
  REQUIRE(r.ipv4);
  CHECK(r.header_checksum_ok);
  CHECK_EQ(r.header_octets,20);
  CHECK_EQ(r.total_length,datagram->n);
  CHECK_EQ(r.identification,0x1234);
  CHECK_EQ(r.ttl,0x40);
  CHECK_EQ(r.protocol,DMR_IP_PROTOCOL_UDP);
  CHECK_EQ(r.source_address,0x0C000102);
  CHECK_EQ(r.destination_address,0x0D000064);
  CHECK(!r.truncated);
  REQUIRE(r.udp);
  CHECK_EQ(r.source_port,4001);
  CHECK_EQ(r.destination_port,4001);
  CHECK_EQ(r.udp_length,8 + payload->n);
  CHECK(r.udp_checksum_present);
  CHECK(r.udp_checksum_ok);
  REQUIRE_EQ(r.payload_length,payload->n);
  CHECK_MEM(datagram->v + r.payload_offset,datagram->n - r.payload_offset,payload->v,payload->n);

  // Trailing octets after the datagram are not payload
  oct *padded = oct_new();
  oct_cat(padded,datagram);
  oct_resize(padded,datagram->n + 5);
  dmr_ip_udp_split_ipv4(&r,padded->v,padded->n);
  REQUIRE(r.udp);
  CHECK_EQ(r.payload_length,payload->n);
  CHECK(r.udp_checksum_ok);

  // A damaged payload fails the UDP checksum but is still split
  oct *damaged = oct_new();
  oct_cat(damaged,datagram);
  damaged->v[damaged->n - 1] ^= 0x10;
  dmr_ip_udp_split_ipv4(&r,damaged->v,damaged->n);
  REQUIRE(r.udp);
  CHECK(!r.udp_checksum_ok);

  // No UDP checksum
  oct *unchecked = oct_new();
  hdr_udp_datagram(unchecked,1,2,4005,4005,payload,false);
  dmr_ip_udp_split_ipv4(&r,unchecked->v,unchecked->n);
  REQUIRE(r.udp);
  CHECK(!r.udp_checksum_present);
  CHECK_EQ(r.destination_port,4005);

  // A damaged IPv4 header is not an IPv4 header
  oct_clear(damaged);
  oct_cat(damaged,datagram);
  damaged->v[13] ^= 0x01;
  dmr_ip_udp_split_ipv4(&r,damaged->v,damaged->n);
  CHECK(!r.ipv4);
  CHECK(!r.udp);

  // Cut short: an IPv4 header, the payload that is there, no checksum verdict
  dmr_ip_udp_split_ipv4(&r,datagram->v,datagram->n - 3);
  CHECK(r.ipv4);
  CHECK(r.truncated);
  REQUIRE(r.udp);
  CHECK_EQ(r.payload_length,payload->n - 3);
  CHECK(!r.udp_checksum_ok);

  // Not IPv4, too short, not UDP
  oct *v6 = oct_new();
  oct_cat(v6,datagram);
  v6->v[0] = 0x65;
  dmr_ip_udp_split_ipv4(&r,v6->v,v6->n);
  CHECK(!r.ipv4);
  dmr_ip_udp_split_ipv4(&r,datagram->v,19);
  CHECK(!r.ipv4);
  dmr_ip_udp_split_ipv4(&r,NULL,0);
  CHECK(!r.ipv4);
  oct *icmp = oct_new();
  oct_cat(icmp,datagram);
  icmp->v[9] = 1;
  uint16_t const before = (uint16_t)((icmp->v[10] << 8) | icmp->v[11]);
  icmp->v[10] = icmp->v[11] = 0;
  uint16_t const sum = ones_checksum(icmp->v,20,0);
  icmp->v[10] = (uint8_t)(sum >> 8);
  icmp->v[11] = (uint8_t)sum;
  CHECK_NE(before,sum);
  dmr_ip_udp_split_ipv4(&r,icmp->v,icmp->n);
  CHECK(r.ipv4);
  CHECK(!r.udp);
  CHECK_EQ(r.protocol,1);
}

// DmrIpUdp, CompressedHeaderAsRecalled
static void test_DmrIpUdp_CompressedHeaderAsRecalled(void){
  // identification 0xBEEF, SAID 1, DAID 2, SPID 1 (5016), DPID 0 with the port in full, then the data
  uint8_t const octets[] = {0xBE, 0xEF, 0x12, 0x01, 0x00, 0x0F, 0xA1, 0x55, 0x66, 0x77};
  struct dmr_ip_udp r;
  dmr_ip_udp_split_compressed(&r,octets,sizeof octets);
  CHECK(r.compressed);
  CHECK(!r.ipv4);
  REQUIRE(r.udp);
  CHECK_EQ(r.identification,0xBEEF);
  CHECK_EQ(r.source_address_id,1);
  CHECK_EQ(r.destination_address_id,2);
  CHECK_EQ(r.source_port_id,1);
  CHECK_EQ(r.source_port,5016);
  CHECK_EQ(r.destination_port_id,0);
  CHECK_EQ(r.destination_port,4001);
  CHECK_EQ(r.payload_offset,7);
  CHECK_EQ(r.payload_length,3);
  dmr_ip_udp_split_compressed(&r,octets,4);
  CHECK(!r.udp);
  dmr_ip_udp_split_compressed(&r,octets,6);
  CHECK(!r.udp);  // the full port is cut off
}

// =====================================================================================================
// ---- Packets
// =====================================================================================================

static struct spec *pspec(bool confirmed,enum trate rate,oct const *payload){
  return spec_new(confirmed,rate,payload->v,payload->n);
}
static oct *random_octets(size_t n,struct mt *rng){
  oct *o = oct_new();
  oct_random(o,n,rng);
  return o;
}
static struct built *build(struct spec const *s,struct crc_rules const *rules){
  struct built *b = built_new();
  build_packet(b,s,rules);
  return b;
}
static struct tbs *bursts_of(struct built const *b){
  struct tbs *l = tbs_new();
  tbs_packet(l,&Slot1,b);
  return l;
}
// The CRC-32 check of the C port on octets with their CRC (dataCrc32Ok in the C++ cases)
static bool c_crc32_ok(uint8_t const *octets,int n){
  return dmr_data_crc32(octets,n - 4,NULL) == dmr_data_crc32_stored(octets + n - 4,NULL);
}

// DmrDataCrc, ThreeImplementationsAgree
static void test_DmrDataCrc_ThreeImplementationsAgree(void){
  struct mt rng;
  mt_seed(&rng,2026);
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    for(int trial=0; trial < 60; trial++){
      ctx("rate %s trial %d",t_rate_name(rate),trial);
      size_t const n = t_block_octets(rate) - 2;
      oct *data = random_octets(n,&rng);
      unsigned const serial = mt_next(&rng) & 0x7Fu;
      uint8_t bits[192];
      octets_to_bits(data->v,n,bits);
      unsigned const test = t_crc9(data->v,n,serial,rate,NULL);
      uint16_t const src = dmr_data_crc9(bits,(int)(8 * n),(uint8_t)serial,c_rate(rate),NULL);
      uint16_t const mask = rate == T_HALF ? DMR_CRC9_MASK_RATE12 : rate == T_34 ? DMR_CRC9_MASK_RATE34 : DMR_CRC9_MASK_RATE1;
      uint16_t const ecc = dmr_crc9(bits,(int)(8 * n),(uint8_t)serial,mask,false);
      REQUIRE_EQ(src,test);
      REQUIRE_EQ(src,ecc);
    }
  }
  for(int trial=0; trial < 60; trial++){
    ctx("crc32 trial %d",trial);
    size_t const size = 2 * (1 + mt_next(&rng) % 40);
    oct *body = random_octets(size,&rng);
    uint8_t crc[4];
    t_crc32(body->v,body->n,NULL,crc);
    oct_add(body,crc,4);
    REQUIRE(c_crc32_ok(body->v,(int)body->n));
    REQUIRE(dmr_packet_crc32_check(body->v,(int)body->n));  // dmrfec's
    struct dmr_crc32_observed seen;
    dmr_data_crc32_observed(&seen,body->v,(int)body->n);
    CHECK_EQ(seen.swapped_lsb_first,0);
    CHECK_NE(seen.straight_msb_first,0);
    unsigned const shift = mt_next(&rng) % 8;  // C++17: the right operand of ^= first
    size_t const at = mt_next(&rng) % body->n;
    body->v[at] ^= (uint8_t)(1u << shift);
    REQUIRE(!c_crc32_ok(body->v,(int)body->n));
  }
}

// DmrDataCrc, PolynomialIsSdrtrunksTable
static uint16_t const Sdrtrunk_crc9[135] = {
  0x1E7, 0x1F3, 0x1F9, 0x1FC, 0x0D2, 0x045, 0x122, 0x0BD, 0x15E, 0x083, 0x141, 0x1A0, 0x0FC, 0x052, 0x005,
  0x102, 0x0AD, 0x156, 0x087, 0x143, 0x1A1, 0x1D0, 0x0C4, 0x04E, 0x00B, 0x105, 0x182, 0x0ED, 0x176, 0x097,
  0x14B, 0x1A5, 0x1D2, 0x0C5, 0x162, 0x09D, 0x14E, 0x08B, 0x145, 0x1A2, 0x0FD, 0x17E, 0x093, 0x149, 0x1A4,
  0x0FE, 0x053, 0x129, 0x194, 0x0E6, 0x05F, 0x12F, 0x197, 0x1CB, 0x1E5, 0x1F2, 0x0D5, 0x16A, 0x099, 0x14C,
  0x08A, 0x069, 0x134, 0x0B6, 0x077, 0x13B, 0x19D, 0x1CE, 0x0CB, 0x165, 0x1B2, 0x0F5, 0x17A, 0x091, 0x148,
  0x088, 0x068, 0x018, 0x020, 0x03C, 0x032, 0x035, 0x11A, 0x0A1, 0x150, 0x084, 0x06E, 0x01B, 0x10D, 0x186,
  0x0EF, 0x177, 0x1BB, 0x1DD, 0x1EE, 0x0DB, 0x16D, 0x1B6, 0x0F7, 0x17B, 0x1BD, 0x1DE, 0x0C3, 0x161, 0x1B0,
  0x0F4, 0x056, 0x007, 0x103, 0x181, 0x1C0, 0x0CC, 0x04A, 0x009, 0x104, 0x0AE, 0x07B, 0x13D, 0x19E, 0x0E3,
  0x171, 0x1B8, 0x0F0, 0x054, 0x006, 0x02F, 0x117, 0x18B, 0x1C5, 0x1E2, 0x0DD, 0x16E, 0x09B, 0x14D, 0x1A6};

// sdrtrunk's checkCRC9 on a 144-bit block: the table entries of the set bits, the CRC field skipped
static bool sdrtrunk_check(uint8_t const block18[18]){
  uint8_t bits[144];
  octets_to_bits(block18,18,bits);
  unsigned calculated = 0;
  for(int i=0; i < 144; i++){
    if(bits[i] == 0)
      continue;
    if(i < 7)
      calculated ^= Sdrtrunk_crc9[i];
    if(i > 15)
      calculated ^= Sdrtrunk_crc9[i - 9];
  }
  unsigned const residual = calculated ^ (unsigned)get_bits(bits + 7,9);
  return residual == 0 || residual == 0x1FF;
}

static void test_DmrDataCrc_PolynomialIsSdrtrunksTable(void){
  for(int i=0; i < 135; i++){
    ctx("bit %d",i);
    uint8_t message[135] = {0};
    message[i] = 1;
    // dmrfec's CRC-9 (complemented, mask 0) over 128 data bits then a 7-bit serial: the same 135-bit string
    uint8_t const serial = (uint8_t)get_bits(message + 128,7);
    CHECK_EQ(dmr_crc9(message,128,serial,0,false),Sdrtrunk_crc9[i]);
    CHECK_EQ(dmr_data_crc9_observed(message,128,serial,0,false) ^ 0x1FFu,Sdrtrunk_crc9[i]);
    CHECK_EQ(poly_remainder(message,135,0x259,9) ^ 0x1FFu,Sdrtrunk_crc9[i]);
  }
  ctx("%s","");
  struct mt rng;
  mt_seed(&rng,606);
  struct crc_rules serial_first;
  rules_default(&serial_first);
  serial_first.crc9_serial_first = true;
  serial_first.crc9_mask_34 = 0x000;
  int assumed_passes_sdrtrunk = 0;
  for(int trial=0; trial < 200; trial++){
    oct *data = random_octets(16,&rng);
    unsigned const serial = mt_next(&rng) & 0x7Fu;
    uint8_t block[18];
    confirmed_block(T_34,serial,data->v,16,&serial_first,block);
    CHECK(sdrtrunk_check(block));
    confirmed_block(T_34,serial,data->v,16,NULL,block);
    if(sdrtrunk_check(block))
      assumed_passes_sdrtrunk++;
  }
  CHECK(assumed_passes_sdrtrunk <= 3);  // data-first blocks pass the serial-first check only by chance
}

// DmrDataCrc, DetectsSingleBitsAndShortBursts
static bool crc9_passes(uint8_t const *b,int nbits,enum trate rate){
  uint8_t const serial = (uint8_t)get_bits(b,7);
  uint16_t const stored = (uint16_t)get_bits(b + 7,9);
  return dmr_data_crc9(b + 16,nbits - 16,serial,c_rate(rate),NULL) == stored;
}
static void test_DmrDataCrc_DetectsSingleBitsAndShortBursts(void){
  struct mt rng;
  mt_seed(&rng,77);
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    size_t const n = t_block_octets(rate);
    oct *data = random_octets(n - 2,&rng);
    uint8_t block[24];
    confirmed_block(rate,0x35,data->v,n - 2,NULL,block);
    uint8_t bits[192];
    int const nbits = (int)(8 * n);
    octets_to_bits(block,n,bits);
    ctx("rate %s",t_rate_name(rate));
    REQUIRE(crc9_passes(bits,nbits,rate));
    for(int i=0; i < nbits; i++){
      ctx("rate %s bit %d",t_rate_name(rate),i);
      uint8_t bad[192];
      memcpy(bad,bits,sizeof bad);
      bad[i] ^= 1u;
      CHECK(!crc9_passes(bad,nbits,rate));
    }
    for(int start = 16; start + 9 <= nbits; start++){
      ctx("rate %s burst at %d",t_rate_name(rate),start);
      uint8_t bad[192];
      memcpy(bad,bits,sizeof bad);
      for(int i=0; i < 9; i++)
        bad[start + i] ^= 1u;
      CHECK(!crc9_passes(bad,nbits,rate));
    }
  }
}

static void decode_block(struct dmr_data_block *blk,struct tb const *t,enum dmr_data_rate rate){
  struct dmr_burst b;
  as_sink_burst(t,0,&b);
  dmr_data_block_decode(blk,rate,&msg_of(&b)->data,NULL);
}

// DmrDataBlock, EachRateDecodes
static void test_DmrDataBlock_EachRateDecodes(void){
  struct mt rng;
  mt_seed(&rng,5);
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    ctx("rate %s",t_rate_name(rate));
    size_t const n = t_block_octets(rate);
    CHECK_EQ(dmr_data_block_octets(c_rate(rate)),n);
    CHECK_EQ(dmr_data_block_payload_octets(c_rate(rate),true),n - 2);

    // Unconfirmed: all data
    oct *raw = random_octets(n,&rng);
    struct tb t;
    tb_block(&t,&Slot1,rate,raw->v);
    struct dmr_data_block block;
    decode_block(&block,&t,c_rate(rate));
    CHECK(block.fec_ok);
    REQUIRE_EQ(block.octet_count,n);
    CHECK_MEM(block.octets,(size_t)block.octet_count,raw->v,raw->n);

    // Confirmed: serial number and CRC-9
    oct *data = random_octets(n - 2,&rng);
    uint8_t confirmed[24];
    confirmed_block(rate,0x5A,data->v,n - 2,NULL,confirmed);
    tb_block(&t,&Slot1,rate,confirmed);
    decode_block(&block,&t,c_rate(rate));
    CHECK_EQ(block.serial,0x5A);
    CHECK(block.crc9_ok);
    CHECK_MEM(block.octets + 2,(size_t)block.octet_count - 2,data->v,data->n);
    unsigned const mask = rate == T_HALF ? 0x0F0u : rate == T_34 ? 0x1FFu : 0x10Fu;
    CHECK_EQ(block.crc9_observed_data_first,0x1FFu ^ mask);
  }
  ctx("%s","");
  enum dmr_data_rate rate = DMR_DATA_RATE_12;
  CHECK(dmr_data_rate_of(DMR_DT_RATE34_DATA,&rate));
  CHECK_EQ(rate,DMR_DATA_RATE_34);
  CHECK(!dmr_data_rate_of(DMR_DT_CSBK,&rate));
}

// DmrDataBlock, Rate1IsThePayloadHalves. kRate1SecondHalfFirstBit has no C counterpart
static void test_DmrDataBlock_Rate1IsThePayloadHalves(void){
  uint8_t raw[24];
  for(int i=0; i < 24; i++)
    raw[i] = (uint8_t)(0x10 + i);
  struct tb t;
  tb_block(&t,&Slot1,T_FULL,raw);
  struct dmr_burst burst;
  as_sink_burst(&t,0,&burst);
  // First half: burst bits 0-95. Second half: information-field bits 100-195 = burst bits 168-263
  int bad = 0;
  for(int i=0; i < 96; i++){
    bad += burst.bits[i] != ((raw[i / 8] >> (7 - i % 8)) & 1u);
    bad += burst.bits[168 + i] != ((raw[12 + i / 8] >> (7 - i % 8)) & 1u);
  }
  CHECK_EQ(bad,0);
  struct dmr_data_block block;
  dmr_data_block_decode(&block,DMR_DATA_RATE_1,&msg_of(&burst)->data,NULL);
  CHECK_MEM(block.octets,24,raw,24);
}

// DmrDataPacket, EveryRateConfirmedAndUnconfirmedByteExact
static void test_DmrDataPacket_EveryRateConfirmedAndUnconfirmedByteExact(void){
  struct mt rng;
  mt_seed(&rng,1);
  size_t const lengths[] = {1, 6, 20, 61, 150};
  int packets = 0;
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    for(int ci=0; ci < 2; ci++){
      bool const confirmed = ci == 1;
      for(int li=0; li < 5; li++){
        size_t const mark = arena_mark();
        size_t const length = lengths[li];
        ctx("rate %s %s length %zu",t_rate_name(rate),confirmed ? "confirmed" : "unconfirmed",length);
        struct spec *s = pspec(confirmed,rate,random_octets(length,&rng));
        s->group = (packets & 1) != 0;
        s->send_seq = (unsigned)packets & 7u;
        struct built *built = build(s,NULL);

        struct col *c = col_new(NULL);
        col_feed_all(c,bursts_of(built));
        REQUIRE_EQ(c->np,1);
        struct dmr_data_packet const *p = &c->p[0].p;
        CHECK(p->complete);
        CHECK(p->crc_checked);
        CHECK(p->crc_ok);
        CHECK(p->payload_trimmed);
        CHECK_PAYLOAD(p,&s->payload);  // byte-exact, pad and CRC removed
        CHECK_EQ(p->payload_bits,8 * length);
        CHECK_EQ(p->end,DMR_PACKET_ALL_BLOCKS);
        CHECK_EQ(p->confirmed,confirmed);
        CHECK_EQ(p->source,0x2F9B21);
        CHECK_EQ(p->destination,0x00C0FE);
        CHECK_EQ(p->group,s->group);
        CHECK_EQ(p->sap,4);
        CHECK_EQ(p->slot,1);
        CHECK_EQ(p->color_code,5);
        CHECK(!p->encrypted);
        CHECK(!p->has_second_header);
        CHECK_EQ(p->header.pad_octets,built->pad);
        CHECK_EQ(p->blocks_expected,built->nblocks);
        CHECK_EQ(p->blocks_received,p->blocks_expected);
        CHECK_EQ(p->blocks_good,p->blocks_expected);
        CHECK_EQ(p->blocks_fec_refused,0);
        CHECK_EQ(p->duplicate_blocks,0);
        for(int b=0; b < p->blocks_expected; b++){
          CHECK(p->blocks[b].received);
          CHECK(p->blocks[b].fec_ok);
          CHECK_EQ(p->blocks[b].rate,c_rate(rate));
          if(confirmed){
            CHECK(p->blocks[b].crc9_ok);
            CHECK_EQ(p->blocks[b].serial,b);
          }
        }
        CHECK(p->first_timestamp_us < p->last_timestamp_us);
        CHECK_EQ(p->last_timestamp_us - p->first_timestamp_us,(uint64_t)built->nblocks * 60000u);  // 60 ms per burst
        CHECK_EQ(c->nh,1);
        CHECK_EQ(col_stats(c)->packets_complete,1);
        CHECK_EQ(col_stats(c)->blocks,built->nblocks);
        CHECK(!dmr_data_packet_open(c->a));
        packets++;
        arena_release(mark);
      }
    }
  }
  CHECK_EQ(packets,30);
}

// DmrDataPacket, BlockCountsAndPadding
static void test_DmrDataPacket_BlockCountsAndPadding(void){
  struct mt rng;
  mt_seed(&rng,3);
  struct { enum trate rate; bool confirmed; size_t length; int blocks; unsigned pad; } const cases[] = {
    {T_HALF, false, 8, 1, 0},  {T_HALF, false, 9, 2, 11}, {T_HALF, true, 6, 1, 0},
    {T_HALF, true, 7, 2, 9},   {T_34, false, 14, 1, 0},   {T_34, true, 12, 1, 0},
    {T_34, true, 13, 2, 15},   {T_FULL, false, 20, 1, 0}, {T_FULL, false, 21, 2, 23},
    {T_FULL, true, 18, 1, 0},  {T_FULL, true, 19, 2, 21},
  };
  for(size_t k=0; k < sizeof cases / sizeof cases[0]; k++){
    ctx("rate %s %d length %zu",t_rate_name(cases[k].rate),cases[k].confirmed,cases[k].length);
    struct built *built = build(pspec(cases[k].confirmed,cases[k].rate,random_octets(cases[k].length,&rng)),NULL);
    CHECK_EQ(built->nblocks,cases[k].blocks);
    CHECK_EQ(built->pad,cases[k].pad);
    struct col *c = col_new(NULL);
    col_feed_all(c,bursts_of(built));
    REQUIRE_EQ(c->np,1);
    CHECK(c->p[0].p.complete);
    CHECK_EQ(c->p[0].p.payload_length,cases[k].length);
    CHECK_EQ(c->p[0].p.header.pad_octets,cases[k].pad);  // pad counts above 15 need the fifth bit
  }
}

// DmrDataPacket, CorruptedBlockFailsCrc9
static void test_DmrDataPacket_CorruptedBlockFailsCrc9(void){
  struct mt rng;
  mt_seed(&rng,10);
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    ctx("rate %s",t_rate_name(rate));
    struct spec *s = pspec(true,rate,random_octets(70,&rng));
    struct built *built = build(s,NULL);
    REQUIRE(built->nblocks >= 3);
    // Damage block 1's data after its CRC-9 was made: the burst itself is a clean codeword
    built->blocks[1][5] ^= 0x04;

    struct col *c = col_new(NULL);
    col_feed_all(c,bursts_of(built));
    REQUIRE_EQ(c->np,1);
    struct dmr_data_packet const *p = &c->p[0].p;
    CHECK(!p->complete);
    CHECK_EQ(p->blocks_received,p->blocks_expected);
    CHECK_EQ(p->blocks_good,p->blocks_expected - 1);
    CHECK(p->blocks[0].crc9_ok);
    CHECK(!p->blocks[1].crc9_ok);
    CHECK(p->blocks[1].fec_ok);  // the channel decode cannot tell
    CHECK(p->blocks[2].crc9_ok);
    CHECK(p->crc_checked);
    CHECK(!p->crc_ok);  // the CRC-32 sees it too
    CHECK_EQ(col_stats(c)->crc9_failures,1);
    CHECK_EQ(col_stats(c)->packets_incomplete,1);
    CHECK_EQ(col_stats(c)->packets_complete,0);
  }
  ctx("%s","");

  // Damage in the serial number / CRC-9 field alone: the data and the CRC-32 are intact, and the packet
  // is still not complete, because a check failed
  struct built *built = build(pspec(true,T_34,random_octets(40,&rng)),NULL);
  built->blocks[1][1] ^= 0x01;  // the CRC-9's last bit
  struct col *c = col_new(NULL);
  col_feed_all(c,bursts_of(built));
  REQUIRE_EQ(c->np,1);
  CHECK(!c->p[0].p.complete);
  CHECK(c->p[0].p.crc_ok);
  CHECK(!c->p[0].p.blocks[1].crc9_ok);
}

// DmrDataPacket, CorruptedLastBlockFailsCrc32
static void test_DmrDataPacket_CorruptedLastBlockFailsCrc32(void){
  struct mt rng;
  mt_seed(&rng,11);
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    for(int ci=0; ci < 2; ci++){
      bool const confirmed = ci == 1;
      ctx("rate %s %s",t_rate_name(rate),confirmed ? "confirmed" : "unconfirmed");
      struct built *built = build(pspec(confirmed,rate,random_octets(50,&rng)),NULL);
      uint8_t *last = built->blocks[built->nblocks - 1];
      if(confirmed){
        // Change a CRC-32 octet and redo the block's CRC-9, so only the CRC-32 is wrong
        uint8_t data[22];
        size_t const n = built->block_len - 2;
        memcpy(data,last + 2,n);
        data[n - 1] ^= 0x80;
        confirmed_block(rate,(unsigned)(built->nblocks - 1),data,n,NULL,last);
      } else {
        last[built->block_len - 1] ^= 0x80;
      }
      struct col *c = col_new(NULL);
      col_feed_all(c,bursts_of(built));
      REQUIRE_EQ(c->np,1);
      struct dmr_data_packet const *p = &c->p[0].p;
      CHECK(!p->complete);
      CHECK(p->crc_checked);
      CHECK(!p->crc_ok);
      CHECK_NE(p->crc_stored,p->crc_computed);
      CHECK_EQ(p->blocks_good,p->blocks_expected);  // every block is fine on its own
      CHECK_EQ(col_stats(c)->packet_crc_failures,1);
      char const *text = pdesc(p);
      CHECK_HAS(text,"INCOMPLETE");
      CHECK_HAS(text,"crc=FAIL");
    }
  }
  ctx("%s","");
  // A wrong octet anywhere in an unconfirmed packet: only the CRC-32 can tell
  struct built *built = build(pspec(false,T_HALF,random_octets(40,&rng)),NULL);
  built->blocks[0][3] ^= 0x20;
  struct col *c = col_new(NULL);
  col_feed_all(c,bursts_of(built));
  REQUIRE_EQ(c->np,1);
  CHECK(!c->p[0].p.complete);
  CHECK(!c->p[0].p.crc_ok);
}

// DmrDataPacket, ChannelDamage
static void test_DmrDataPacket_ChannelDamage(void){
  struct mt rng;
  mt_seed(&rng,12);
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    for(int ci=0; ci < 2; ci++){
      bool const confirmed = ci == 1;
      ctx("rate %s %s",t_rate_name(rate),confirmed ? "confirmed" : "unconfirmed");
      struct spec *s = pspec(confirmed,rate,random_octets(60,&rng));
      struct tbs *bursts = bursts_of(build(s,NULL));
      // 30 wrong bits in the second block's burst
      int flipped = 0;
      while(flipped < 30){
        size_t const at = mt_next(&rng) % 264;
        if(at >= 98 && at < 166)
          continue;
        bursts->v[2].bits[at] ^= 1u;
        flipped++;
      }
      struct col *c = col_new(NULL);
      col_feed_all(c,bursts);
      REQUIRE_EQ(c->np,1);
      CHECK(!c->p[0].p.complete);
      CHECK_MEM_NE(c->p[0].p.payload,c->p[0].p.payload_length,s->payload.v,s->payload.n);
    }
  }
  // Two wrong bits in a rate 1/2 or rate 3/4 block are repaired; rate 1 has nothing to repair with
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    ctx("two bits, rate %s",t_rate_name(rate));
    struct spec *s = pspec(true,rate,random_octets(60,&rng));
    struct tbs *bursts = bursts_of(build(s,NULL));
    bursts->v[2].bits[17] ^= 1u;
    bursts->v[2].bits[201] ^= 1u;
    struct col *c = col_new(NULL);
    col_feed_all(c,bursts);
    REQUIRE_EQ(c->np,1);
    CHECK_EQ(c->p[0].p.complete,rate != T_FULL);
    if(rate != T_FULL)
      CHECK_PAYLOAD(&c->p[0].p,&s->payload);
  }
}

// DmrDataPacket, RetryOfTheSameSerialIsDeduplicated
static void test_DmrDataPacket_RetryOfTheSameSerialIsDeduplicated(void){
  struct mt rng;
  mt_seed(&rng,13);
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    ctx("rate %s",t_rate_name(rate));
    struct spec *s = pspec(true,rate,random_octets(80,&rng));
    struct tbs *bursts = bursts_of(build(s,NULL));
    tbs_insert(bursts,3,&bursts->v[2]);  // block 1 again, right after itself
    tbs_insert(bursts,2,&bursts->v[1]);  // and block 0 twice

    struct col *c = col_new(NULL);
    col_feed_all(c,bursts);
    REQUIRE_EQ(c->np,1);
    struct dmr_data_packet const *p = &c->p[0].p;
    CHECK(p->complete);
    CHECK_PAYLOAD(p,&s->payload);
    CHECK_EQ(p->duplicate_blocks,2);
    CHECK_EQ(p->blocks_received,p->blocks_expected);
    CHECK_EQ(col_stats(c)->duplicate_blocks,2);
  }
}

// DmrDataPacket, RetryRepairsAFailedBlock
static void test_DmrDataPacket_RetryRepairsAFailedBlock(void){
  struct mt rng;
  mt_seed(&rng,14);
  struct spec *s = pspec(true,T_34,random_octets(60,&rng));
  struct built *built = build(s,NULL);
  uint8_t damaged[24];
  memcpy(damaged,built->blocks[1],sizeof damaged);
  damaged[7] ^= 0xFF;
  struct tbs *bursts = bursts_of(built);
  struct tb bad;
  tb_block(&bad,&Slot1,T_34,damaged);
  tbs_insert(bursts,2,&bad);  // header, block 0, bad block 1, good block 1, ...

  struct col *c = col_new(NULL);
  col_feed_all(c,bursts);
  REQUIRE_EQ(c->np,1);
  CHECK(c->p[0].p.complete);
  CHECK_PAYLOAD(&c->p[0].p,&s->payload);
  CHECK_EQ(c->p[0].p.duplicate_blocks,0);
  CHECK_EQ(col_stats(c)->crc9_failures,1);
}

// DmrDataPacket, RetransmittedPacketIsMarked
static void test_DmrDataPacket_RetransmittedPacketIsMarked(void){
  struct mt rng;
  mt_seed(&rng,15);
  struct spec *s = pspec(true,T_HALF,random_octets(30,&rng));
  s->send_seq = 3;
  struct tbs *bursts = bursts_of(build(s,NULL));
  struct col *c = col_new(NULL);
  col_feed_all(c,bursts);
  col_skip(c,4);
  col_feed_all(c,bursts);
  s->send_seq = 4;
  col_feed_all(c,bursts_of(build(s,NULL)));
  REQUIRE_EQ(c->np,3);
  CHECK(c->p[0].p.complete);
  CHECK(!c->p[0].p.retransmission);
  CHECK(c->p[1].p.complete);
  CHECK(c->p[1].p.retransmission);
  CHECK_MEM(c->p[1].p.payload,c->p[1].p.payload_length,c->p[0].p.payload,c->p[0].p.payload_length);
  CHECK(!c->p[2].p.retransmission);  // the next N(S) is a new packet
  CHECK_HAS(pdesc(&c->p[1].p),"retransmission");
}

// DmrDataPacket, MissingBlock
static void test_DmrDataPacket_MissingBlock(void){
  struct mt rng;
  mt_seed(&rng,16);
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    for(int ci=0; ci < 2; ci++){
      bool const confirmed = ci == 1;
      ctx("rate %s %s",t_rate_name(rate),confirmed ? "confirmed" : "unconfirmed");
      struct spec *s = pspec(confirmed,rate,random_octets(90,&rng));
      struct built *built = build(s,NULL);
      struct tbs *bursts = bursts_of(built);
      REQUIRE(built->nblocks >= 4);
      size_t const per = t_block_octets(rate) - (confirmed ? 2u : 0u);

      struct col *c = col_new(NULL);
      for(int i=0; i < bursts->n; i++){
        if(i == 2)
          col_skip(c,1);  // block 1 was never framed: its slot period passes
        else
          col_feed(c,&bursts->v[i]);
      }
      REQUIRE_EQ(c->np,1);  // delivered when the last block's place is reached
      struct dmr_data_packet const *p = &c->p[0].p;
      CHECK(!p->complete);
      CHECK_EQ(p->end,DMR_PACKET_ALL_BLOCKS);
      CHECK_EQ(p->blocks_expected,built->nblocks);
      CHECK_EQ(p->blocks_received,p->blocks_expected - 1);
      CHECK(!p->blocks[1].received);
      CHECK(p->blocks[0].received);
      CHECK(p->blocks[2].received);
      CHECK(!p->crc_checked);  // no CRC verdict on a packet with a hole
      CHECK(!p->payload_trimmed);
      // What arrived is where it belongs; the hole is zeros; pad and CRC are still on the end
      REQUIRE_EQ(p->payload_length,built->data.n);
      int wrong = 0;
      for(size_t i=0; i < built->data.n; i++){
        bool const hole = i >= per && i < 2 * per;
        wrong += p->payload[i] != (hole ? 0 : built->data.v[i]);
      }
      CHECK_EQ(wrong,0);
      CHECK_EQ(col_stats(c)->packets_incomplete,1);
      CHECK_EQ(col_stats(c)->packets_complete,0);
    }
  }
}

// DmrDataPacket, MissingLastBlockEndsByTimeoutFlushOrNextBurst
static void test_DmrDataPacket_MissingLastBlockEndsByTimeoutFlushOrNextBurst(void){
  struct mt rng;
  mt_seed(&rng,17);
  struct spec *s = pspec(false,T_34,random_octets(60,&rng));
  struct tbs *bursts = bursts_of(build(s,NULL));
  tbs_resize(bursts,bursts->n - 1);
  {   // flush()
    ctx("flush");
    struct col *c = col_new(NULL);
    col_feed_all(c,bursts);
    CHECK_EQ(c->np,0);
    CHECK(dmr_data_packet_open(c->a));
    col_flush(c);
    REQUIRE_EQ(c->np,1);
    CHECK(!c->p[0].p.complete);
    CHECK_EQ(c->p[0].p.end,DMR_PACKET_FLUSH);
    CHECK(!c->p[0].p.blocks[c->p[0].p.blocks_expected - 1].received);
  }
  {   // the slot's next burst comes after the place of the last block: the packet ends there
    ctx("next burst");
    struct col *c = col_new(NULL);
    col_feed_all(c,bursts);
    col_skip(c,1);
    struct tb idle;
    tb_idle(&idle,&Slot1);
    col_feed(c,&idle);
    REQUIRE_EQ(c->np,1);
    CHECK(!c->p[0].p.complete);
    CHECK_EQ(c->p[0].p.end,DMR_PACKET_ALL_BLOCKS);
  }
  {   // the slot goes quiet; the other slot's bursts carry the clock on
    ctx("timeout on the other slot's clock");
    struct dmr_data_config config = config_default();
    config.timeout_bursts = 4;
    struct col *c = col_new(&config);
    col_feed_all(c,bursts);
    struct maker const slot2 = {2, 5};
    struct tb idle2;
    tb_idle(&idle2,&slot2);
    for(uint64_t i=0; i < 4; i++)
      col_feed_at(c,&idle2,c->period + i);
    CHECK_EQ(c->np,0);  // four quiet periods are within the limit
    for(uint64_t i=4; i < 7; i++)
      col_feed_at(c,&idle2,c->period + i);
    REQUIRE_EQ(c->np,1);
    CHECK(!c->p[0].p.complete);
    CHECK_EQ(c->p[0].p.end,DMR_PACKET_TIMEOUT);
    CHECK_EQ(col_stats(c)->timeouts,1);
  }
  {   // a long gap, then a burst of this slot
    ctx("long gap");
    struct col *c = col_new(NULL);
    col_feed(c,&bursts->v[0]);
    col_feed(c,&bursts->v[1]);
    col_skip(c,40);
    col_feed(c,&bursts->v[2]);
    REQUIRE_EQ(c->np,1);
    CHECK_EQ(c->p[0].p.end,DMR_PACKET_TIMEOUT);
    CHECK_EQ(c->p[0].p.blocks_received,1);
    CHECK_EQ(col_stats(c)->orphan_blocks,1);  // the late block belongs to nothing
  }
}

// DmrDataPacket, MissingBlockWithoutAClock
static void test_DmrDataPacket_MissingBlockWithoutAClock(void){
  struct mt rng;
  mt_seed(&rng,18);
  for(int ci=0; ci < 2; ci++){
    bool const confirmed = ci == 1;
    ctx("%s",confirmed ? "confirmed" : "unconfirmed");
    struct built *built = build(pspec(confirmed,T_34,random_octets(60,&rng)),NULL);
    struct tbs *bursts = bursts_of(built);
    REQUIRE_EQ(built->nblocks,4);

    struct col *c = col_new(NULL);
    for(int i=0; i < bursts->n; i++){
      if(i == 2)
        continue;  // block 1 lost
      struct dmr_burst b;
      as_sink_burst(&bursts->v[i],0,&b);
      b.dibit_clock = 0;
      col_burst(c,&b);
    }
    if(confirmed){
      REQUIRE_EQ(c->np,1);  // serial 3 is the last place
      struct dmr_data_packet const *p = &c->p[0].p;
      CHECK(!p->complete);
      CHECK(p->blocks[0].received);
      CHECK(!p->blocks[1].received);
      CHECK(p->blocks[2].received);
      CHECK(p->blocks[3].received);
      CHECK_EQ(p->blocks[3].serial,3);
    } else {
      CHECK_EQ(c->np,0);
      col_flush(c);
      REQUIRE_EQ(c->np,1);
      CHECK(!c->p[0].p.complete);
      CHECK_EQ(c->p[0].p.blocks_received,3);
    }
  }
}

// DmrDataPacket, NewHeaderInterruptsAnUnfinishedPacket
static void test_DmrDataPacket_NewHeaderInterruptsAnUnfinishedPacket(void){
  struct mt rng;
  mt_seed(&rng,19);
  struct spec *first = pspec(false,T_HALF,random_octets(40,&rng));
  struct spec *second = pspec(true,T_34,random_octets(25,&rng));
  second->source = 4242;
  struct tbs *a = bursts_of(build(first,NULL));
  REQUIRE_EQ(a->n,5);
  tbs_resize(a,3);  // header and two of four blocks

  struct col *c = col_new(NULL);
  col_feed_all(c,a);
  col_feed_all(c,bursts_of(build(second,NULL)));
  REQUIRE_EQ(c->np,2);
  CHECK(!c->p[0].p.complete);
  CHECK_EQ(c->p[0].p.end,DMR_PACKET_NEW_HEADER);
  CHECK_EQ(c->p[0].p.blocks_received,2);
  CHECK_EQ(c->p[0].p.blocks_expected,4);
  CHECK_EQ(c->p[0].p.source,0x2F9B21);
  CHECK(c->p[1].p.complete);
  CHECK_EQ(c->p[1].p.source,4242);
  CHECK_PAYLOAD(&c->p[1].p,&second->payload);
}

// DmrDataPacket, RepeatedHeader
static void test_DmrDataPacket_RepeatedHeader(void){
  struct mt rng;
  mt_seed(&rng,20);
  struct spec *s = pspec(false,T_HALF,random_octets(20,&rng));
  struct tbs *bursts = bursts_of(build(s,NULL));
  tbs_insert(bursts,0,&bursts->v[0]);
  struct col *c = col_new(NULL);
  col_feed_all(c,bursts);
  REQUIRE_EQ(c->np,1);
  CHECK(c->p[0].p.complete);
  CHECK_PAYLOAD(&c->p[0].p,&s->payload);
  CHECK_EQ(c->nh,2);
  CHECK_EQ(col_stats(c)->repeated_headers,1);
}

// DmrDataPacket, EncryptedPacketIsMarkedAndUntouched
static void test_DmrDataPacket_EncryptedPacketIsMarkedAndUntouched(void){
  struct mt rng;
  mt_seed(&rng,21);
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    for(int ci=0; ci < 2; ci++){
      bool const confirmed = ci == 1;
      ctx("rate %s %s",t_rate_name(rate),confirmed ? "confirmed" : "unconfirmed");
      struct spec *s = pspec(confirmed,rate,random_octets(45,&rng));
      s->has_second = true;
      s->second = motorola_encryption_header(4,0x21,0x37,0x89ABCDEF,0x10);
      struct built *built = build(s,NULL);

      struct col *c = col_new(NULL);
      col_feed_all(c,bursts_of(built));
      REQUIRE_EQ(c->nh,2);
      CHECK_EQ(c->h[0].blocks_to_follow,built->nblocks + 1);  // the second header counts
      CHECK_EQ(c->h[1].kind,DMR_DH_MOTOROLA_ENCRYPTION);
      REQUIRE_EQ(c->np,1);
      struct dmr_data_packet const *p = &c->p[0].p;
      CHECK(p->encrypted);
      CHECK_EQ(p->encryption_mfid,0x10);
      CHECK_EQ(p->algorithm,0x21);
      CHECK_EQ(p->key_id,0x37);
      CHECK_EQ(p->iv,0x89ABCDEF);
      CHECK(p->has_second_header);
      CHECK_EQ(p->blocks_expected,built->nblocks);
      CHECK_EQ(p->blocks_received,p->blocks_expected);
      // The payload is the block data exactly as received: nothing removed, nothing interpreted
      CHECK(!p->payload_trimmed);
      CHECK_PAYLOAD(p,&built->data);
      // No IP / UDP split of an encrypted packet, even though this one's SAP says IP
      struct dmr_ip_udp ip;
      dmr_ip_udp_split_packet(&ip,p);
      CHECK(!ip.ipv4);
      CHECK(!ip.udp);
      char const *text = pdesc(p);
      CHECK_HAS(text,"ENCRYPTED");
      CHECK_HAS(text,"key=55");
    }
  }
  ctx("hytera");
  // Hytera: algorithm 2 marks it; algorithm 0 does not, and that packet is trimmed like any other
  struct spec *s = pspec(false,T_HALF,random_octets(30,&rng));
  s->has_second = true;
  s->second = hytera_encryption_header(10,0x02,0x05,0x11223344);
  struct col *c = col_new(NULL);
  col_feed_all(c,bursts_of(build(s,NULL)));
  REQUIRE_EQ(c->np,1);
  CHECK(c->p[0].p.encrypted);
  CHECK_EQ(c->p[0].p.encryption_mfid,0x68);
  CHECK_EQ(c->p[0].p.iv,0x11223344);

  s->second = hytera_encryption_header(10,0x00,0,0);
  struct col *clear = col_new(NULL);
  col_feed_all(clear,bursts_of(build(s,NULL)));
  REQUIRE_EQ(clear->np,1);
  CHECK(!clear->p[0].p.encrypted);
  CHECK(clear->p[0].p.complete);
  CHECK_PAYLOAD(&clear->p[0].p,&s->payload);
}

// DmrDataPacket, MnisSecondHeader
static void test_DmrDataPacket_MnisSecondHeader(void){
  struct mt rng;
  mt_seed(&rng,22);
  struct spec *s = pspec(true,T_34,random_octets(33,&rng));
  s->sap = 9;
  s->has_second = true;
  s->second = mnis_header(0x01,0x33,0x0102,0x0A,0x0B,0x0C);
  struct col *c = col_new(NULL);
  col_feed_all(c,bursts_of(build(s,NULL)));
  REQUIRE_EQ(c->np,1);
  struct dmr_data_packet const *p = &c->p[0].p;
  CHECK(p->complete);
  CHECK(!p->encrypted);
  CHECK(p->has_second_header);
  CHECK_EQ(p->second_header.kind,DMR_DH_MOTOROLA_MNIS);
  CHECK_EQ(p->second_header.mnis_application_type,0x33);
  uint8_t const prefix[3] = {0x0A, 0x0B, 0x0C};
  CHECK_MEM(p->second_header.mnis_prefix,3,prefix,3);
  CHECK_PAYLOAD(p,&s->payload);
  CHECK_EQ(p->sap,9);
}

// DmrDataPacket, HeaderOnlyAndOrphans
static void test_DmrDataPacket_HeaderOnlyAndOrphans(void){
  struct col *c = col_new(NULL);
  struct short_fields status;
  short_fields_init(&status);
  status.source = 11;
  status.destination = 22;
  status.status = 99;
  struct tb t;
  hdr80 h = status_precoded_header(status);
  tb_header(&t,&Slot1,&h);
  col_feed(c,&t);
  h = response_header(4,22,11,0,0,1,2);
  tb_header(&t,&Slot1,&h);
  col_feed(c,&t);
  REQUIRE_EQ(c->nh,2);
  CHECK_EQ(c->h[0].kind,DMR_DH_STATUS_PRECODED);
  CHECK_EQ(c->h[0].status,99);
  CHECK_EQ(c->h[1].kind,DMR_DH_RESPONSE);
  // Each is a packet of its own, all of it in the header (review S7: the packet stream carries them)
  REQUIRE_EQ(c->np,2);
  CHECK_EQ(c->p[0].p.header.kind,DMR_DH_STATUS_PRECODED);
  CHECK_EQ(c->p[0].p.header.status,99);
  CHECK_EQ(c->p[0].p.blocks_expected,0);
  CHECK_EQ(c->p[0].p.payload_length,0);
  CHECK(c->p[0].p.complete);
  CHECK_EQ(c->p[0].p.source,11);
  CHECK_EQ(c->p[1].p.header.kind,DMR_DH_RESPONSE);
  CHECK(c->p[1].p.complete);
  CHECK(!dmr_data_packet_open(c->a));

  // Blocks with no header before them, and a proprietary header with no packet
  struct mt rng;
  mt_seed(&rng,23);
  tb_block(&t,&Slot1,T_HALF,random_octets(12,&rng)->v);
  col_feed(c,&t);
  tb_block(&t,&Slot1,T_34,random_octets(18,&rng)->v);
  col_feed(c,&t);
  h = motorola_encryption_header(4,1,2,3,0x10);
  tb_header(&t,&Slot1,&h);
  col_feed(c,&t);
  CHECK_EQ(c->np,2);
  CHECK_EQ(col_stats(c)->orphan_blocks,2);
  CHECK_EQ(col_stats(c)->orphan_headers,1);

  // A header whose CRC fails starts nothing, and is reported as not valid
  struct pkt_fields f;
  pkt_fields_init(&f);
  h = unconfirmed_header(&f);
  uint8_t info[96];
  with_crc(&h,0xA5A5,info);
  tb_bptc(&t,&Slot1,DMR_DT_DATA_HEADER,info);
  col_feed(c,&t);
  REQUIRE_EQ(c->nh,4);
  CHECK(!c->h[3].valid);
  CHECK_EQ(col_stats(c)->header_failures,1);
  CHECK(!dmr_data_packet_open(c->a));
}

static void tb_csbk(struct tb *t,struct maker const *mk,uint8_t opcode){
  hdr80 const b = csbk_bits(opcode);
  uint8_t info[96];
  with_crc(&b,0xA5A5,info);
  tb_bptc(t,mk,DMR_DT_CSBK,info);
}
static void tb_lc(struct tb *t,struct maker const *mk,enum dmr_data_type type,uint32_t source,uint32_t talkgroup){
  uint8_t const lc[9] = {0x00, 0x00, 0x00, (uint8_t)(talkgroup >> 16), (uint8_t)(talkgroup >> 8), (uint8_t)talkgroup,
                         (uint8_t)(source >> 16), (uint8_t)(source >> 8), (uint8_t)source};
  uint8_t info[96];
  full_lc_info(lc,type == DMR_DT_VOICE_LC_HEADER ? 0x96 : 0x99,info);
  tb_bptc(t,mk,type,info);
}

// DmrDataPacket, InterruptedByOtherBursts
static void test_DmrDataPacket_InterruptedByOtherBursts(void){
  struct mt rng;
  mt_seed(&rng,24);
  struct spec *s = pspec(false,T_HALF,random_octets(40,&rng));
  struct tbs *open = bursts_of(build(s,NULL));
  tbs_resize(open,3);

  struct tb others[3];
  tb_idle(&others[0],&Slot1);
  tb_csbk(&others[1],&Slot1,0);
  tb_lc(&others[2],&Slot1,DMR_DT_VOICE_LC_HEADER,1,2);
  for(int i=0; i < 3; i++){
    ctx("other %d",i);
    struct col *c = col_new(NULL);
    col_feed_all(c,open);
    col_feed(c,&others[i]);
    REQUIRE_EQ(c->np,1);
    CHECK(!c->p[0].p.complete);
    CHECK_EQ(c->p[0].p.end,DMR_PACKET_INTERRUPTED);
  }
  {   // a voice burst
    ctx("voice");
    struct col *c = col_new(NULL);
    col_feed_all(c,open);
    struct dmr_burst voice;
    as_sink_burst(&open->v[0],c->period,&voice);
    voice.kind = DMR_KIND_VOICE_A;
    voice.slot_type_valid = false;
    col_burst(c,&voice);
    REQUIRE_EQ(c->np,1);
    CHECK_EQ(c->p[0].p.end,DMR_PACKET_INTERRUPTED);
  }
  {   // unified single block data is delivered on its own, and also ends the packet
    ctx("usbd");
    struct col *c = col_new(NULL);
    col_feed_all(c,open);
    hdr80 bits = {{0x40}};
    uint8_t info[96];
    usb_info(&bits,info);
    struct tb t;
    tb_bptc(&t,&Slot1,DMR_DT_USB,info);
    col_feed(c,&t);
    REQUIRE_EQ(c->np,1);
    REQUIRE_EQ(c->nu,1);
    CHECK(c->u[0].valid);
    CHECK_EQ(c->u[0].service_type,4);
  }
}

// DmrDataPacket, ConfirmedShortDataHasConfirmedBlocks
static void test_DmrDataPacket_ConfirmedShortDataHasConfirmedBlocks(void){
  struct mt rng;
  mt_seed(&rng,38);
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    for(int di=0; di < 2; di++){
      bool const defined = di == 1;
      for(int ci=0; ci < 2; ci++){
        bool const confirmed = ci == 1;
        ctx("%s %s rate %s",defined ? "defined" : "raw",confirmed ? "confirmed" : "unconfirmed",t_rate_name(rate));
        struct spec *s = pspec(confirmed,rate,random_octets(37,&rng));
        s->destination = 600;
        s->source = 700;
        struct short_fields f;
        short_fields_init(&f);
        f.defined_format = 2;
        f.source_port = 1;
        f.destination_port = 4;
        struct built *built = built_new();
        build_short_packet(built,s,f,defined,NULL);
        struct col *c = col_new(NULL);
        col_feed_all(c,bursts_of(built));
        REQUIRE_EQ(c->np,1);
        struct dmr_data_packet const *p = &c->p[0].p;
        CHECK_EQ(p->header.kind,defined ? DMR_DH_DEFINED_SHORT_DATA : DMR_DH_RAW_SHORT_DATA);
        CHECK_EQ(p->header.response_requested,confirmed);
        CHECK_EQ(p->confirmed,confirmed);
        CHECK(p->crc_ok);
        CHECK(p->complete);
        CHECK_EQ(p->blocks_good,built->nblocks);
        CHECK_PAYLOAD(p,&s->payload);
        CHECK_EQ(p->sap,10);
      }
    }
  }
}

// DmrDataPacket, ShortDataUdtAndResponse
static void with_crc32(oct *body){
  uint8_t crc[4];
  t_crc32(body->v,body->n,NULL,crc);
  oct_add(body,crc,4);
}
static void test_DmrDataPacket_ShortDataUdtAndResponse(void){
  struct mt rng;
  mt_seed(&rng,25);
  // Raw short data: 2 blocks = 24 octets = 20 of data and padding + CRC-32. 107 data bits, 53 pad bits
  for(int di=0; di < 2; di++){
    bool const defined = di == 1;
    ctx("%s",defined ? "defined" : "raw");
    oct *body = random_octets(20,&rng);
    body->v[13] &= 0xE0;  // bits 107.. are padding
    for(size_t i=14; i < 20; i++)
      body->v[i] = 0;
    struct short_fields f;
    short_fields_init(&f);
    f.appended_blocks = 2;
    f.source = 501;
    f.destination = 502;
    f.bit_padding = 53;
    f.source_port = 2;
    f.destination_port = 6;
    f.defined_format = 3;
    struct col *c = col_new(NULL);
    hdr80 const h = defined ? defined_short_header(&f) : raw_short_header(&f);
    struct tb t;
    tb_header(&t,&Slot1,&h);
    col_feed(c,&t);
    oct *all = oct_new();
    oct_cat(all,body);
    with_crc32(all);
    struct tbs *blocks = tbs_new();
    half_rate_blocks(blocks,all);
    col_feed_all(c,blocks);
    REQUIRE_EQ(c->np,1);
    struct dmr_data_packet const *p = &c->p[0].p;
    CHECK(p->complete);
    CHECK_EQ(p->header.kind,defined ? DMR_DH_DEFINED_SHORT_DATA : DMR_DH_RAW_SHORT_DATA);
    CHECK(!p->confirmed);
    CHECK_EQ(p->payload_bits,107);
    REQUIRE_EQ(p->payload_length,14);
    CHECK_MEM(p->payload,p->payload_length,body->v,14);
    CHECK_EQ(p->sap,10);
  }

  // A response with one block of selective-retry flags
  {
    ctx("response");
    oct *body = random_octets(8,&rng);
    struct col *c = col_new(NULL);
    hdr80 const h = response_header(4,7,8,1,2,0,5);
    struct tb t;
    tb_header(&t,&Slot1,&h);
    col_feed(c,&t);
    oct *all = oct_new();
    oct_cat(all,body);
    with_crc32(all);
    struct tbs *blocks = tbs_new();
    half_rate_blocks(blocks,all);
    col_feed_all(c,blocks);
    REQUIRE_EQ(c->np,1);
    CHECK(c->p[0].p.complete);
    CHECK_EQ(c->p[0].p.header.kind,DMR_DH_RESPONSE);
    CHECK_PAYLOAD(&c->p[0].p,body);
  }

  // UDT: three appended blocks ending in a CRC-16 (CRC-CCITT, no mask: an assumption), 5 pad nibbles
  {
    ctx("udt");
    oct *body = random_octets(34,&rng);
    uint8_t bits[34 * 8];
    octets_to_bits(body->v,body->n,bits);
    uint16_t const crc = t_crc_ccitt(bits,(int)(8 * body->n));
    oct *all = oct_new();
    oct_cat(all,body);
    oct_put(all,(uint8_t)(crc >> 8));
    oct_put(all,(uint8_t)crc);
    struct udt_fields f;
    udt_fields_init(&f);
    f.source = 9001;
    f.destination = 9002;
    f.format = 4;
    f.appended_blocks = 3;
    f.pad_nibbles = 5;
    f.opcode = 0x0A;
    hdr80 const h = udt_header(&f);
    struct tb t;
    tb_header(&t,&Slot1,&h);
    struct col *c = col_new(NULL);
    col_feed(c,&t);
    struct tbs *blocks = tbs_new();
    half_rate_blocks(blocks,all);
    col_feed_all(c,blocks);
    REQUIRE_EQ(c->np,1);
    struct dmr_data_packet const *p = &c->p[0].p;
    CHECK(p->complete);
    CHECK(p->crc_checked);
    CHECK_EQ(p->udt_crc_observed_mask,0x0000);
    CHECK_EQ(p->header.kind,DMR_DH_UDT);
    CHECK_EQ(p->blocks_expected,3);
    CHECK_EQ(p->payload_bits,34u * 8u - 20u);
    REQUIRE_EQ(p->payload_length,32);
    CHECK_MEM(p->payload,p->payload_length,body->v,32);

    // With another mask on the CRC the packet is not complete, and the mask it used is reported
    all->v[all->n - 2] ^= 0xA5;
    all->v[all->n - 1] ^= 0xA5;
    struct col *masked = col_new(NULL);
    col_feed(masked,&t);
    blocks = tbs_new();
    half_rate_blocks(blocks,all);
    col_feed_all(masked,blocks);
    REQUIRE_EQ(masked->np,1);
    CHECK(!masked->p[0].p.complete);
    CHECK_EQ(masked->p[0].p.udt_crc_observed_mask,0xA5A5);
  }
}

// DmrDataPacket, IpUdpPacketEndToEnd
static void test_DmrDataPacket_IpUdpPacketEndToEnd(void){
  // IPv4 + UDP to port 4001 (Motorola LRRP), built by hand; checksums as RFC 791 / 768
  oct *datagram = oct_new();
  OCT_ADD(datagram,0x45,0x00,0x00,0x25,0x00,0x07,0x00,0x00,0x40,0x11,0x00,0x00,0x0C,0x2F,
          0x9B,0x21,0x0D,0x00,0xC0,0xFE,0x0F,0xA1,0x0F,0xA1,0x00,0x11,0x00,0x00,
          0x0D,0x07,0x22,0x04,0x00,0x00,0x00,0x01,0x51);
  uint32_t sum = 0;
  for(size_t i=0; i < 20; i += 2)
    sum += (uint32_t)(datagram->v[i] << 8 | datagram->v[i+1]);
  while(sum >> 16)
    sum = (sum & 0xFFFFu) + (sum >> 16);
  datagram->v[10] = (uint8_t)(~sum >> 8);
  datagram->v[11] = (uint8_t)~sum;

  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    ctx("rate %s",t_rate_name(rate));
    struct col *c = col_new(NULL);
    col_feed_all(c,bursts_of(build(pspec(true,rate,datagram),NULL)));
    REQUIRE_EQ(c->np,1);
    REQUIRE(c->p[0].p.complete);
    struct dmr_ip_udp ip;
    dmr_ip_udp_split_packet(&ip,&c->p[0].p);
    REQUIRE(ip.ipv4);
    REQUIRE(ip.udp);
    CHECK_EQ(ip.source_address,0x0C2F9B21);
    CHECK_EQ(ip.destination_address,0x0D00C0FE);
    CHECK_EQ(ip.source_port,4001);
    CHECK_EQ(ip.destination_port,4001);
    CHECK(!ip.udp_checksum_present);
    REQUIRE_EQ(ip.payload_length,9);
    CHECK_EQ(c->p[0].p.payload[ip.payload_offset],0x0D);
    CHECK_EQ(c->p[0].p.payload[ip.payload_offset + 8],0x51);
  }
  ctx("incomplete");
  // An incomplete packet is not split
  struct built *built = build(pspec(false,T_HALF,datagram),NULL);
  built->blocks[1][0] ^= 1;
  struct col *c = col_new(NULL);
  col_feed_all(c,bursts_of(built));
  REQUIRE_EQ(c->np,1);
  CHECK(!c->p[0].p.complete);
  struct dmr_ip_udp ip;
  dmr_ip_udp_split_packet(&ip,&c->p[0].p);
  CHECK(!ip.ipv4);
}

// Two slots of one carrier, burst for burst: slot 1's burst k at slot period k, slot 2's 144 dibits later.
// The shorter list is padded with idle bursts, as the C++ cases' stream generator pads an empty slot
static void interleave(struct tbs *out,struct tbs *slot1,struct tbs *slot2,uint8_t color_code){
  struct maker const m1 = {1, color_code};
  struct maker const m2 = {2, color_code};
  struct tb idle;
  while(slot1->n < slot2->n){
    tb_idle(&idle,&m1);
    tbs_push(slot1,&idle);
  }
  while(slot2->n < slot1->n){
    tb_idle(&idle,&m2);
    tbs_push(slot2,&idle);
  }
  for(int i=0; i < slot1->n; i++){
    tbs_push(out,&slot1->v[i]);
    tbs_push(out,&slot2->v[i]);
  }
}
// Feed an interleaved carrier: burst i is at slot period i / 2 of its slot
static void feed_carrier(struct col *c,struct tbs const *carrier,int drop,bool slot_unknown){
  for(int i=0; i < carrier->n; i++){
    if(i == drop)
      continue;
    struct dmr_burst b;
    as_sink_burst(&carrier->v[i],(uint64_t)(i / 2),&b);
    if(slot_unknown)
      b.slot = 0;
    col_burst(c,&b);
  }
}
static struct got const *packet_on_slot(struct col const *c,int slot){
  for(int i=0; i < c->np; i++){
    if(c->p[i].p.slot == slot)
      return &c->p[i];
  }
  return NULL;
}
static int packets_on_slot(struct col const *c,int slot){
  int n = 0;
  for(int i=0; i < c->np; i++)
    n += c->p[i].p.slot == slot;
  return n;
}

// DmrDataPacket, InterleavedWithVoiceAndCsbkOnTheOtherSlot. The C++ case builds the
// carrier with its stream generator (Carrier / SlotScript) and gives every burst to two per-slot
// assemblers; here the bursts are built directly and given to the one per-carrier C assembler
static void test_DmrDataPacket_InterleavedWithVoiceAndCsbkOnTheOtherSlot(void){
  struct mt rng;
  mt_seed(&rng,26);
  struct spec *s1 = pspec(true,T_34,random_octets(100,&rng));
  struct spec *s2 = pspec(false,T_HALF,random_octets(37,&rng));
  s2->source = 777;

  struct maker const m1 = {1, 5};
  struct maker const m2 = {2, 5};
  struct tbs *slot1 = tbs_new();
  struct tbs *slot2 = tbs_new();
  struct tb t;
  for(int i=0; i < 2; i++){
    tb_idle(&t,&m1);
    tbs_push(slot1,&t);
  }
  tbs_packet(slot1,&m1,build(s1,NULL));
  for(int i=0; i < 3; i++){
    tb_idle(&t,&m1);
    tbs_push(slot1,&t);
  }
  for(int i=0; i < 2; i++){
    tb_csbk(&t,&m2,0x3D);
    tbs_push(slot2,&t);
  }
  // A group call 1234 -> 9 of one superframe: voice LC header, voice A-F, terminator
  tb_lc(&t,&m2,DMR_DT_VOICE_LC_HEADER,1234,9);
  tbs_push(slot2,&t);
  for(int k = DMR_KIND_VOICE_A; k <= DMR_KIND_VOICE_F; k++){
    tb_voice(&t,&m2,(enum dmr_kind)k);
    tbs_push(slot2,&t);
  }
  tb_lc(&t,&m2,DMR_DT_TERMINATOR_LC,1234,9);
  tbs_push(slot2,&t);
  tbs_packet(slot2,&m2,build(s2,NULL));
  struct tbs *carrier = tbs_new();
  interleave(carrier,slot1,slot2,5);

  int voice = 0, data = 0;
  for(int i=0; i < carrier->n; i++){
    voice += dmr_is_voice(carrier->v[i].kind);
    data += carrier->v[i].kind == DMR_KIND_DATA;
  }
  CHECK_EQ(voice,6);
  CHECK(data > 20);

  struct col *c = col_new(NULL);
  feed_carrier(c,carrier,-1,false);
  REQUIRE_EQ(packets_on_slot(c,1),1);
  struct got const *g1 = packet_on_slot(c,1);
  CHECK(g1->p.complete);
  CHECK_EQ(g1->p.slot,1);
  CHECK_PAYLOAD(&g1->p,&s1->payload);
  int headers1 = 0;
  for(int i=0; i < c->nh; i++)
    headers1 += c->h[i].slot == 1;
  CHECK_EQ(headers1,1);

  REQUIRE_EQ(packets_on_slot(c,2),1);
  struct got const *g2 = packet_on_slot(c,2);
  CHECK(g2->p.complete);
  CHECK_EQ(g2->p.slot,2);
  CHECK_EQ(g2->p.source,777);
  CHECK_PAYLOAD(&g2->p,&s2->payload);
  CHECK_EQ(dmr_data_get_stats(c->a,1)->orphan_blocks,0);
  CHECK_EQ(dmr_data_get_stats(c->a,2)->orphan_blocks,0);

  // The same bursts with no slot known (all to slot state 0) mix: at most one comes out complete
  struct col *mixed = col_new(NULL);
  feed_carrier(mixed,carrier,-1,true);
  int complete = 0;
  for(int i=0; i < mixed->np; i++)
    complete += mixed->p[i].p.complete ? 1 : 0;
  CHECK(complete < 2);
}

// DmrDataPacket, PacketsOnBothSlotsAtOnce (stream generator replaced by built bursts)
static void test_DmrDataPacket_PacketsOnBothSlotsAtOnce(void){
  struct mt rng;
  mt_seed(&rng,27);
  struct spec *s1 = pspec(true,T_FULL,random_octets(120,&rng));
  struct spec *s2 = pspec(true,T_34,random_octets(120,&rng));
  struct maker const m1 = {1, 9};
  struct maker const m2 = {2, 9};
  struct tbs *slot1 = tbs_new();
  struct tbs *slot2 = tbs_new();
  tbs_packet(slot1,&m1,build(s1,NULL));
  tbs_packet(slot2,&m2,build(s2,NULL));
  struct tbs *carrier = tbs_new();
  interleave(carrier,slot1,slot2,9);

  struct col *c = col_new(NULL);
  feed_carrier(c,carrier,-1,false);
  REQUIRE_EQ(packets_on_slot(c,1),1);
  REQUIRE_EQ(packets_on_slot(c,2),1);
  struct got const *g1 = packet_on_slot(c,1);
  struct got const *g2 = packet_on_slot(c,2);
  CHECK(g1->p.complete);
  CHECK(g2->p.complete);
  CHECK_PAYLOAD(&g1->p,&s1->payload);
  CHECK_PAYLOAD(&g2->p,&s2->payload);
  CHECK_EQ(g1->p.color_code,9);
}

// DmrDataPacket, DroppedBurstInAStream (stream generator replaced by built bursts)
static void test_DmrDataPacket_DroppedBurstInAStream(void){
  struct mt rng;
  mt_seed(&rng,28);
  struct spec *s = pspec(false,T_HALF,random_octets(55,&rng));
  struct built *built = build(s,NULL);
  struct tbs *slot1 = tbs_new();
  struct tbs *slot2 = tbs_new();
  struct tb t;
  tb_idle(&t,&Slot1);
  tbs_push(slot1,&t);
  tbs_packet(slot1,&Slot1,built);
  struct tbs *carrier = tbs_new();
  interleave(carrier,slot1,slot2,5);

  struct col *c = col_new(NULL);
  int const dropped = 2 * 3;  // slot 1's fourth burst: idle, header, block 0, block 1
  feed_carrier(c,carrier,dropped,false);
  REQUIRE_EQ(c->np,1);
  struct dmr_data_packet const *p = &c->p[0].p;
  CHECK(!p->complete);
  REQUIRE_EQ(p->blocks_expected,built->nblocks);
  CHECK(!p->blocks[1].received);
  int wrong = 0;
  for(size_t i=0; i < built->data.n; i++)
    wrong += p->payload[i] != ((i >= 12 && i < 24) ? 0 : built->data.v[i]);
  CHECK_EQ(wrong,0);
}

// DmrDataPacket, OtherCrcConventionsAreAConfigChange
static void test_DmrDataPacket_OtherCrcConventionsAreAConfigChange(void){
  struct mt rng;
  mt_seed(&rng,29);
  struct crc_rules rules;
  rules_default(&rules);
  rules.crc9_serial_first = true;  // sdrtrunk's unused checkCRC9 / P25's order
  rules.crc9_mask_half = 0x000;
  rules.crc9_mask_34 = 0x000;
  rules.crc9_mask_full = 0x000;
  rules.crc32_swap = false;
  rules.crc32_invert = true;
  rules.crc32_lsb_first = false;

  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    ctx("rate %s",t_rate_name(rate));
    struct spec *s = pspec(true,rate,random_octets(70,&rng));
    struct tbs *bursts = bursts_of(build(s,&rules));

    struct col *standard = col_new(NULL);
    col_feed_all(standard,bursts);
    REQUIRE_EQ(standard->np,1);
    struct dmr_data_packet const *bad = &standard->p[0].p;
    CHECK(!bad->complete);
    CHECK_EQ(bad->blocks_good,0);  // every CRC-9 fails
    // The evidence a capture would give: read serial-first, stored XOR remainder is the same in every
    // block (here 0x1FF: complemented, no mask); read data-first it is different each time
    bool data_first_varies = false;
    for(int b=0; b < bad->blocks_expected; b++){
      CHECK_EQ(bad->blocks[b].crc9_observed_serial_first,0x1FF);
      data_first_varies = data_first_varies || bad->blocks[b].crc9_observed_data_first != bad->blocks[0].crc9_observed_data_first;
    }
    CHECK(data_first_varies);

    struct dmr_data_config config = config_default();
    config.crc.crc9_serial_first = true;
    config.crc.crc9_mask[0] = config.crc.crc9_mask[1] = config.crc.crc9_mask[2] = 0;
    config.crc.crc32_swap_octet_pairs = false;
    config.crc.crc32_complement = true;
    config.crc.crc32_lsb_first = false;
    struct col *other = col_new(&config);
    col_feed_all(other,bursts);
    REQUIRE_EQ(other->np,1);
    CHECK(other->p[0].p.complete);
    CHECK_PAYLOAD(&other->p[0].p,&s->payload);
    // The straight, most-significant-first reading gives all ones (complemented)
    CHECK_EQ(other->p[0].p.crc32_observed.straight_msb_first,0xFFFFFFFFu);
    CHECK_NE(other->p[0].p.crc32_observed.swapped_lsb_first,0);
  }
  ctx("crc32 only");
  // The CRC-32 alone built another way, on an unconfirmed packet
  struct crc_rules crc32_only;
  rules_default(&crc32_only);
  crc32_only.crc32_swap = false;
  struct spec *s = pspec(false,T_HALF,random_octets(31,&rng));
  struct col *c = col_new(NULL);
  col_feed_all(c,bursts_of(build(s,&crc32_only)));
  REQUIRE_EQ(c->np,1);
  CHECK(!c->p[0].p.complete);
  CHECK_EQ(c->p[0].p.crc32_observed.straight_lsb_first,0);  // which reading fits is in the packet
  CHECK_HAS(pdesc(&c->p[0].p),"observed");
}

// A burst of noise that the sink took for a data burst of this type
static void noise_burst(struct dmr_burst *b,enum dmr_data_type type,uint8_t slot,uint64_t period,struct mt *rng){
  dmr_burst_init(b);
  b->slot = slot;
  b->kind = DMR_KIND_DATA;
  b->mode = DMR_STATION_BS;
  b->sync = DMR_SYNC_BS_DATA;
  b->slot_type_valid = true;
  b->data_type = type;
  b->color_code = 5;
  b->dibit_clock = 1000 + period * 288u;
  b->timestamp_us = b->dibit_clock * 1000000ull / 4800u;
  struct gaussf gauss = {false, 0.0f};  // a fresh distribution per burst, as in the C++ cases
  for(int k=0; k < 132; k++){
    float const x = 2.5f * gaussf_next(&gauss,rng);
    float const mag = fabsf(x);
    b->bits[2 * k] = x < 0.0f ? 1 : 0;
    b->bits[2 * k + 1] = mag > 2.0f ? 1 : 0;
    b->confidence[2 * k] = fminf(mag,1.0f);
    b->confidence[2 * k + 1] = fminf(fabsf(mag - 2.0f),1.0f);
  }
}

// A 4FSK channel over a whole burst: per-bit confidences
static void fsk_channel(struct dmr_burst *b,float sigma,struct mt *rng,bool with_confidence){
  struct gaussf gauss = {false, 0.0f};  // a fresh distribution per burst, as in the C++ cases
  for(int k=0; k < 132; k++){
    if(k >= 49 && k < 83)
      continue;  // the slot type and sync: the sink has decoded those
    unsigned const dibit = (unsigned)(b->bits[2 * k] << 1) | b->bits[2 * k + 1];
    float const level = dibit == 1 ? 3.0f : dibit == 0 ? 1.0f : dibit == 2 ? -1.0f : -3.0f;
    float const x = level + sigma * gaussf_next(&gauss,rng);
    float const mag = fabsf(x);
    b->bits[2 * k] = x < 0.0f ? 1 : 0;
    b->bits[2 * k + 1] = mag > 2.0f ? 1 : 0;
    b->confidence[2 * k] = with_confidence ? fminf(mag,1.0f) : 1.0f;
    b->confidence[2 * k + 1] = with_confidence ? fminf(fabsf(mag - 2.0f),1.0f) : 1.0f;
  }
}

// DmrDataPacket, PureNoiseMakesNoPackets
static void test_DmrDataPacket_PureNoiseMakesNoPackets(void){
  int const bursts = 8000;
  struct mt rng;
  mt_seed(&rng,30);
  enum dmr_data_type const types[] = {DMR_DT_DATA_HEADER, DMR_DT_RATE12_DATA, DMR_DT_RATE34_DATA, DMR_DT_RATE1_DATA};
  struct col *c = col_new(NULL);
  for(int i=0; i < bursts; i++){
    struct dmr_burst b;
    noise_burst(&b,types[i % 4],1,(uint64_t)i,&rng);
    col_burst(c,&b);
  }
  col_flush(c);
  int valid_headers = 0;
  for(int i=0; i < c->nh; i++)
    valid_headers += c->h[i].valid ? 1 : 0;
  printf("[data] %d noise bursts with a valid slot type (%d as headers, %d each as rate 1/2, 3/4, 1 blocks): "
         "%d valid headers, %d packets\n",bursts,bursts / 4,bursts / 4,valid_headers,c->np);
  CHECK_EQ(valid_headers,0);
  CHECK_EQ(c->np,0);
  CHECK_EQ(col_stats(c)->header_failures,bursts / 4);
  CHECK_EQ(col_stats(c)->orphan_blocks,3 * bursts / 4);
}

// DmrDataPacket, NoiseBlocksAfterARealHeaderAreNeverComplete
static void test_DmrDataPacket_NoiseBlocksAfterARealHeaderAreNeverComplete(void){
  int const trials = 150;
  struct mt rng;
  mt_seed(&rng,31);
  int delivered = 0, complete = 0, crc9_passes = 0, blocks = 0;
  for(int ri=0; ri < 3; ri++){
    enum trate const rate = Rates[ri];
    for(int ci=0; ci < 2; ci++){
      bool const confirmed = ci == 1;
      for(int trial=0; trial < trials; trial++){
        size_t const mark = arena_mark();
        struct built *built = build(pspec(confirmed,rate,random_octets(30,&rng)),NULL);
        struct col *c = col_new(NULL);
        struct tb t;
        tb_header(&t,&Slot1,&built->header);
        col_feed(c,&t);
        for(int b=0; b < built->nblocks; b++){
          struct dmr_burst nb;
          noise_burst(&nb,t_block_type(rate),1,c->period++,&rng);
          col_burst(c,&nb);
        }
        col_flush(c);
        for(int i=0; i < c->np; i++){
          struct dmr_data_packet const *p = &c->p[i].p;
          delivered++;
          if(p->complete)
            complete++;
          for(int b=0; b < p->blocks_expected; b++){
            if(!p->blocks[b].received)
              continue;
            blocks++;
            if(confirmed && p->blocks[b].crc9_ok)
              crc9_passes++;
          }
        }
        arena_release(mark);
      }
    }
  }
  printf("[data] real header + noise blocks: %d packets delivered, %d complete; %d noise blocks, %d passed a "
         "CRC-9 (about 1 in 512 of the confirmed half is chance)\n",delivered,complete,blocks,crc9_passes);
  CHECK_EQ(delivered,6 * trials);
  CHECK_EQ(complete,0);
}

// DmrDataPacket, NoisyChannelCompleteMeansExact
static void test_DmrDataPacket_NoisyChannelCompleteMeansExact(void){
  int const packets = 60;
  float const sigma = 0.5f;  // about 3.5% dibit errors
  printf("[data] %d confirmed packets of 4-5 blocks per rate, 4FSK noise sigma %.2f: complete with "
         "confidences / with hard decisions\n",packets,(double)sigma);
  enum trate const rates[2] = {T_HALF, T_34};
  for(int ri=0; ri < 2; ri++){
    enum trate const rate = rates[ri];
    ctx("rate %s",t_rate_name(rate));
    int complete_soft = 0, complete_hard = 0, wrong = 0;
    for(int soft=0; soft < 2; soft++){
      struct mt rng;
      mt_seed(&rng,32);  // the same packets and the same noise both times
      for(int n=0; n < packets; n++){
        size_t const mark = arena_mark();
        struct spec *s = pspec(true,rate,random_octets(rate == T_HALF ? 40 : 70,&rng));
        struct tbs *bursts = bursts_of(build(s,NULL));
        struct col *c = col_new(NULL);
        for(int i=0; i < bursts->n; i++){
          struct dmr_burst b;
          as_sink_burst(&bursts->v[i],c->period++,&b);
          fsk_channel(&b,sigma,&rng,soft == 1);
          col_burst(c,&b);
        }
        col_flush(c);
        for(int i=0; i < c->np; i++){
          struct dmr_data_packet const *p = &c->p[i].p;
          if(!p->complete)
            continue;
          if(soft == 1)
            complete_soft++;
          else
            complete_hard++;
          if(!mem_eq(p->payload,p->payload_length,s->payload.v,s->payload.n))
            wrong++;
        }
        arena_release(mark);
      }
    }
    printf("[data]   rate %s: %d / %d with confidences, %d / %d hard, %d complete but wrong\n",t_rate_name(rate),
           complete_soft,packets,complete_hard,packets,wrong);
    CHECK_EQ(wrong,0);
    CHECK(complete_soft >= complete_hard);
    CHECK(complete_soft > packets / 2);
  }
}

// DmrDataPacket, DescribeHasNoPayload
static void test_DmrDataPacket_DescribeHasNoPayload(void){
  oct *payload = oct_new();
  for(int i=0; i < 40; i++)
    oct_put(payload,0xEE);
  struct spec *s = pspec(true,T_34,payload);
  s->group = true;
  struct col *c = col_new(NULL);
  col_feed_all(c,bursts_of(build(s,NULL)));
  REQUIRE_EQ(c->np,1);
  char const *text = pdesc(&c->p[0].p);
  CHECK_HAS(text,"[DMR data] slot=1 packet confirmed rate=3/4 src=3119905 dst=TG 49406 sap=4(IP)");
  CHECK_HAS(text,"COMPLETE");
  CHECK_HAS(text,"crc=ok");
  CHECK_HAS(text,"len=40");
  CHECK_LACKS(text,"EEEE");
  CHECK_LACKS(text,"INCOMPLETE");
}

// =====================================================================================================
// ---- Application dispatch
// =====================================================================================================

#define HYTERA(m) ((m)->body == DMR_APP_BODY_HYTERA ? &(m)->u.hytera : NULL)
#define TEXT(m) ((m)->body == DMR_APP_BODY_SHORT_TEXT ? &(m)->u.short_text : NULL)
#define LRRP(m) ((m)->body == DMR_APP_BODY_LRRP ? &(m)->u.lrrp : NULL)
#define ARS(m) ((m)->body == DMR_APP_BODY_ARS ? &(m)->u.ars : NULL)
#define TMS(m) ((m)->body == DMR_APP_BODY_TMS ? &(m)->u.tms : NULL)

static oct *ascii(char const *s){
  oct *o = oct_new();
  oct_str(o,s);
  return o;
}
static oct *octs(uint8_t const *p,size_t n){
  oct *o = oct_new();
  oct_add(o,p,n);
  return o;
}
#define OCTS(...) octs((uint8_t const[]){__VA_ARGS__},sizeof((uint8_t const[]){__VA_ARGS__}))
static oct *utf16(u16ch const *s,bool little_endian){
  oct *o = oct_new();
  oct_utf16(o,s,little_endian);
  return o;
}
static oct *packed7(char const *s){
  oct *o = oct_new();
  pack7(o,s);
  return o;
}

static double const K_latitude = 47.606209;
static double const K_longitude = -122.332071;

static oct *location_message(void){
  oct *t = oct_new();
  uint8_t const id[4] = {0x00, 0x00, 0x00, 0x01};
  lrrp_request_id(t,id,4);
  lrrp_time(t,2026,11,22,14,5,9);
  lrrp_point(t,0x66,K_latitude,K_longitude);
  oct *m = oct_new();
  lrrp(m,0x0D,t);
  return m;
}

// A complete, clear packet made by hand (not through the assembler)
static void hand_packet_into(struct dmr_data_packet *p,uint8_t sap,uint8_t const *payload,size_t n,enum dmr_data_header_kind kind){
  memset(p,0,sizeof *p);
  p->slot = 1;
  p->header.valid = true;
  p->header.kind = kind;
  p->header.sap = sap;
  p->source = K_SOURCE;
  p->destination = K_DESTINATION;
  p->sap = sap;
  p->complete = true;
  p->crc_checked = true;
  p->crc_ok = true;
  memcpy(p->payload,payload,n);
  p->payload_length = n;
  p->payload_bits = 8 * n;
  p->payload_trimmed = true;
}
static struct dmr_data_packet *hand_packet(uint8_t sap,oct const *payload,enum dmr_data_header_kind kind){
  struct dmr_data_packet *p = tmalloc(sizeof *p);
  hand_packet_into(p,sap,payload->v,payload->n,kind);
  return p;
}

static bool looks_valid(struct dmr_data_message const *m){ return m->status != DMR_APP_IDENTIFIED; }

static oct *sms(uint16_t encoding,oct const *payload){
  oct *o = oct_new();
  hytera_sms(o,encoding,payload);
  return o;
}
static struct tbs *short_bursts(bool defined,unsigned format,oct const *data,size_t bits){
  struct tbs *l = tbs_new();
  short_data_bursts(l,defined,format,data,bits,10);
  return l;
}
static struct tbs *udt_of(unsigned format,oct const *data,size_t bits,bool supplementary){
  struct tbs *l = tbs_new();
  udt_bursts(l,format,data,bits,supplementary);
  return l;
}
static oct *udp(uint16_t sport,uint16_t dport,oct const *payload,bool checksum){
  oct *o = oct_new();
  udp_datagram(o,sport,dport,payload,checksum);
  return o;
}

// DmrDataAppsHytera, SmsEncodings
static void test_DmrDataAppsHytera_SmsEncodings(void){
  // 16-bit Unicode, big-endian with no mark (sdrtrunk's reading)
  {
    ctx("utf-16");
    struct dmr_data_packet const *packet = hytera_packet_of(sms(7,utf16(u"Ladder 2 on scene é",false)),9);
    REQUIRE(packet->complete);
    REQUIRE(!packet->encrypted);
    struct dmr_data_message const *m = classify(packet,NULL);
    CHECK_EQ(m->kind,DMR_APP_HYTERA_SMS);
    CHECK_EQ(dmr_app_family_of(m->kind),DMR_APP_FAMILY_TEXT);
    CHECK_EQ(m->status,DMR_APP_PARSED);
    struct dmr_hytera const *h = HYTERA(m);
    REQUIRE(h != NULL);
    CHECK_EQ(h->form,DMR_HYTERA_SMS);
    CHECK_EQ(h->message_length,48);
    CHECK_EQ(h->message_flags,0x1234);
    REQUIRE(h->has_message_id);
    CHECK_EQ(h->message_id,77);
    CHECK_EQ(h->source_id,K_SOURCE);
    CHECK_EQ(h->destination_id,K_DESTINATION);
    CHECK(!dmr_hytera_destination_is_ip(h));
    REQUIRE(h->has_text);
    CHECK_EQ(h->text_encoding,DMR_TEXT_UTF16BE);
    CHECK_TEXT(&h->text,"Ladder 2 on scene \xC3\xA9");
  }
  // A byte order mark turns it round
  {
    ctx("bom");
    oct *text = OCTS(0xFF,0xFE);
    oct_cat(text,utf16(u"hi",true));
    struct dmr_data_message const *m = classify(hytera_packet_of(sms(7,text),9),NULL);
    struct dmr_hytera const *h = HYTERA(m);
    REQUIRE(h != NULL);
    CHECK_EQ(h->text_encoding,DMR_TEXT_UTF16LE);
    CHECK_TEXT(&h->text,"hi");
  }
  // ISO 8-bit and ISO 7-bit
  {
    ctx("iso8");
    struct dmr_data_message const *m = classify(hytera_packet_of(sms(4,ascii("Caf\xE9 12")),9),NULL);
    struct dmr_hytera const *h = HYTERA(m);
    REQUIRE(h != NULL);
    CHECK_EQ(h->status,DMR_APP_PARSED);
    CHECK_TEXT(&h->text,"Caf\xC3\xA9 12");
  }
  {
    ctx("iso7");
    struct dmr_data_message const *m = classify(hytera_packet_of(sms(3,packed7("SEVENBIT")),9),NULL);
    struct dmr_hytera const *h = HYTERA(m);
    REQUIRE(h != NULL);
    CHECK_EQ(h->status,DMR_APP_PARSED);
    CHECK_EQ(h->text_encoding,DMR_TEXT_ISO7);
    CHECK_TEXT(&h->text,"SEVENBIT");
  }
  // GBK: named, not transcoded. NMEA GPS: called a location, the payload not parsed
  {
    ctx("gbk");
    oct *gbk = OCTS(0xC4,0xE3,0xBA,0xC3);
    struct dmr_data_message const *m = classify(hytera_packet_of(sms(10,gbk),9),NULL);
    CHECK_EQ(m->kind,DMR_APP_HYTERA_SMS);
    CHECK_EQ(m->status,DMR_APP_PARTIAL);
    struct dmr_hytera const *h = HYTERA(m);
    REQUIRE(h != NULL);
    CHECK(!h->has_text);
    CHECK_MEM(m->payload + h->payload_offset,h->payload_length,gbk->v,gbk->n);
  }
  {
    ctx("nmea");
    struct dmr_data_message const *m = classify(hytera_packet_of(sms(5,ascii("A4736.3725N12219.9243W")),9),NULL);
    CHECK_EQ(m->kind,DMR_APP_HYTERA_LOCATION);
    CHECK_EQ(dmr_app_family_of(m->kind),DMR_APP_FAMILY_LOCATION);
    CHECK_EQ(m->status,DMR_APP_PARTIAL);
    REQUIRE(HYTERA(m) != NULL);
    CHECK(!HYTERA(m)->has_text);
  }
}

// DmrDataAppsHytera, RegistrationOnShortDataSap
static void test_DmrDataAppsHytera_RegistrationOnShortDataSap(void){
  // RRS rides on SAP 10. The destination above 0xFFFFFF is an IP address whose low 24 bits are the radio
  oct *rrs = oct_new();
  hytera_rrs(rrs,0x0A000000u | K_SOURCE);
  struct dmr_data_packet const *packet = packet_of_sap(10,rrs,true,T_34);
  REQUIRE(packet->complete);
  struct dmr_data_message const *m = classify(packet,NULL);
  CHECK_EQ(m->kind,DMR_APP_HYTERA_RRS);
  CHECK_EQ(dmr_app_family_of(m->kind),DMR_APP_FAMILY_REGISTRATION);
  CHECK_EQ(m->status,DMR_APP_PARSED);
  struct dmr_hytera const *h = HYTERA(m);
  REQUIRE(h != NULL);
  CHECK_EQ(h->form,DMR_HYTERA_REGISTRATION);
  CHECK_EQ(h->message_length,11);
  CHECK(dmr_hytera_destination_is_ip(h));
  CHECK_EQ(dmr_hytera_destination_radio(h),K_SOURCE);
  CHECK_HAS(adesc(m),"to=3119905(ip)");
}

// DmrDataAppsHytera, OtherAndDamagedTokens
static void test_DmrDataAppsHytera_OtherAndDamagedTokens(void){
  // Under a Hytera header whose own SAP is short data: named, not parsed (sdrtrunk HyteraShortDataPacket)
  struct dmr_data_message const *short_data = classify(hytera_packet_of(sms(7,utf16(u"x",false)),10),NULL);
  CHECK_EQ(short_data->kind,DMR_APP_HYTERA_DATA);
  CHECK_EQ(short_data->status,DMR_APP_IDENTIFIED);

  // Tokens that are neither form: Hytera data, parsed as tokens
  oct *id = oct_new();
  hytera_id(id,0x0002,12345);
  struct dmr_data_message const *ids = classify(hytera_packet_of(id,9),NULL);
  CHECK_EQ(ids->kind,DMR_APP_HYTERA_DATA);
  CHECK_EQ(ids->status,DMR_APP_PARSED);

  // Not tokens at all
  oct *noise_payload = oct_new();
  for(int i=0; i < 20; i++)
    oct_put(noise_payload,0x5A);
  struct dmr_data_message const *noise = classify(hytera_packet_of(noise_payload,9),NULL);
  CHECK_EQ(noise->kind,DMR_APP_HYTERA_DATA);
  CHECK_EQ(noise->status,DMR_APP_IDENTIFIED);

  // Cut short at every length: an SMS only when all of it is there
  oct *good = sms(7,utf16(u"Ladder 2 on scene",false));
  for(size_t n=2; n < good->n; n++){
    ctx("cut at %zu",n);
    size_t const mark = arena_mark();
    struct dmr_data_packet *p = hand_packet(9,octs(good->v,n),DMR_DH_CONFIRMED);
    p->has_second_header = true;
    p->second_header.valid = true;
    p->second_header.kind = DMR_DH_HYTERA_ENCRYPTION;
    p->second_header.sap = 9;
    struct dmr_data_message const *cut = classify(p,NULL);
    CHECK_NE(cut->kind,DMR_APP_HYTERA_SMS);
    if(HYTERA(cut) != NULL)
      CHECK(!HYTERA(cut)->has_text);
    arena_release(mark);
  }
  ctx("%s","");

  // Values that cannot be: a BCD length with a digit above 9; an encoding token with one octet; a 16-bit
  // text of odd length
  oct *bad_bcd = oct_new();
  oct_cat(bad_bcd,good);
  bad_bcd->v[2] = 0x1A;
  oct *short_encoding = OCTS(0x02,0x01,0x00,0x10,0x00,0x00);
  hytera_token(short_encoding,0x0101,(uint8_t const[]){0x07},1);
  hytera_token(short_encoding,0x0102,(uint8_t const[]){0x00,0x41},2);
  oct *odd_text = sms(7,OCTS(0x00,0x41,0x00));
  oct *const bad[3] = {bad_bcd, short_encoding, odd_text};
  for(int i=0; i < 3; i++){
    ctx("bad %d",i);
    struct dmr_data_message const *m = classify(hytera_packet_of(bad[i],9),NULL);
    CHECK_EQ(m->kind,DMR_APP_HYTERA_DATA);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
  }
  ctx("%s","");

  // An ID that is not four octets is not read as a number; an opcode this code does not know ends the
  // parse with the rest kept. Both Partial
  oct *odd_id = OCTS(0x02,0x00,0x11);
  hytera_token(odd_id,0x0003,(uint8_t const[]){0x01,0x02,0x03},3);
  struct dmr_data_message const *partial_id = classify(packet_of_sap(10,odd_id,true,T_34),NULL);
  CHECK_NE(partial_id->kind,DMR_APP_HYTERA_RRS);  // no destination was read, so it is not a registration
  oct *unknown_opcode = oct_new();
  hytera_rrs(unknown_opcode,K_SOURCE);
  OCT_ADD(unknown_opcode,0x09,0x99,0x01,0x02);
  struct dmr_data_message const *partial = classify(packet_of_sap(10,unknown_opcode,true,T_34),NULL);
  CHECK_EQ(partial->kind,DMR_APP_HYTERA_RRS);
  CHECK_EQ(partial->status,DMR_APP_PARTIAL);
  REQUIRE(HYTERA(partial) != NULL);
  uint8_t const tail[4] = {0x09, 0x99, 0x01, 0x02};
  CHECK_MEM(partial->payload + HYTERA(partial)->unparsed_offset,HYTERA(partial)->unparsed_length,tail,4);
}

// DmrDataAppsShortData, DefinedFormats
static void test_DmrDataAppsShortData_DefinedFormats(void){
  struct { unsigned format; oct *data; size_t bits; enum dmr_text_encoding encoding; char const *text; } const cases[] = {
    {2, packed7("Unit 12 clear"), 7 * 13, DMR_TEXT_ISO7, "Unit 12 clear"},
    {3, ascii("Caf\xE9 open"), 72, DMR_TEXT_ISO8859, "Caf\xC3\xA9 open"},
    {18, ascii("Stra\xC3\x9F" "e 5"), 72, DMR_TEXT_UTF8, "Stra\xC3\x9F" "e 5"},
    {19, utf16(u"BE default",false), 160, DMR_TEXT_UTF16BE, "BE default"},
    {20, utf16(u"big 中",false), 80, DMR_TEXT_UTF16BE, "big \xE4\xB8\xAD"},
    {21, utf16(u"little 中",true), 128, DMR_TEXT_UTF16LE, "little \xE4\xB8\xAD"},
    {23, OCTS(0x00,0x00,0x00,'A',0x00,0x01,0xF6,0x92), 64, DMR_TEXT_UTF32BE, "A\xF0\x9F\x9A\x92"},
    {24, OCTS('A',0x00,0x00,0x00,0x92,0xF6,0x01,0x00), 64, DMR_TEXT_UTF32LE, "A\xF0\x9F\x9A\x92"},
  };
  for(size_t i=0; i < sizeof cases / sizeof cases[0]; i++){
    ctx("format %u",cases[i].format);
    struct dmr_data_packet const *packet = packet_of(short_bursts(true,cases[i].format,cases[i].data,cases[i].bits));
    REQUIRE(packet->complete);
    REQUIRE_EQ(packet->header.kind,DMR_DH_DEFINED_SHORT_DATA);
    REQUIRE_EQ(packet->payload_bits,cases[i].bits);
    struct dmr_data_message const *m = classify(packet,NULL);
    CHECK_EQ(m->kind,DMR_APP_SHORT_DATA_TEXT);
    CHECK_EQ(m->status,DMR_APP_PARSED);
    struct dmr_short_text const *t = TEXT(m);
    REQUIRE(t != NULL);
    CHECK(!t->udt);
    CHECK_EQ(t->format,cases[i].format);
    CHECK_EQ(t->encoding,cases[i].encoding);
    CHECK_TEXT(&t->text,cases[i].text);
  }
  ctx("part 2");
  // Another ISO 8859 part: the ASCII range is read, a high octet becomes U+FFFD, Partial
  struct dmr_data_message const *part2 = classify(packet_of(short_bursts(true,4,ascii("Lod\xDF"),32)),NULL);
  CHECK_EQ(part2->kind,DMR_APP_SHORT_DATA_TEXT);
  CHECK_EQ(part2->status,DMR_APP_PARTIAL);
  REQUIRE(TEXT(part2) != NULL);
  CHECK_EQ(TEXT(part2)->iso8859_part,2);
  CHECK_TEXT(&TEXT(part2)->text,"Lod\xEF\xBF\xBD");

  // Binary and BCD defined data, and raw short data: named, the octets kept, nothing parsed
  unsigned const formats[] = {0, 1, 40};
  for(int i=0; i < 3; i++){
    ctx("format %u",formats[i]);
    struct dmr_data_classify_trace trace;
    struct dmr_data_message const *m = classify(packet_of(short_bursts(true,formats[i],ascii("ABCDEFGH"),64)),&trace);
    CHECK_EQ(m->kind,DMR_APP_SHORT_DATA);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    CHECK_MEM(m->payload,m->payload_length,(uint8_t const *)"ABCDEFGH",8);
  }
  ctx("raw");
  struct dmr_data_message const *raw = classify(packet_of(short_bursts(false,0,ascii("ABCDEFGH"),64)),NULL);
  CHECK_EQ(raw->kind,DMR_APP_SHORT_DATA);
  CHECK_EQ(raw->status,DMR_APP_IDENTIFIED);
}

// DmrDataAppsShortData, DefinedTextThatDoesNotCheckOut
static void test_DmrDataAppsShortData_DefinedTextThatDoesNotCheckOut(void){
  struct { unsigned format; oct *data; size_t bits; } const cases[] = {
    {18, OCTS('a',0xC3), 16},                // a cut-off sequence
    {18, OCTS('a',0xC0,0x80), 24},           // an overlong form
    {18, OCTS(0xED,0xA0,0x80), 24},          // a surrogate in UTF-8
    {21, OCTS('a',0x00,'b'), 24},            // half a code unit
    {20, OCTS(0xD8,0x3D,0x00,'x'), 32},      // a lone high surrogate
    {23, OCTS(0x00,0x11,0x00,0x00), 32},     // beyond U+10FFFF
    {3, OCTS('a','b'), 13},                  // 13 bits of 8-bit text
  };
  for(size_t i=0; i < sizeof cases / sizeof cases[0]; i++){
    ctx("case %zu format %u",i,cases[i].format);
    struct dmr_data_packet const *packet = packet_of(short_bursts(true,cases[i].format,cases[i].data,cases[i].bits));
    REQUIRE(packet->complete);
    struct dmr_data_message const *m = classify(packet,NULL);
    CHECK_EQ(m->kind,DMR_APP_SHORT_DATA_TEXT);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    REQUIRE(TEXT(m) != NULL);
    CHECK(!TEXT(m)->has_text);
    CHECK_EQ(TEXT(m)->text.length,0);
  }
}

// DmrDataAppsUdt, TextFormatsAndNamedOnly
static void test_DmrDataAppsUdt_TextFormatsAndNamedOnly(void){
  // 16-bit Unicode, with sdrtrunk's "dangling 0x0006" and without it
  for(int dangling=1; dangling >= 0; dangling--){
    ctx("dangling %d",dangling);
    oct *data = utf16(u"Medic 7 en route",false);
    if(dangling)
      OCT_ADD(data,0x00,0x06);
    struct dmr_data_packet const *packet = packet_of(udt_of(7,data,8 * data->n,false));
    REQUIRE(packet->complete);
    REQUIRE_EQ(packet->header.kind,DMR_DH_UDT);
    struct dmr_data_message const *m = classify(packet,NULL);
    CHECK_EQ(m->kind,DMR_APP_UDT_TEXT);
    CHECK_EQ(dmr_app_family_of(m->kind),DMR_APP_FAMILY_TEXT);
    CHECK_EQ(m->status,DMR_APP_PARSED);
    struct dmr_short_text const *t = TEXT(m);
    REQUIRE(t != NULL);
    CHECK(t->udt);
    CHECK_TEXT(&t->text,"Medic 7 en route");
  }
  // ISO 7-bit (the bit count is rounded up to a nibble, which is less than a character), ISO 8-bit, BCD
  {
    ctx("iso7");
    struct dmr_data_message const *m = classify(packet_of(udt_of(3,packed7("UDT seven"),64,false)),NULL);
    struct dmr_short_text const *t = TEXT(m);
    REQUIRE(t != NULL);
    CHECK_EQ(t->status,DMR_APP_PARSED);
    CHECK_EQ(t->encoding,DMR_TEXT_ISO7);
    CHECK_TEXT(&t->text,"UDT seven");
  }
  {
    ctx("iso8");
    struct dmr_data_message const *m = classify(packet_of(udt_of(4,ascii("Caf\xE9"),32,false)),NULL);
    REQUIRE(TEXT(m) != NULL);
    CHECK_TEXT(&TEXT(m)->text,"Caf\xC3\xA9");
  }
  {
    ctx("bcd");
    struct dmr_data_message const *m = classify(packet_of(udt_of(2,OCTS(0x12,0x34,0x56,0x70),28,false)),NULL);
    struct dmr_short_text const *t = TEXT(m);
    REQUIRE(t != NULL);
    CHECK_EQ(t->encoding,DMR_TEXT_BCD);
    CHECK_TEXT(&t->text,"1234567");
  }
  ctx("named only");
  // NMEA: a UDT location, named only. Binary, addresses and supplementary data: UDT, named only
  struct dmr_data_classify_trace trace;
  oct *nmea = OCTS(0x8A,0x5F,0x12,0x9C,0x44,0x01,0x77,0x30,0x00,0x00);
  struct dmr_data_message const *location = classify(packet_of(udt_of(5,nmea,80,false)),&trace);
  CHECK_EQ(location->kind,DMR_APP_UDT_LOCATION);
  CHECK_EQ(dmr_app_family_of(location->kind),DMR_APP_FAMILY_LOCATION);
  CHECK_EQ(location->status,DMR_APP_IDENTIFIED);
  CHECK_MEM(location->payload,location->payload_length,nmea->v,nmea->n);
  CHECK_EQ(trace.parsers_run,0);
  CHECK_EQ(classify(packet_of(udt_of(0,nmea,80,false)),NULL)->kind,DMR_APP_UDT);
  CHECK_EQ(classify(packet_of(udt_of(1,nmea,80,false)),NULL)->kind,DMR_APP_UDT);
  struct dmr_data_message const *supplementary = classify(packet_of(udt_of(7,utf16(u"text",false),64,true)),NULL);
  CHECK_EQ(supplementary->kind,DMR_APP_UDT);
  CHECK_EQ(supplementary->status,DMR_APP_IDENTIFIED);

  // 16-bit text with a lone surrogate is not offered
  struct dmr_data_message const *bad = classify(packet_of(udt_of(7,OCTS(0xDC,0x00,0x00,'x'),32,false)),NULL);
  CHECK_EQ(bad->kind,DMR_APP_UDT_TEXT);
  CHECK_EQ(bad->status,DMR_APP_IDENTIFIED);
}

// DmrDataAppsDispatch, ResponseBlocks
static void test_DmrDataAppsDispatch_ResponseBlocks(void){
  oct *body = OCTS(0xFF,0x00,0xAA,0x55,0x01,0x02,0x03,0x04);
  uint8_t crc[4];
  t_crc32(body->v,body->n,NULL,crc);
  oct_add(body,crc,4);
  struct tbs *bursts = tbs_new();
  hdr80 const h = response_header(4,K_DESTINATION,K_SOURCE,1,2,0,5);
  struct tb t;
  tb_header(&t,&Slot1,&h);
  tbs_push(bursts,&t);
  tb_block(&t,&Slot1,T_HALF,body->v);
  tbs_push(bursts,&t);
  struct dmr_data_packet const *packet = packet_of(bursts);
  REQUIRE(packet->complete);
  struct dmr_data_message const *m = classify(packet,NULL);
  CHECK_EQ(m->kind,DMR_APP_RESPONSE);
  CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
}

// DmrDataAppsDispatch, EncryptedIsNeverParsed
static void test_DmrDataAppsDispatch_EncryptedIsNeverParsed(void){
  oct *ars = oct_new();
  ars_registration(ars,true,"3119905","jsmith","hunter2",0x0);
  oct *tms = oct_new();
  tms_text(tms,u"Engine 4 respond",2,false);
  oct *const clear_messages[3] = {udp(4001,4001,location_message(),false), udp(4005,4005,ars,false), udp(4007,4007,tms,false)};
  for(int i=0; i < 3; i++){
    ctx("message %d",i);
    struct spec *s = spec_of(4,clear_messages[i],true,T_34);
    s->has_second = true;
    s->second = motorola_encryption_header(4,0x21,0x37,0x89ABCDEF,0x10);
    struct built *built = built_new();
    build_packet(built,s,NULL);
    struct dmr_data_packet const *packet = packet_of_built(built);
    REQUIRE(packet->encrypted);

    struct dmr_data_classify_trace trace;
    struct dmr_data_message const *m = classify(packet,&trace);
    CHECK_EQ(m->kind,DMR_APP_ENCRYPTED);
    CHECK_EQ(dmr_app_family_of(m->kind),DMR_APP_FAMILY_ENCRYPTED);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    CHECK_EQ(trace.parsers_run,0);  // no parser is invoked on an encrypted packet
    CHECK(!trace.ip_split);         // nor is it read as an IP datagram
    CHECK(!m->over_ip);
    CHECK_MEM(m->payload,m->payload_length,built->data.v,built->data.n);  // as received, pad and CRC included
    REQUIRE_EQ(m->body,DMR_APP_BODY_ENCRYPTED);
    CHECK_EQ(m->u.encrypted.mfid,0x10);
    CHECK_EQ(m->u.encrypted.algorithm,0x21);
    CHECK_EQ(m->u.encrypted.key_id,0x37);
    CHECK_EQ(m->u.encrypted.iv,0x89ABCDEF);
    char const *line = adesc(m);
    CHECK_HAS(line,"encrypted");
    CHECK_HAS(line,"ENCRYPTED mfid=10 alg=21 key=55 iv=89ABCDEF");
    CHECK_HAS(line,"src=3119905");
  }
  ctx("hytera");
  // Hytera: algorithm 2 encrypts, and the token parser never sees the packet
  struct spec *s = spec_of(9,sms(7,utf16(u"Ladder 2 on scene",false)),true,T_34);
  s->has_second = true;
  s->second = hytera_encryption_header(9,0x02,0x05,0x11223344);
  struct built *built = built_new();
  build_packet(built,s,NULL);
  struct dmr_data_classify_trace trace;
  struct dmr_data_message const *m = classify(packet_of_built(built),&trace);
  CHECK_EQ(m->kind,DMR_APP_ENCRYPTED);
  CHECK_EQ(trace.parsers_run,0);
  REQUIRE_EQ(m->body,DMR_APP_BODY_ENCRYPTED);
  CHECK_EQ(m->u.encrypted.mfid,0x68);

  ctx("by hand");
  // A packet marked encrypted by hand, whatever else it says, is not parsed either
  struct dmr_data_packet *hand = hand_packet(4,udp(4001,4001,location_message(),false),DMR_DH_CONFIRMED);
  hand->encrypted = true;
  struct dmr_data_classify_trace hand_trace;
  CHECK_EQ(classify(hand,&hand_trace)->kind,DMR_APP_ENCRYPTED);
  CHECK_EQ(hand_trace.parsers_run,0);
}

// DmrDataAppsDispatch, EncryptedPacketWhoseEncryptionHeaderWasLostIsNotParsed
static void test_DmrDataAppsDispatch_EncryptedPacketWhoseEncryptionHeaderWasLostIsNotParsed(void){
  oct *datagram = udp(4001,4001,location_message(),true);
  oct *ciphertext = oct_new();
  oct_cat(ciphertext,datagram);
  struct mt keystream;
  mt_seed(&keystream,99);
  for(size_t i=0; i < ciphertext->n; i++)
    ciphertext->v[i] ^= (uint8_t)mt_next(&keystream);
  for(int ci=0; ci < 2; ci++){
    bool const confirmed = ci == 1;
    ctx("%s",confirmed ? "confirmed" : "unconfirmed");
    struct spec *s = spec_of(4,ciphertext,confirmed,T_HALF);
    s->has_second = true;
    s->second = motorola_encryption_header(4,0x21,0x37,0x89ABCDEF,0x10);
    struct built *built = built_new();
    build_packet(built,s,NULL);
    struct tbs *bursts = tbs_new();
    tbs_packet(bursts,&Slot1,built);
    struct col *c = col_new(NULL);
    col_feed(c,&bursts->v[0]);
    col_skip(c,1);  // the encryption header
    for(int i=2; i < bursts->n; i++)
      col_feed(c,&bursts->v[i]);
    col_flush(c);
    REQUIRE_EQ(c->np,1);
    struct dmr_data_packet const *packet = &c->p[0].p;
    CHECK(!packet->encrypted);  // the limit: nothing told the assembler
    REQUIRE(!packet->complete);

    struct dmr_data_classify_trace trace;
    struct dmr_data_message const *m = classify(packet,&trace);
    CHECK(m->incomplete);
    CHECK_EQ(m->kind,DMR_APP_UNKNOWN);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    CHECK_EQ(trace.parsers_run,0);
  }
}

// DmrDataAppsDispatch, IncompleteWithoutAChecksumOfItsOwnIsNotParsed
static void test_DmrDataAppsDispatch_IncompleteWithoutAChecksumOfItsOwnIsNotParsed(void){
  oct *datagram = udp(4001,4001,location_message(),false);
  struct built *built = built_new();
  build_packet(built,spec_of(4,datagram,false,T_HALF),NULL);
  built->blocks[built->nblocks - 1][3] ^= 0x04;
  struct dmr_data_packet const *packet = packet_of_built(built);
  REQUIRE(!packet->complete);
  REQUIRE_EQ(packet->blocks_received,packet->blocks_expected);

  struct dmr_data_classify_trace trace;
  struct dmr_data_message const *m = classify(packet,&trace);
  CHECK(m->incomplete);
  CHECK_EQ(m->kind,DMR_APP_IP_OTHER);  // the IPv4 header passed its checksum; the UDP header has none
  CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
  CHECK(!m->ports_checked);
  CHECK_EQ(trace.parsers_run,0);
  CHECK_HAS(adesc(m),"INCOMPLETE");

  ctx("missing first block");
  // A block that never arrived: the same, and the IP header itself may be what is missing
  struct col *c = col_new(NULL);
  struct built *whole = built_new();
  build_packet(whole,spec_of(4,datagram,false,T_HALF),NULL);
  struct tbs *bursts = tbs_new();
  tbs_packet(bursts,&Slot1,whole);
  col_feed(c,&bursts->v[0]);
  col_skip(c,1);  // the first block, with the IP header
  for(int i=2; i < bursts->n; i++)
    col_feed(c,&bursts->v[i]);
  col_flush(c);
  REQUIRE_EQ(c->np,1);
  REQUIRE(!c->p[0].p.complete);
  struct dmr_data_message const *missing = classify(&c->p[0].p,NULL);
  CHECK(missing->incomplete);
  CHECK_EQ(missing->kind,DMR_APP_UNKNOWN);
  CHECK_EQ(missing->status,DMR_APP_IDENTIFIED);
}

// DmrDataAppsDispatch, IncompleteWithAGoodUdpChecksumIsParsedAndMarked
static void test_DmrDataAppsDispatch_IncompleteWithAGoodUdpChecksumIsParsedAndMarked(void){
  oct *datagram = udp(4001,4001,location_message(),true);
  struct crc_rules const other = other_crc_rules();
  struct built *built = built_new();
  build_packet(built,spec_of(4,datagram,false,T_HALF),&other);
  struct dmr_data_packet const *packet = packet_of_built(built);
  REQUIRE(!packet->complete);  // the assembler's CRC-32 convention rejects it
  REQUIRE_EQ(packet->blocks_received,packet->blocks_expected);

  struct dmr_data_message const *m = classify(packet,NULL);
  CHECK(m->incomplete);
  CHECK_EQ(m->kind,DMR_APP_MOTOROLA_LRRP);
  CHECK_EQ(m->status,DMR_APP_PARSED);
  CHECK(m->ports_checked);
  REQUIRE(LRRP(m) != NULL);
  CHECK_NEAR(LRRP(m)->latitude,K_latitude,1e-6);

  // The same packet with one bit wrong anywhere in the datagram: the checksum catches it, nothing is
  // parsed. A bit wrong in the pad or the packet CRC leaves the datagram, and the parse, as they were
  int parsed_damaged = 0;
  int parsed_intact = 0;
  size_t const per_block = 12;
  struct built *damaged = built_new();
  for(size_t bit=0; bit < 8 * built->data.n; bit++){
    ctx("bit %zu",bit);
    size_t const mark = arena_mark();
    *damaged = *built;
    damaged->blocks[bit / 8 / per_block][bit / 8 % per_block] ^= (uint8_t)(0x80u >> (bit % 8));
    struct dmr_data_packet const *p = packet_of_built(damaged);
    REQUIRE(!p->complete);
    struct dmr_data_message const *d = classify(p,NULL);
    CHECK(d->incomplete);
    bool const in_datagram = bit / 8 < datagram->n;
    if(in_datagram){
      CHECK_EQ(d->status,DMR_APP_IDENTIFIED);
      parsed_damaged += looks_valid(d) ? 1 : 0;
    } else {
      CHECK_EQ(d->status,DMR_APP_PARSED);
      parsed_intact += looks_valid(d) ? 1 : 0;
    }
    arena_release(mark);
  }
  ctx("%s","");
  CHECK_EQ(parsed_damaged,0);
  CHECK(parsed_intact > 0);
}

// DmrDataAppsDispatch, IncompleteVendorAndShortDataAreNamedFromHeaders
static void test_DmrDataAppsDispatch_IncompleteVendorAndShortDataAreNamedFromHeaders(void){
  struct crc_rules const other = other_crc_rules();
  {
    ctx("mnis");
    oct *message = oct_new();
    ars_registration(message,true,"3119905","","",0x0);
    struct spec *s = spec_of(9,octs(message->v + 3,message->n - 3),false,T_HALF);
    s->has_second = true;
    s->second = mnis_header(0x01,0x33,0x0102,message->v[0],message->v[1],message->v[2]);
    struct built *built = built_new();
    build_packet(built,s,&other);
    struct dmr_data_packet const *packet = packet_of_built(built);
    REQUIRE(!packet->complete);
    struct dmr_data_classify_trace trace;
    struct dmr_data_message const *m = classify(packet,&trace);
    CHECK_EQ(m->kind,DMR_APP_MOTOROLA_ARS);  // the MNIS header passed its CRC and names the application
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    CHECK(m->incomplete);
    CHECK_EQ(trace.parsers_run,0);
  }
  {
    ctx("hytera");
    struct spec *s = spec_of(9,sms(7,utf16(u"Ladder 2",false)),false,T_HALF);
    s->has_second = true;
    s->second = hytera_encryption_header(9,0x00,0,0);
    struct built *built = built_new();
    build_packet(built,s,&other);
    struct dmr_data_classify_trace trace;
    struct dmr_data_message const *m = classify(packet_of_built(built),&trace);
    CHECK_EQ(m->kind,DMR_APP_HYTERA_DATA);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    CHECK(m->incomplete);
    CHECK_EQ(trace.parsers_run,0);
  }
  {
    ctx("defined short data");
    // Defined short data in a text format with a block lost
    struct tbs *bursts = short_bursts(true,18,ascii("Unit 12 clear of the scene"),8 * 26);
    struct col *c = col_new(NULL);
    col_feed(c,&bursts->v[0]);
    col_feed(c,&bursts->v[1]);
    col_skip(c,1);
    col_flush(c);
    REQUIRE_EQ(c->np,1);
    REQUIRE(!c->p[0].p.complete);
    struct dmr_data_classify_trace trace;
    struct dmr_data_message const *m = classify(&c->p[0].p,&trace);
    CHECK_EQ(m->kind,DMR_APP_SHORT_DATA_TEXT);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    CHECK(m->incomplete);
    CHECK_EQ(trace.parsers_run,0);
  }
  {
    ctx("udt");
    // UDT text, its blocks never arriving
    struct tbs *bursts = udt_of(7,utf16(u"Medic 7",false),112,false);
    struct col *c = col_new(NULL);
    col_feed(c,&bursts->v[0]);
    col_flush(c);
    REQUIRE_EQ(c->np,1);
    REQUIRE(!c->p[0].p.complete);
    struct dmr_data_classify_trace trace;
    struct dmr_data_message const *m = classify(&c->p[0].p,&trace);
    CHECK_EQ(m->kind,DMR_APP_UDT_TEXT);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    CHECK_EQ(trace.parsers_run,0);
  }
}

static void expect_ids(char const *line){
  CHECK_HAS(line,"src=3119905");
  CHECK_HAS(line,"dst=49406");
  CHECK_LACKS(line,"\n");  // one line
}

// DmrDataAppsDispatch, DescribeNeverHoldsTextOrCoordinates
static void test_DmrDataAppsDispatch_DescribeNeverHoldsTextOrCoordinates(void){
  // Location: no degrees in any spelling, no raw coordinate octets, no time of the fix
  {
    ctx("location");
    oct *message = location_message();
    struct dmr_data_message const *m = classify(packet_of_sap(4,udp(4001,4001,message,false),true,T_34),NULL);
    REQUIRE_EQ(m->status,DMR_APP_PARSED);
    char const *line = adesc(m);
    expect_ids(line);
    CHECK_HAS(line,"motorola-lrrp");
    CHECK_HAS(line,"triggered-location");
    CHECK_HAS(line,"position=point-2d");
    oct *latitude = oct_new();
    oct_be32(latitude,lrrp_latitude(K_latitude));
    oct *longitude = oct_new();
    oct_be32(longitude,lrrp_longitude(K_longitude));
    char const *const absent[] = {"47.6", "47,6", "122.3", "-122", "47", "2026", "14:05"};
    for(size_t i=0; i < sizeof absent / sizeof absent[0]; i++)
      CHECK_LACKS(line,absent[i]);
    CHECK_LACKS(line,hex(latitude->v,latitude->n));
    CHECK_LACKS(line,hex(longitude->v,longitude->n));
    CHECK_LACKS(line,hex(message->v,message->n));
  }
  // Text, four ways: the words are not in the line, nor their octets
  {
    u16ch const *words = u"Engine 4 to 1200 Main";  // 21 characters: a UDT holds 23 of 16 bits
    char const *utf8 = "Engine 4 to 1200 Main";
    oct *tms = oct_new();
    tms_text(tms,words,2,false);
    oct *words_be = utf16(words,false);
    struct dmr_data_message const *messages[4] = {
      classify(packet_of_sap(4,udp(4007,4007,tms,false),true,T_34),NULL),
      classify(hytera_packet_of(sms(7,words_be),9),NULL),
      classify(packet_of(short_bursts(true,18,ascii(utf8),8 * strlen(utf8))),NULL),
      classify(packet_of(udt_of(7,words_be,16 * 21,false)),NULL),
    };
    char const *const kinds[4] = {"motorola-tms", "hytera-sms", "short-data-text", "udt-text"};
    oct *engine_be = utf16(u"Engine",false);
    oct *engine_le = utf16(u"Engine",true);
    for(int i=0; i < 4; i++){
      ctx("text %s",kinds[i]);
      REQUIRE_EQ(messages[i]->status,DMR_APP_PARSED);
      char const *line = adesc(messages[i]);
      expect_ids(line);
      CHECK_HAS(line,kinds[i]);
      CHECK_HAS(line,"chars=21");
      CHECK_LACKS(line,"Engine");
      CHECK_LACKS(line,"1200");
      CHECK_LACKS(line,"Main");
      CHECK_LACKS(line,hex((uint8_t const *)"Engine",6));
      CHECK_LACKS(line,hex(engine_be->v,engine_be->n));
      CHECK_LACKS(line,hex(engine_le->v,engine_le->n));
    }
  }
  // Registration: the device identifier is the radio's ID and is shown; the user and password are not
  {
    ctx("registration");
    oct *ars = oct_new();
    ars_registration(ars,true,"3119905","jsmith","hunter2",0x0);
    struct dmr_data_message const *m = classify(packet_of_sap(4,udp(4005,4005,ars,false),true,T_34),NULL);
    char const *line = adesc(m);
    expect_ids(line);
    CHECK_HAS(line,"device=3119905");
    CHECK_LACKS(line,"jsmith");
    CHECK_LACKS(line,"hunter2");
    CHECK_LACKS(line,hex((uint8_t const *)"hunter2",7));
  }
  // Unknown and named-only kinds: no payload octets
  {
    oct *payload = oct_new();
    for(int i=0; i < 24; i++)
      oct_put(payload,0xEE);
    uint8_t const saps[3] = {7, 3, 5};
    for(int i=0; i < 3; i++){
      ctx("sap %u",saps[i]);
      char const *line = adesc(classify(packet_of_sap(saps[i],payload,true,T_34),NULL));
      expect_ids(line);
      CHECK_LACKS(line,"EEEE");
    }
  }
}

// DmrDataAppsFuzz, RandomPayloadsRarelyLookValid. The same mt19937 seed, so the same
// payloads as the C++ cases' run
static void test_DmrDataAppsFuzz_RandomPayloadsRarelyLookValid(void){
  struct { char const *name; int kind; unsigned value; double bound; int trials; } const routes[] = {
    {"udp 4001 LRRP", 0, 4001, 0.001, 100000},
    {"udp 4005 ARS", 0, 4005, 0.001, 100000},
    {"udp 4007 TMS", 0, 4007, 0.001, 100000},
    {"mnis 0x11 LRRP", 1, 0x11, 0.001, 100000},
    {"mnis 0x33 ARS", 1, 0x33, 0.001, 100000},
    {"hytera tokens", 2, 0, 0.001, 100000},
    {"sap 10 (Hytera RRS)", 3, 0, 0.001, 100000},
    {"defined short data UTF-8", 4, 18, 1.0, 20000},
    {"defined short data UTF-16BE", 4, 20, 1.0, 20000},
    {"defined short data ISO 8859-1", 4, 3, 1.0, 20000},
    {"udt UTF-16", 5, 7, 1.0, 20000},
    {"udt ISO 7-bit", 5, 3, 1.0, 20000},
  };
  struct dmr_data_packet *p = tmalloc(sizeof *p);
  struct dmr_data_message *m = tmalloc(sizeof *m);
  oct *payload = oct_new();
  oct *datagram = oct_new();
  printf("[DmrDataAppsFuzz] random payloads of 2..64 octets on each route, seed 20261122\n");
  for(size_t r=0; r < sizeof routes / sizeof routes[0]; r++){
    ctx("%s",routes[r].name);
    struct mt rng;
    mt_seed(&rng,20261122);
    int parsed = 0, partial = 0;
    for(int trial=0; trial < routes[r].trials; trial++){
      size_t const n = 2 + mt_next(&rng) % 63;
      oct_random(payload,n,&rng);
      switch(routes[r].kind){
      case 0:
        oct_clear(datagram);
        udp_datagram(datagram,(uint16_t)routes[r].value,(uint16_t)routes[r].value,payload,false);
        hand_packet_into(p,4,datagram->v,datagram->n,DMR_DH_CONFIRMED);
        break;
      case 1:
        if(payload->n < 3)
          oct_resize(payload,3);
        hand_packet_into(p,9,payload->v + 3,payload->n - 3,DMR_DH_CONFIRMED);
        p->has_second_header = true;
        p->second_header.valid = true;
        p->second_header.kind = DMR_DH_MOTOROLA_MNIS;
        p->second_header.mnis_application_type = (uint8_t)routes[r].value;
        memcpy(p->second_header.mnis_prefix,payload->v,3);
        break;
      case 2:
        hand_packet_into(p,9,payload->v,payload->n,DMR_DH_CONFIRMED);
        p->has_second_header = true;
        p->second_header.valid = true;
        p->second_header.kind = DMR_DH_HYTERA_ENCRYPTION;
        p->second_header.sap = 9;
        break;
      case 3:
        hand_packet_into(p,10,payload->v,payload->n,DMR_DH_RAW_SHORT_DATA);
        break;
      case 4:
        hand_packet_into(p,10,payload->v,payload->n,DMR_DH_DEFINED_SHORT_DATA);
        p->header.defined_format = (uint8_t)routes[r].value;
        break;
      default:
        hand_packet_into(p,0,payload->v,payload->n,DMR_DH_UDT);
        p->header.udt_format = (uint8_t)routes[r].value;
        break;
      }
      dmr_data_classify(m,p,NULL);
      parsed += m->status == DMR_APP_PARSED ? 1 : 0;
      partial += m->status == DMR_APP_PARTIAL ? 1 : 0;

      // Whatever looks valid on a structured route did pass the route's checks
      if(LRRP(m) != NULL && looks_valid(m)){
        struct dmr_lrrp const *l = LRRP(m);
        REQUIRE(l->length_ok && l->type_known);
        if(dmr_lrrp_has_position(l)){
          REQUIRE(fabs(l->latitude) <= 90.0);
          REQUIRE(fabs(l->longitude) <= 180.0);
        }
        if(l->has_time)
          REQUIRE(l->month >= 1 && l->month <= 12 && l->day >= 1 && l->hour < 24);
      }
      if(ARS(m) != NULL && looks_valid(m))
        REQUIRE(ARS(m)->length_ok && ARS(m)->type_known);
      if(TMS(m) != NULL && looks_valid(m))
        REQUIRE(TMS(m)->length_ok);
    }
    double const fraction = (double)(parsed + partial) / routes[r].trials;
    printf("[DmrDataAppsFuzz] %-30s parsed=%-7d partial=%-7d of %d (%.4f%%)\n",routes[r].name,parsed,partial,
           routes[r].trials,100.0 * fraction);
    CHECK(fraction <= routes[r].bound);
  }
}

// DmrDataAppsFuzz, RandomBodiesBehindACorrectLength
static void test_DmrDataAppsFuzz_RandomBodiesBehindACorrectLength(void){
  int const trials = 200000;
  struct mt rng;
  mt_seed(&rng,7);
  int counts[4][2] = {{0}};
  uint8_t const lrrp_types[] = {0x05, 0x07, 0x09, 0x0B, 0x0D, 0x0F, 0x11, 0x14, 0x15};
  oct *body = oct_new();
  oct *message = oct_new();
  oct *ars_body = oct_new();
  oct *ars_message = oct_new();
  struct dmr_lrrp *l = tmalloc(sizeof *l);
  struct dmr_ars *a = tmalloc(sizeof *a);
  struct dmr_tms *t = tmalloc(sizeof *t);
  struct dmr_hytera *h = tmalloc(sizeof *h);
  for(int trial=0; trial < trials; trial++){
    size_t const n = mt_next(&rng) % 48;
    oct_random(body,n,&rng);

    oct_clear(message);
    lrrp(message,lrrp_types[mt_next(&rng) % 9],body);
    dmr_lrrp_parse(l,message->v,message->n);
    counts[0][0] += l->status == DMR_APP_PARSED;
    counts[0][1] += l->status == DMR_APP_PARTIAL;
    if(l->status != DMR_APP_IDENTIFIED){
      if(dmr_lrrp_has_position(l))
        REQUIRE(fabs(l->latitude) <= 90.0);
      if(l->has_heading)
        REQUIRE(l->heading_degrees < 360.0);
    }
    oct_clear(ars_body);
    oct_cat(ars_body,body);
    if(ars_body->n == 0)
      oct_put(ars_body,(uint8_t)mt_next(&rng));
    oct_clear(ars_message);
    length_prefixed(ars_message,ars_body);
    dmr_ars_parse(a,ars_message->v,ars_message->n);
    counts[1][0] += a->status == DMR_APP_PARSED;
    counts[1][1] += a->status == DMR_APP_PARTIAL;
    dmr_tms_parse(t,ars_message->v,ars_message->n);
    counts[2][0] += t->status == DMR_APP_PARSED;
    counts[2][1] += t->status == DMR_APP_PARTIAL;
    dmr_hytera_parse(h,body->v,body->n);
    counts[3][0] += h->status == DMR_APP_PARSED;
    counts[3][1] += h->status == DMR_APP_PARTIAL;
  }
  printf("[DmrDataAppsFuzz] random bodies of 0..47 octets behind a correct type and length, %d each, seed 7 "
         "(parsed / partial): LRRP %d / %d, ARS %d / %d, TMS %d / %d, Hytera tokens %d / %d\n",
         trials,counts[0][0],counts[0][1],counts[1][0],counts[1][1],counts[2][0],counts[2][1],counts[3][0],counts[3][1]);
  CHECK(true);  // the C++ case's SUCCEED(): no crash, no read past the end (ASan)
}

// =====================================================================================================
// ---- Motorola applications
// =====================================================================================================

static oct *location_tokens(uint8_t position_id){
  oct *t = oct_new();
  uint8_t const id[4] = {0x00, 0x00, 0x00, 0x01};
  lrrp_request_id(t,id,4);
  lrrp_time(t,2026,11,22,14,5,9);
  lrrp_point(t,position_id,K_latitude,K_longitude);
  if(position_id == 0x51)
    oct_be16(t,1234);                             // radius 12.34 m
  if(position_id == 0x69)
    OCT_ADD(t,0x00,0x30,0x39);                    // altitude 123.45 m
  if(position_id == 0x55)
    OCT_ADD(t,0x04,0xD2,0x30,0x39,0x00,0x64,0x00); // radius, altitude, accuracy, spare
  OCT_ADD(t,0x6C,0x09,0xC4);  // speed 2500 / 100
  OCT_ADD(t,0x56,0x5A);       // heading 180
  return t;
}
static oct *triggered_location(uint8_t position_id){
  oct *m = oct_new();
  lrrp(m,0x0D,location_tokens(position_id));
  return m;
}
static oct *lrrp_of(uint8_t type,oct const *tokens){
  oct *m = oct_new();
  lrrp(m,type,tokens);
  return m;
}
static oct *prefixed(oct const *rest){
  oct *m = oct_new();
  length_prefixed(m,rest);
  return m;
}
static struct dmr_data_message const *classify_udp(uint16_t port,oct const *payload,bool checksum){
  return classify(packet_of_sap(4,udp(port,port,payload,checksum),true,T_34),NULL);
}

// DmrDataAppsLrrp, TriggeredLocationOverUdp
static void test_DmrDataAppsLrrp_TriggeredLocationOverUdp(void){
  for(int ci=0; ci < 2; ci++){
    bool const confirmed = ci == 1;
    for(int ri=0; ri < 3; ri++){
      enum trate const rate = Rates[ri];
      ctx("%s rate %s",confirmed ? "confirmed" : "unconfirmed",t_rate_name(rate));
      oct *message = triggered_location(0x51);
      struct dmr_data_packet const *packet = packet_of_sap(4,udp(4001,4001,message,false),confirmed,rate);
      REQUIRE(packet->complete);
      struct dmr_data_classify_trace trace;
      struct dmr_data_message const *m = classify(packet,&trace);
      CHECK_EQ(m->kind,DMR_APP_MOTOROLA_LRRP);
      CHECK_EQ(dmr_app_family_of(m->kind),DMR_APP_FAMILY_LOCATION);
      CHECK_EQ(m->status,DMR_APP_PARSED);
      CHECK(!m->incomplete);
      CHECK(m->over_ip);
      CHECK_EQ(m->ip.destination_port,4001);
      CHECK_EQ(m->source,K_SOURCE);
      CHECK_EQ(m->destination,K_DESTINATION);
      CHECK_MEM(m->payload,m->payload_length,message->v,message->n);  // the UDP payload
      CHECK_EQ(trace.parsers_run,1);

      struct dmr_lrrp const *l = LRRP(m);
      REQUIRE(l != NULL);
      CHECK_EQ(l->type,DMR_LRRP_TRIGGERED_LOCATION);
      CHECK(l->response);
      CHECK(l->length_ok);
      REQUIRE(l->has_request_id);
      CHECK_MEM(l->request_id,l->request_id_length,((uint8_t const[]){0x00,0x00,0x00,0x01}),4);
      REQUIRE(l->has_time);
      CHECK_EQ(l->year,2026);
      CHECK_EQ(l->month,11);
      CHECK_EQ(l->day,22);
      CHECK_EQ(l->hour,14);
      CHECK_EQ(l->minute,5);
      CHECK_EQ(l->second,9);
      CHECK_EQ(l->shape,DMR_LRRP_CIRCLE_2D);
      CHECK_NEAR(l->latitude,K_latitude,1e-6);
      CHECK_NEAR(l->longitude,K_longitude,1e-6);
      REQUIRE(l->has_radius);
      CHECK_NEAR(l->radius_m,12.34,1e-9);
      CHECK(!l->has_altitude);
      REQUIRE(l->has_speed);
      CHECK_EQ(l->speed_raw,2500);
      CHECK_NEAR(l->speed,25.0,1e-9);
      REQUIRE(l->has_heading);
      CHECK_NEAR(l->heading_degrees,180.0,1e-9);
      CHECK_EQ(l->unparsed_length,0);
    }
  }
}

// DmrDataAppsLrrp, PositionShapesAndHemispheres
static void test_DmrDataAppsLrrp_PositionShapesAndHemispheres(void){
  {
    ctx("point-2d");
    struct dmr_data_message const *m = classify_udp(4001,triggered_location(0x66),false);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK_EQ(m->status,DMR_APP_PARSED);
    CHECK_EQ(l->shape,DMR_LRRP_POINT_2D);
    CHECK(!l->has_radius);
    CHECK(!l->has_altitude);
  }
  {
    ctx("point-3d");
    struct dmr_data_message const *m = classify_udp(4001,triggered_location(0x69),false);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK_EQ(m->status,DMR_APP_PARSED);
    CHECK_EQ(l->shape,DMR_LRRP_POINT_3D);
    REQUIRE(l->has_altitude);
    CHECK_NEAR(l->altitude_m,123.45,1e-9);
    CHECK_NEAR(l->heading_degrees,180.0,1e-9);  // the tokens after the position are still in step
  }
  {
    ctx("circle-3d");
    struct dmr_data_message const *m = classify_udp(4001,triggered_location(0x55),false);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK_EQ(m->status,DMR_APP_PARSED);
    CHECK_EQ(l->shape,DMR_LRRP_CIRCLE_3D);
    CHECK_NEAR(l->radius_m,12.34,1e-9);
    CHECK_NEAR(l->altitude_m,123.45,1e-9);
    REQUIRE(l->has_altitude_accuracy);
    CHECK_NEAR(l->altitude_accuracy_m,1.0,1e-9);
    CHECK_NEAR(l->heading_degrees,180.0,1e-9);
  }
  // South and east: the latitude's sign is its first bit, the longitude is two's complement
  {
    ctx("south east");
    oct *tokens = oct_new();
    lrrp_point(tokens,0x66,-33.868820,151.209296);
    struct dmr_data_message const *m = classify_udp(4001,lrrp_of(0x07,tokens),false);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK_EQ(m->status,DMR_APP_PARSED);
    CHECK_EQ(l->type,DMR_LRRP_IMMEDIATE_LOCATION_RESPONSE);
    CHECK_NEAR(l->latitude,-33.868820,1e-6);
    CHECK_NEAR(l->longitude,151.209296,1e-6);
    CHECK_EQ(l->latitude_raw >> 31,1u);
  }
}

// DmrDataAppsLrrp, ResultCodesAndVersion
static void test_DmrDataAppsLrrp_ResultCodesAndVersion(void){
  {
    ctx("no gps");
    oct *tokens = oct_new();
    lrrp_request_id(tokens,(uint8_t const[]){0x07},1);
    OCT_ADD(tokens,0x37,0x10);
    struct dmr_data_message const *m = classify_udp(4001,lrrp_of(0x07,tokens),false);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK_EQ(l->status,DMR_APP_PARSED);
    REQUIRE(l->has_result);
    CHECK_EQ(l->result_code,DMR_LRRP_RESULT_NO_GPS);
    CHECK(!dmr_lrrp_has_position(l));
  }
  {
    ctx("gps initializing");
    struct dmr_data_message const *m = classify_udp(4001,lrrp_of(0x0B,OCTS(0x37,0x82,0x00)),false);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK_EQ(l->status,DMR_APP_PARSED);
    CHECK_EQ(l->result_code,DMR_LRRP_RESULT_GPS_INITIALIZING);
  }
  {
    ctx("success");
    struct dmr_data_message const *m = classify_udp(4001,lrrp_of(0x11,OCTS(0x22,0x01,0x09,0x38)),false);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK_EQ(l->status,DMR_APP_PARSED);
    CHECK_EQ(l->type,DMR_LRRP_TRIGGERED_LOCATION_STOP_RESPONSE);
    REQUIRE(l->has_result);
    CHECK_EQ(l->result_code,DMR_LRRP_RESULT_SUCCESS);
  }
  {
    ctx("version");
    struct dmr_data_message const *m = classify_udp(4001,lrrp_of(0x15,OCTS(0x36,0x03)),false);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK_EQ(l->status,DMR_APP_PARSED);
    REQUIRE(l->has_version);
    CHECK_EQ(l->version,3);
  }
}

// DmrDataAppsLrrp, Requests
static void test_DmrDataAppsLrrp_Requests(void){
  // An immediate request: the ID, then the ids of what is asked for (position, time, speed, heading)
  {
    ctx("immediate");
    oct *tokens = oct_new();
    lrrp_request_id(tokens,(uint8_t const[]){0x00,0x00,0x00,0x2A},4);
    OCT_ADD(tokens,0x51,0x52,0x57,0x62);
    struct dmr_data_message const *m = classify_udp(4001,lrrp_of(0x05,tokens),false);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK_EQ(m->status,DMR_APP_PARSED);
    CHECK(!l->response);
    CHECK_MEM(l->request_id,l->request_id_length,((uint8_t const[]){0x00,0x00,0x00,0x2A}),4);
    CHECK_MEM(l->requested_tokens,l->requested_count,((uint8_t const[]){0x51,0x52,0x57,0x62}),4);
    CHECK(!dmr_lrrp_has_position(l));  // 0x51 in a request asks for a position; it is not one
  }
  // Triggered start requests captured on the air (sdrtrunk LRRPPacketTest, fbc54a38): varint parameters,
  // 0x34 the periodic flag, then an interval of 600 s; or the trigger condition emergency
  {
    ctx("triggered start, periodic");
    oct *tokens = oct_new();
    OCT_ADD(tokens,0x22,0x03,0xFF,0xFF,0xEE,0x52,0x44,0x64,0x42,0x9C,0x10,0x62,0x57,0x34,0x31,0x84,0x58);
    struct dmr_data_message const *m = classify_udp(4001,lrrp_of(0x09,tokens),false);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK_EQ(l->status,DMR_APP_PARSED);
    CHECK_MEM(l->request_id,l->request_id_length,((uint8_t const[]){0xFF,0xFF,0xEE}),3);
    CHECK(l->trigger_periodic);
    REQUIRE(l->has_trigger_interval);
    CHECK_EQ(l->trigger_seconds,600);
    CHECK(!l->has_trigger_condition);
    REQUIRE(l->has_parameter_42 && l->has_parameter_42_value);
    CHECK_EQ(l->parameter_42,3600);
    REQUIRE(l->has_parameter_44 && l->has_parameter_44_value);
    CHECK_EQ(l->parameter_44,100);
    CHECK_MEM(l->requested_tokens,l->requested_count,((uint8_t const[]){0x52,0x62,0x57}),3);
  }
  {
    ctx("triggered start, emergency");
    oct *tokens = oct_new();
    OCT_ADD(tokens,0x22,0x03,0xFF,0xFF,0x02,0x52,0x44,0x64,0x42,0x9C,0x10,0x62,0x57,0x34,0x4A,0x02);
    struct dmr_data_message const *m = classify_udp(4001,lrrp_of(0x09,tokens),false);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK_EQ(l->status,DMR_APP_PARSED);
    CHECK(l->trigger_periodic);
    CHECK(!l->has_trigger_interval);
    REQUIRE(l->has_trigger_condition);
    CHECK_EQ(l->trigger_condition,DMR_LRRP_CONDITION_EMERGENCY);
    CHECK_EQ(l->parameter_42,3600);
    CHECK_EQ(l->parameter_44,100);
    CHECK_MEM(l->requested_tokens,l->requested_count,((uint8_t const[]){0x52,0x62,0x57}),3);
  }
  // A varint cut off by the end of the message fails it; so does one of more than 32 bits
  {
    ctx("varint past the end");
    oct *tokens = oct_new();
    OCT_ADD(tokens,0x22,0x01,0x05,0x34,0x31,0x84);
    struct dmr_lrrp const *l = LRRP(classify_udp(4001,lrrp_of(0x09,tokens),false));
    REQUIRE(l != NULL);
    CHECK_EQ(l->status,DMR_APP_IDENTIFIED);
  }
  {
    ctx("varint past 32 bits");
    oct *tokens = oct_new();
    OCT_ADD(tokens,0x22,0x01,0x05,0x31,0xFF,0xFF,0xFF,0xFF,0x7F);
    struct dmr_lrrp const *l = LRRP(classify_udp(4001,lrrp_of(0x09,tokens),false));
    REQUIRE(l != NULL);
    CHECK_EQ(l->status,DMR_APP_IDENTIFIED);
  }
  // 0x42 as the last octet: a bare flag
  {
    ctx("bare 0x42");
    oct *tokens = oct_new();
    OCT_ADD(tokens,0x22,0x01,0x05,0x34,0x31,0x1E,0x42);
    struct dmr_lrrp const *l = LRRP(classify_udp(4001,lrrp_of(0x09,tokens),false));
    REQUIRE(l != NULL);
    CHECK_EQ(l->status,DMR_APP_PARSED);
    CHECK_EQ(l->trigger_seconds,30);
    CHECK(l->has_parameter_42 && !l->has_parameter_42_value);
  }
}

// DmrDataAppsLrrp, UnderMnisHeader
static void test_DmrDataAppsLrrp_UnderMnisHeader(void){
  oct *message = triggered_location(0x51);
  uint8_t const apps[2] = {0x01, 0x11};
  for(int i=0; i < 2; i++){
    ctx("app %02X",apps[i]);
    struct dmr_data_packet const *packet = mnis_packet_of(apps[i],message);
    REQUIRE(packet->complete);
    REQUIRE_EQ(packet->second_header.kind,DMR_DH_MOTOROLA_MNIS);
    struct dmr_data_message const *m = classify(packet,NULL);
    CHECK_EQ(m->kind,DMR_APP_MOTOROLA_LRRP);
    CHECK_EQ(m->status,DMR_APP_PARSED);
    CHECK(m->over_mnis);
    CHECK(!m->over_ip);
    CHECK_MEM(m->payload,m->payload_length,message->v,message->n);  // the header's prefix and the packet
    REQUIRE(LRRP(m) != NULL);
    CHECK_NEAR(LRRP(m)->latitude,K_latitude,1e-6);
  }
  ctx("other");
  // An MNIS application type with no parser: named, kept, not parsed
  struct dmr_data_message const *other = classify(mnis_packet_of(0x77,message),NULL);
  CHECK_EQ(other->kind,DMR_APP_MOTOROLA_MNIS);
  CHECK_EQ(other->status,DMR_APP_IDENTIFIED);
  CHECK_EQ(other->mnis_application_type,0x77);
  CHECK_MEM(other->payload,other->payload_length,message->v,message->n);
  ctx("xcmp");
  // XCMP under MNIS: named with its first octet
  struct dmr_data_message const *xcmp = classify(mnis_packet_of(0x88,OCTS(0x02,0x00,0x01,0x00,0x02,0x00,0x03)),NULL);
  CHECK_EQ(xcmp->kind,DMR_APP_MOTOROLA_XCMP);
  CHECK_EQ(xcmp->status,DMR_APP_IDENTIFIED);
  REQUIRE_EQ(xcmp->body,DMR_APP_BODY_XCMP);
  CHECK_EQ(xcmp->u.xcmp.message_type,DMR_XCMP_NETWORK_FREQUENCY_FILE);
}

// DmrDataAppsLrrp, TruncatedAndImpossibleAreNotParsed
static void test_DmrDataAppsLrrp_TruncatedAndImpossibleAreNotParsed(void){
  oct *good = triggered_location(0x51);
  REQUIRE_EQ(classify_udp(4001,good,false)->status,DMR_APP_PARSED);

  // Cut short at every length: the length octet no longer matches
  for(size_t n=0; n < good->n; n++){
    ctx("cut %zu",n);
    size_t const mark = arena_mark();
    struct dmr_data_message const *m = classify_udp(4001,octs(good->v,n),false);
    CHECK_EQ(m->kind,DMR_APP_MOTOROLA_LRRP);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK(!dmr_lrrp_has_position(l));
    CHECK(!l->has_time);
    CHECK(!l->has_request_id);
    arena_release(mark);
  }
  // Cut short with the length octet rewritten to match: a token then runs off the end, unless the cut
  // falls between tokens (then it is a shorter, whole message)
  size_t const token_starts[] = {0, 6, 12, 23, 26, 28};  // id, time, circle, speed, heading, end
  for(size_t n=0; n + 2 < good->n; n++){
    ctx("cut and rewritten %zu",n);
    size_t const mark = arena_mark();
    struct dmr_data_message const *m = classify_udp(4001,lrrp_of(0x0D,octs(good->v + 2,n)),false);
    bool boundary = false;
    for(size_t s=0; s < 6; s++)
      boundary = boundary || token_starts[s] == n;
    CHECK_EQ(m->status,boundary ? DMR_APP_PARSED : DMR_APP_IDENTIFIED);
    if(!boundary){
      struct dmr_lrrp const *l = LRRP(m);
      REQUIRE(l != NULL);
      CHECK(!dmr_lrrp_has_position(l));
      CHECK(!l->has_time);
    }
    arena_release(mark);
  }

  // Values that cannot be
  oct *t[9];
  for(int i=0; i < 9; i++)
    t[i] = oct_new();
  lrrp_time(t[0],2026,13,22,14,5,9);   // month 13
  lrrp_time(t[1],2026,0,22,14,5,9);    // month 0
  lrrp_time(t[2],2026,11,0,14,5,9);    // day 0
  lrrp_time(t[3],2026,11,22,24,5,9);   // hour 24
  lrrp_time(t[4],2026,11,22,14,60,9);  // minute 60
  lrrp_time(t[5],2026,11,22,14,5,61);  // second 61
  OCT_ADD(t[6],0x56,0xB4);             // heading 360
  OCT_ADD(t[7],0x22,0x09,0x01,0x02);   // a request ID longer than the message
  OCT_ADD(t[8],0x37,0x80);             // a two-octet result code with one octet
  for(int i=0; i < 9; i++){
    ctx("impossible %d",i);
    struct dmr_data_message const *m = classify_udp(4001,lrrp_of(0x0D,t[i]),false);
    CHECK_EQ(m->kind,DMR_APP_MOTOROLA_LRRP);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    struct dmr_lrrp const *l = LRRP(m);
    REQUIRE(l != NULL);
    CHECK(!l->has_time);
    CHECK(!l->has_heading);
    CHECK(!l->has_request_id);
    CHECK(!l->has_result);
  }
  ctx("%s","");

  // A type sdrtrunk does not list; a wrong length octet
  CHECK_EQ(classify_udp(4001,lrrp_of(0x33,OCTS(0x38)),false)->status,DMR_APP_IDENTIFIED);
  oct *wrong_length = oct_new();
  oct_cat(wrong_length,good);
  wrong_length->v[1] ^= 0x01;
  CHECK_EQ(classify_udp(4001,wrong_length,false)->status,DMR_APP_IDENTIFIED);
}

// DmrDataAppsLrrp, UnknownTokenInAResponseIsPartial
static void test_DmrDataAppsLrrp_UnknownTokenInAResponseIsPartial(void){
  oct *tokens = oct_new();
  lrrp_request_id(tokens,(uint8_t const[]){0x01},1);
  lrrp_point(tokens,0x66,K_latitude,K_longitude);
  uint8_t const tail[5] = {0x7E, 0x66, 0x11, 0x22, 0x33};  // an unknown id, then octets like a position id
  oct_add(tokens,tail,5);
  struct dmr_data_message const *m = classify_udp(4001,lrrp_of(0x0D,tokens),false);
  CHECK_EQ(m->kind,DMR_APP_MOTOROLA_LRRP);
  CHECK_EQ(m->status,DMR_APP_PARTIAL);
  struct dmr_lrrp const *l = LRRP(m);
  REQUIRE(l != NULL);
  CHECK(l->has_request_id);
  CHECK_NEAR(l->latitude,K_latitude,1e-6);  // the position before the unknown token is not overwritten
  CHECK_MEM(m->payload + l->unparsed_offset,l->unparsed_length,tail,5);
  // The ids sdrtrunk names with no payload are stepped over
  CHECK_EQ(classify_udp(4001,lrrp_of(0x0D,OCTS(0x50,0x52,0x38)),false)->status,DMR_APP_PARSED);

  // An unknown id first: nothing was understood, so nothing is offered
  CHECK_EQ(classify_udp(4001,lrrp_of(0x0D,OCTS(0x7E,0x38)),false)->status,DMR_APP_IDENTIFIED);
  CHECK_EQ(classify_udp(4001,lrrp_of(0x05,OCTS(0x7E,0x51)),false)->status,DMR_APP_IDENTIFIED);
  // In a request, an id sdrtrunk does not list ends the list of what is asked for
  struct dmr_data_message const *request = classify_udp(4001,lrrp_of(0x05,OCTS(0x22,0x01,0x09,0x51,0x7E,0x52)),false);
  CHECK_EQ(request->status,DMR_APP_PARTIAL);
  struct dmr_lrrp const *r = LRRP(request);
  REQUIRE(r != NULL);
  CHECK_MEM(r->requested_tokens,r->requested_count,((uint8_t const[]){0x51}),1);
  CHECK_MEM(request->payload + r->unparsed_offset,r->unparsed_length,((uint8_t const[]){0x7E,0x52}),2);
}

static bool ars_initial(struct dmr_ars const *a){ return a->has_event && a->event == 1; }
static bool ars_field(uint8_t const *field,uint8_t length,char const *s){ return mem_eq(field,length,(uint8_t const *)s,strlen(s)); }
static oct *ars_reg(bool initial,char const *device,char const *user,char const *password,uint8_t type){
  oct *o = oct_new();
  ars_registration(o,initial,device,user,password,type);
  return o;
}

// DmrDataAppsArs, DeviceRegistration
static void test_DmrDataAppsArs_DeviceRegistration(void){
  struct dmr_data_message const *m = classify_udp(4005,ars_reg(true,"3119905","jsmith","hunter2",0x0),false);
  CHECK_EQ(m->kind,DMR_APP_MOTOROLA_ARS);
  CHECK_EQ(dmr_app_family_of(m->kind),DMR_APP_FAMILY_REGISTRATION);
  CHECK_EQ(m->status,DMR_APP_PARSED);
  struct dmr_ars const *a = ARS(m);
  REQUIRE(a != NULL);
  CHECK_EQ(a->pdu_type,DMR_ARS_DEVICE_REGISTRATION);
  CHECK(a->length_ok);
  CHECK(a->extension);
  CHECK(a->acknowledge);
  CHECK(a->priority);
  CHECK(a->control);
  CHECK(ars_initial(a));
  CHECK(a->has_device && strcmp(a->device_id,"3119905") == 0);
  CHECK(ars_field(a->user_id,a->user_id_length,"jsmith"));
  CHECK(ars_field(a->password,a->password_length,"hunter2"));

  // A refresh with only a device identifier; an eight-digit radio ID (sdrtrunk stops at seven)
  struct dmr_data_message const *r = classify_udp(4005,ars_reg(false,"16777215","","",0x0),false);
  struct dmr_ars const *refresh = ARS(r);
  REQUIRE(refresh != NULL);
  CHECK_EQ(r->status,DMR_APP_PARSED);
  CHECK(!ars_initial(refresh));
  CHECK(refresh->has_device && strcmp(refresh->device_id,"16777215") == 0);
  CHECK(!refresh->has_user);
  CHECK(!refresh->has_password);

  // A registration that ends after the device identifier
  struct dmr_data_message const *short_form = classify_udp(4005,prefixed(OCTS(0xF0,0x20,0x03,'1','2','3')),false);
  CHECK_EQ(short_form->status,DMR_APP_PARSED);
  REQUIRE(ARS(short_form) != NULL);
  CHECK(strcmp(ARS(short_form)->device_id,"123") == 0);

  // A user registration has the same fields
  struct dmr_data_message const *user = classify_udp(4005,ars_reg(true,"3119905","jsmith","",0x5),false);
  CHECK_EQ(user->status,DMR_APP_PARSED);
  REQUIRE(ARS(user) != NULL);
  CHECK_EQ(ARS(user)->pdu_type,DMR_ARS_USER_REGISTRATION);
  CHECK(ars_field(ARS(user)->user_id,ARS(user)->user_id_length,"jsmith"));
}

// DmrDataAppsArs, AcknowledgementsQueryAndDeregistration
static void test_DmrDataAppsArs_AcknowledgementsQueryAndDeregistration(void){
  {
    // Success (the acknowledge bit clear), refresh in 2 x 30 minutes
    struct dmr_data_message const *m = classify_udp(4005,prefixed(OCTS(0xBF,0x02)),false);
    struct dmr_ars const *a = ARS(m);
    REQUIRE(a != NULL);
    CHECK_EQ(m->status,DMR_APP_PARSED);
    CHECK_EQ(a->pdu_type,DMR_ARS_REGISTRATION_ACK);
    CHECK(a->success);
    REQUIRE(a->has_value);
    CHECK_EQ(a->value,2);
    CHECK_HAS(adesc(m),"refresh-in=60min");
  }
  {
    // Failure, reason 0 (unauthorized device)
    struct dmr_data_message const *m = classify_udp(4005,prefixed(OCTS(0xFF,0x00)),false);
    struct dmr_ars const *a = ARS(m);
    REQUIRE(a != NULL);
    CHECK_EQ(a->status,DMR_APP_PARSED);
    CHECK(!a->success);
    CHECK_EQ(a->value,0);
  }
  {
    // A user registration acknowledgement with no extension octet: no value
    struct dmr_data_message const *m = classify_udp(4005,prefixed(OCTS(0x37)),false);
    struct dmr_ars const *a = ARS(m);
    REQUIRE(a != NULL);
    CHECK_EQ(a->status,DMR_APP_PARSED);
    CHECK_EQ(a->pdu_type,DMR_ARS_USER_REGISTRATION_ACK);
    CHECK(!a->has_value);
  }
  uint8_t const types[3] = {DMR_ARS_DEVICE_DEREGISTRATION, DMR_ARS_QUERY, DMR_ARS_USER_DEREGISTRATION};
  for(int i=0; i < 3; i++){
    ctx("type %u",types[i]);
    struct dmr_data_message const *m = classify_udp(4005,prefixed(OCTS((uint8_t)(0x30 | types[i]))),false);
    struct dmr_ars const *a = ARS(m);
    REQUIRE(a != NULL);
    CHECK_EQ(m->status,DMR_APP_PARSED);
    CHECK_EQ(a->pdu_type,types[i]);
  }
}

// DmrDataAppsArs, UnderMnisHeader
static void test_DmrDataAppsArs_UnderMnisHeader(void){
  struct dmr_data_packet const *packet = mnis_packet_of(0x33,ars_reg(true,"3119905","","",0x0));
  REQUIRE(packet->complete);
  struct dmr_data_message const *m = classify(packet,NULL);
  CHECK_EQ(m->kind,DMR_APP_MOTOROLA_ARS);
  CHECK_EQ(m->status,DMR_APP_PARSED);
  CHECK(m->over_mnis);
  REQUIRE(ARS(m) != NULL);
  CHECK(strcmp(ARS(m)->device_id,"3119905") == 0);
}

// DmrDataAppsArs, TruncatedAndImpossibleAreNotParsed
static void test_DmrDataAppsArs_TruncatedAndImpossibleAreNotParsed(void){
  oct *good = ars_reg(true,"3119905","jsmith","hunter2",0x0);
  for(size_t n=0; n < good->n; n++){
    ctx("cut %zu",n);
    size_t const mark = arena_mark();
    struct dmr_data_message const *m = classify_udp(4005,octs(good->v,n),false);
    CHECK_EQ(m->kind,DMR_APP_MOTOROLA_ARS);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    struct dmr_ars const *a = ARS(m);
    REQUIRE(a != NULL);
    CHECK(!a->has_device);
    CHECK(!a->has_user);
    CHECK(!a->has_password);
    arena_release(mark);
  }
  oct *const impossible[] = {
    prefixed(OCTS(0xF0,0x20,0x09,'1','2','3')),            // a device identifier longer than the message
    prefixed(OCTS(0xF0,0x20,0x03,'1',0x07,'3',0x00,0x00)), // a device identifier that is not text
    prefixed(OCTS(0xF0,0x20,0x01,'1',0x00,0x00,0xAA)),     // an octet after the last field
    prefixed(OCTS(0xF8,0x20)),                             // a PDU type sdrtrunk does not list
    prefixed(OCTS(0xBF)),                                  // an acknowledgement missing its extension octet
    prefixed(OCTS(0x34,0x00)),                             // a query with an octet after it
  };
  for(size_t i=0; i < sizeof impossible / sizeof impossible[0]; i++){
    ctx("impossible %zu",i);
    struct dmr_data_message const *m = classify_udp(4005,impossible[i],false);
    CHECK_EQ(m->kind,DMR_APP_MOTOROLA_ARS);
    if(!CHECK_EQ(m->status,DMR_APP_IDENTIFIED))
      fprintf(stderr,"    %s\n",adesc(m));
    REQUIRE(ARS(m) != NULL);
    CHECK(!ARS(m)->has_device);
    CHECK(!ARS(m)->has_value);
  }
}

static oct *tms_of(u16ch const *text,uint8_t sequence,bool ack_required){
  oct *o = oct_new();
  tms_text(o,text,sequence,ack_required);
  return o;
}

// DmrDataAppsTms, TextMessageAndAck
static void test_DmrDataAppsTms_TextMessageAndAck(void){
  struct dmr_data_message const *m = classify_udp(4007,tms_of(u"Engine 4 respond to 1200 Main St é中",9,true),false);
  CHECK_EQ(m->kind,DMR_APP_MOTOROLA_TMS);
  CHECK_EQ(dmr_app_family_of(m->kind),DMR_APP_FAMILY_TEXT);
  CHECK_EQ(m->status,DMR_APP_PARSED);
  struct dmr_tms const *t = TMS(m);
  REQUIRE(t != NULL);
  CHECK(t->length_ok);
  CHECK_EQ(t->pdu_type,DMR_TMS_TYPE_MESSAGE);
  CHECK(t->ack_required);
  REQUIRE(t->has_sequence);
  CHECK_EQ(t->sequence,9);
  REQUIRE(t->has_encoding);
  CHECK_EQ(t->encoding,DMR_TMS_ENCODING_UTF16LE);
  REQUIRE(t->has_text);
  CHECK(t->leading_crlf);
  CHECK_TEXT(&t->text,"Engine 4 respond to 1200 Main St \xC3\xA9\xE4\xB8\xAD");
  // sdrtrunk reads the text from the fifth octet on: it and this parser agree from the CR LF on
  CHECK_EQ(t->text_offset,6);

  // A surrogate pair survives
  struct dmr_data_message const *e = classify_udp(4007,tms_of(u"ok \U0001F692",1,false),false);
  struct dmr_tms const *emoji = TMS(e);
  REQUIRE(emoji != NULL);
  CHECK_EQ(e->status,DMR_APP_PARSED);
  CHECK_TEXT(&emoji->text,"ok \xF0\x9F\x9A\x92");
  CHECK(!emoji->ack_required);

  // The acknowledgement: 0xBF, no address, the sequence number
  struct dmr_data_message const *ack = classify_udp(4007,prefixed(OCTS(0xBF,0x00,0x09)),false);
  CHECK_EQ(ack->kind,DMR_APP_MOTOROLA_TMS);
  CHECK_EQ(ack->status,DMR_APP_PARSED);
  REQUIRE(TMS(ack) != NULL);
  CHECK(TMS(ack)->is_ack);
  CHECK(!TMS(ack)->has_text);
  CHECK_EQ(TMS(ack)->sequence,9);
}

// DmrDataAppsTms, TruncatedAndImpossibleAreNotParsed
static void test_DmrDataAppsTms_TruncatedAndImpossibleAreNotParsed(void){
  oct *good = tms_of(u"Engine 4 respond",3,false);
  for(size_t n=0; n < good->n; n++){
    ctx("cut %zu",n);
    size_t const mark = arena_mark();
    struct dmr_data_message const *m = classify_udp(4007,octs(good->v,n),false);
    CHECK_EQ(m->kind,DMR_APP_MOTOROLA_TMS);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    struct dmr_tms const *t = TMS(m);
    REQUIRE(t != NULL);
    CHECK(!t->has_text);
    CHECK_EQ(t->text.length,0);
    arena_release(mark);
  }
  oct *const rests[] = {
    OCTS(0xA0,0x00,0x81,0x04,0x0D,0x00,0x0A,0x00,'H',0x00,'i'),  // half a code unit
    OCTS(0xA0,0x00,0x81,0x04,0x3D,0xD8,'x',0x00),                 // a high surrogate alone
    OCTS(0xA0,0x40,0x81,0x04,'H',0x00),                           // an address past the end
    OCTS(0xA0,0x00,0x81,0x84,0x01,'H',0x00),                      // a third header octet
    OCTS(0xA0,0x00,0x81,0x04),                                    // a text message with no text
    OCTS(0xBF,0x00,0x09,0x00),                                    // an acknowledgement with more
    OCTS(0xA3,0x00,0x81,0x04,'H',0x00),                           // a PDU type with no reading
  };
  for(size_t i=0; i < sizeof rests / sizeof rests[0]; i++){
    ctx("impossible %zu",i);
    struct dmr_data_message const *m = classify_udp(4007,prefixed(rests[i]),false);
    CHECK_EQ(m->kind,DMR_APP_MOTOROLA_TMS);
    if(!CHECK_EQ(m->status,DMR_APP_IDENTIFIED))
      fprintf(stderr,"    %s\n",adesc(m));
    REQUIRE(TMS(m) != NULL);
    CHECK(!TMS(m)->has_text);
    CHECK(!TMS(m)->is_ack);
  }
  ctx("other encoding");
  // An encoding other than UTF-16LE: the header is read, no text is offered, Partial
  struct dmr_data_message const *other = classify_udp(4007,prefixed(OCTS(0xA0,0x00,0x81,0x02,'H','i')),false);
  CHECK_EQ(other->status,DMR_APP_PARTIAL);
  REQUIRE(TMS(other) != NULL);
  CHECK(!TMS(other)->has_text);
}

// DmrDataAppsIp, PortsNamedOnly
static void test_DmrDataAppsIp_PortsNamedOnly(void){
  struct { uint16_t port; enum dmr_app_kind kind; } const cases[] = {
    {4004, DMR_APP_MOTOROLA_XCMP},      {4008, DMR_APP_MOTOROLA_TELEMETRY},
    {4009, DMR_APP_MOTOROLA_OTAP},      {4012, DMR_APP_MOTOROLA_BATTERY_MANAGEMENT},
    {4013, DMR_APP_MOTOROLA_JOB_TICKET}, {5016, DMR_APP_UDP_OTHER},
  };
  oct *payload = OCTS(0x02,0x11,0x22,0x33,0x44);
  for(size_t i=0; i < sizeof cases / sizeof cases[0]; i++){
    ctx("port %u",cases[i].port);
    struct dmr_data_classify_trace trace;
    struct dmr_data_message const *m = classify(packet_of_sap(4,udp(cases[i].port,cases[i].port,payload,false),true,T_34),&trace);
    CHECK_EQ(m->kind,cases[i].kind);
    CHECK_EQ(m->status,DMR_APP_IDENTIFIED);
    CHECK_MEM(m->payload,m->payload_length,payload->v,payload->n);  // the octets are kept
    CHECK_EQ(trace.parsers_run,0);
    CHECK(trace.ip_split);
    CHECK_HAS(adesc(m),dmr_app_kind_name(cases[i].kind));
  }
  ctx("cellocator");
  // Cellocator: by its "MCGP" signature, on any port
  struct dmr_data_message const *cello = classify(packet_of_sap(4,udp(231,231,OCTS('M','C','G','P',0x00,0x01),false),true,T_34),NULL);
  CHECK_EQ(cello->kind,DMR_APP_CELLOCATOR);
  CHECK_EQ(cello->status,DMR_APP_IDENTIFIED);
  CHECK_EQ(classify(packet_of_sap(4,udp(231,231,OCTS('M','C','G','Q',0x00),false),true,T_34),NULL)->kind,DMR_APP_UDP_OTHER);
  ctx("reply");
  // A service answering from its port to another: the source port names it
  struct dmr_data_message const *reply = classify(packet_of_sap(4,udp(4005,50000,prefixed(OCTS(0xBF,0x02)),false),true,T_34),NULL);
  CHECK_EQ(reply->kind,DMR_APP_MOTOROLA_ARS);
  CHECK_EQ(reply->status,DMR_APP_PARSED);
}

// DmrDataAppsIp, IcmpOtherProtocolsAndNotIp
static void test_DmrDataAppsIp_IcmpOtherProtocolsAndNotIp(void){
  // An echo request with a good checksum
  oct *echo_d = oct_new();
  icmp_datagram(echo_d,8,0,OCTS(0x12,0x34,0x00,0x01,'p','i','n','g'));
  struct dmr_data_message const *echo = classify(packet_of_sap(4,echo_d,true,T_34),NULL);
  CHECK_EQ(echo->kind,DMR_APP_ICMP);
  CHECK_EQ(echo->status,DMR_APP_PARSED);
  REQUIRE_EQ(echo->body,DMR_APP_BODY_ICMP);
  CHECK_EQ(echo->u.icmp.type,8);
  CHECK_HAS(adesc(echo),"echo-request");
  // The same with its checksum spoiled: named, not parsed
  oct *bad = oct_new();
  icmp_datagram(bad,3,3,OCTS(0x00,0x00,0x00,0x00));
  bad->v[22] ^= 0x40;
  struct dmr_data_message const *spoiled = classify(packet_of_sap(4,bad,true,T_34),NULL);
  CHECK_EQ(spoiled->kind,DMR_APP_ICMP);
  CHECK_EQ(spoiled->status,DMR_APP_IDENTIFIED);
  CHECK_NE(spoiled->body,DMR_APP_BODY_ICMP);

  // TCP: IP, no more
  oct *zeros = oct_new();
  oct_resize(zeros,20);
  oct *tcp_d = oct_new();
  ip_datagram(tcp_d,6,zeros);
  struct dmr_data_message const *tcp = classify(packet_of_sap(4,tcp_d,true,T_34),NULL);
  CHECK_EQ(tcp->kind,DMR_APP_IP_OTHER);
  CHECK(tcp->over_ip);
  CHECK_EQ(tcp->ip.protocol,6);

  // SAP 4 with something that is not IPv4, and with an IPv4 header whose checksum fails: unknown
  oct *not_ip = oct_new();
  for(int i=0; i < 30; i++)
    oct_put(not_ip,0x61);
  struct dmr_data_message const *unknown = classify(packet_of_sap(4,not_ip,true,T_34),NULL);
  CHECK_EQ(unknown->kind,DMR_APP_UNKNOWN);
  CHECK_EQ(unknown->status,DMR_APP_IDENTIFIED);
  CHECK_MEM(unknown->payload,unknown->payload_length,not_ip->v,not_ip->n);  // unknown keeps the raw payload
  oct *bad_header = udp(4001,4001,lrrp_of(0x0D,OCTS(0x38)),false);
  bad_header->v[8] ^= 0x01;  // the TTL, without the checksum
  CHECK_EQ(classify(packet_of_sap(4,bad_header,true,T_34),NULL)->kind,DMR_APP_UNKNOWN);

  // Other SAPs: compressed IP and ARP are named; a reserved SAP is unknown
  oct *elevens = oct_new();
  for(int i=0; i < 20; i++)
    oct_put(elevens,0x11);
  CHECK_EQ(classify(packet_of_sap(3,elevens,true,T_34),NULL)->kind,DMR_APP_IP_COMPRESSED);
  CHECK_EQ(classify(packet_of_sap(2,elevens,true,T_34),NULL)->kind,DMR_APP_IP_COMPRESSED);
  CHECK_EQ(classify(packet_of_sap(5,elevens,true,T_34),NULL)->kind,DMR_APP_ARP);
  CHECK_EQ(classify(packet_of_sap(7,elevens,true,T_34),NULL)->kind,DMR_APP_UNKNOWN);
}

// DmrDataAppsIp, UdpChecksum
static void test_DmrDataAppsIp_UdpChecksum(void){
  oct *message = lrrp_of(0x0D,OCTS(0x22,0x01,0x05,0x38));
  struct dmr_data_message const *good = classify(packet_of_sap(4,udp(4001,4001,message,true),true,T_34),NULL);
  CHECK_EQ(good->status,DMR_APP_PARSED);
  CHECK(good->ip.udp_checksum_present);
  CHECK(good->ip.udp_checksum_ok);

  oct *spoiled = udp(4001,4001,message,true);
  spoiled->v[26] ^= 0x10;  // the UDP checksum itself
  struct dmr_data_message const *bad = classify(packet_of_sap(4,spoiled,true,T_34),NULL);
  CHECK_EQ(bad->kind,DMR_APP_MOTOROLA_LRRP);  // a complete packet's ports are as sent
  CHECK_EQ(bad->status,DMR_APP_IDENTIFIED);
  CHECK(LRRP(bad) == NULL);
}

// =====================================================================================================

struct test { char const *name; void (*fn)(void); };
#define T(f) {#f, f}
static struct test const Tests[] = {
  T(test_DmrDataHeader_Unconfirmed),
  T(test_DmrDataHeader_Confirmed),
  T(test_DmrDataHeader_Response),
  T(test_DmrDataHeader_ShortData),
  T(test_DmrDataHeader_Udt),
  T(test_DmrDataHeader_Proprietary),
  T(test_DmrDataHeader_CrcFailureIsNotParsed),
  T(test_DmrDataHeader_FromBurstWithErrors),
  T(test_DmrDataHeader_CommonFieldsAgreeWithOp25),
  T(test_DmrDataHeader_UnifiedSingleBlock),
  T(test_DmrIpUdp_SplitsIpv4Udp),
  T(test_DmrIpUdp_CompressedHeaderAsRecalled),
  T(test_DmrDataCrc_ThreeImplementationsAgree),
  T(test_DmrDataCrc_PolynomialIsSdrtrunksTable),
  T(test_DmrDataCrc_DetectsSingleBitsAndShortBursts),
  T(test_DmrDataBlock_EachRateDecodes),
  T(test_DmrDataBlock_Rate1IsThePayloadHalves),
  T(test_DmrDataPacket_EveryRateConfirmedAndUnconfirmedByteExact),
  T(test_DmrDataPacket_BlockCountsAndPadding),
  T(test_DmrDataPacket_CorruptedBlockFailsCrc9),
  T(test_DmrDataPacket_CorruptedLastBlockFailsCrc32),
  T(test_DmrDataPacket_ChannelDamage),
  T(test_DmrDataPacket_RetryOfTheSameSerialIsDeduplicated),
  T(test_DmrDataPacket_RetryRepairsAFailedBlock),
  T(test_DmrDataPacket_RetransmittedPacketIsMarked),
  T(test_DmrDataPacket_MissingBlock),
  T(test_DmrDataPacket_MissingLastBlockEndsByTimeoutFlushOrNextBurst),
  T(test_DmrDataPacket_MissingBlockWithoutAClock),
  T(test_DmrDataPacket_NewHeaderInterruptsAnUnfinishedPacket),
  T(test_DmrDataPacket_RepeatedHeader),
  T(test_DmrDataPacket_EncryptedPacketIsMarkedAndUntouched),
  T(test_DmrDataPacket_MnisSecondHeader),
  T(test_DmrDataPacket_HeaderOnlyAndOrphans),
  T(test_DmrDataPacket_InterruptedByOtherBursts),
  T(test_DmrDataPacket_ConfirmedShortDataHasConfirmedBlocks),
  T(test_DmrDataPacket_ShortDataUdtAndResponse),
  T(test_DmrDataPacket_IpUdpPacketEndToEnd),
  T(test_DmrDataPacket_InterleavedWithVoiceAndCsbkOnTheOtherSlot),
  T(test_DmrDataPacket_PacketsOnBothSlotsAtOnce),
  T(test_DmrDataPacket_DroppedBurstInAStream),
  T(test_DmrDataPacket_OtherCrcConventionsAreAConfigChange),
  T(test_DmrDataPacket_PureNoiseMakesNoPackets),
  T(test_DmrDataPacket_NoiseBlocksAfterARealHeaderAreNeverComplete),
  T(test_DmrDataPacket_NoisyChannelCompleteMeansExact),
  T(test_DmrDataPacket_DescribeHasNoPayload),
  T(test_DmrDataAppsHytera_SmsEncodings),
  T(test_DmrDataAppsHytera_RegistrationOnShortDataSap),
  T(test_DmrDataAppsHytera_OtherAndDamagedTokens),
  T(test_DmrDataAppsShortData_DefinedFormats),
  T(test_DmrDataAppsShortData_DefinedTextThatDoesNotCheckOut),
  T(test_DmrDataAppsUdt_TextFormatsAndNamedOnly),
  T(test_DmrDataAppsDispatch_ResponseBlocks),
  T(test_DmrDataAppsDispatch_EncryptedIsNeverParsed),
  T(test_DmrDataAppsDispatch_EncryptedPacketWhoseEncryptionHeaderWasLostIsNotParsed),
  T(test_DmrDataAppsDispatch_IncompleteWithoutAChecksumOfItsOwnIsNotParsed),
  T(test_DmrDataAppsDispatch_IncompleteWithAGoodUdpChecksumIsParsedAndMarked),
  T(test_DmrDataAppsDispatch_IncompleteVendorAndShortDataAreNamedFromHeaders),
  T(test_DmrDataAppsDispatch_DescribeNeverHoldsTextOrCoordinates),
  T(test_DmrDataAppsFuzz_RandomPayloadsRarelyLookValid),
  T(test_DmrDataAppsFuzz_RandomBodiesBehindACorrectLength),
  T(test_DmrDataAppsLrrp_TriggeredLocationOverUdp),
  T(test_DmrDataAppsLrrp_PositionShapesAndHemispheres),
  T(test_DmrDataAppsLrrp_ResultCodesAndVersion),
  T(test_DmrDataAppsLrrp_Requests),
  T(test_DmrDataAppsLrrp_UnderMnisHeader),
  T(test_DmrDataAppsLrrp_TruncatedAndImpossibleAreNotParsed),
  T(test_DmrDataAppsLrrp_UnknownTokenInAResponseIsPartial),
  T(test_DmrDataAppsArs_DeviceRegistration),
  T(test_DmrDataAppsArs_AcknowledgementsQueryAndDeregistration),
  T(test_DmrDataAppsArs_UnderMnisHeader),
  T(test_DmrDataAppsArs_TruncatedAndImpossibleAreNotParsed),
  T(test_DmrDataAppsTms_TextMessageAndAck),
  T(test_DmrDataAppsTms_TruncatedAndImpossibleAreNotParsed),
  T(test_DmrDataAppsIp_PortsNamedOnly),
  T(test_DmrDataAppsIp_IcmpOtherProtocolsAndNotIp),
  T(test_DmrDataAppsIp_UdpChecksum),
};

int main(int argc,char **argv){
  // mt19937's published check value: the 10000th draw from the default seed
  struct mt rng;
  mt_seed(&rng,5489);
  uint32_t v = 0;
  for(int i=0; i < 10000; i++)
    v = mt_next(&rng);
  if(v != 4123659995u){
    fprintf(stderr,"mt19937 is wrong: %u\n",v);
    return 2;
  }
  char const *only = argc > 1 ? argv[1] : NULL;
  int ran = 0;
  for(size_t i=0; i < sizeof Tests / sizeof Tests[0]; i++){
    if(only != NULL && strstr(Tests[i].name,only) == NULL)
      continue;
    Test_name = Tests[i].name + 5;
    Ctx[0] = '\0';
    long const failed_before = Failed;
    (*Tests[i].fn)();
    tfree_all();
    ran++;
    if(Failed != failed_before)
      fprintf(stderr,"FAILED %s (%ld)\n",Test_name,Failed - failed_before);
  }
  printf("%d tests run\n",ran);
  printf("%ld checks, %ld failed\n",Checks,Failed);
  return Failed == 0 ? 0 : 1;
}
