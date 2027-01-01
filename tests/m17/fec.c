// m17-fec: M17's channel coding and link setup data against the specification's test vectors and
// against frames from the generator (m17gen.c), written apart from the decoder: the CRC, addresses,
// the link setup, stream and packet frames through the decoder clean and with symbol errors, the
// LICH's Golay words, TYPE, text and GNSS META, and packets put together again
// Copyright 2026, Chris Hanson
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "m17frame.h"
#include "m17gen.h"

static int failures = 0,checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; if(failures < 40){ printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } } while(0)

static float Symbols[192];

// A frame's symbols as levels, with 'wrong' of its payload symbols (none of the sync) moved to a
// neighbouring level
static void levels(int8_t const in[192],int wrong,struct gen_rng *rng){
  for(int i=0; i < 192; i++)
    Symbols[i] = in[i];
  for(int k=0; k < wrong; k++){
    int const i = 8 + (int)(gen_next(rng) % 184);
    float const v = Symbols[i];
    Symbols[i] = v == 3 ? 1 : v == -3 ? -1 : (gen_next(rng) & 1) ? v + 2 : v - 2;
  }
}

static void crc_vectors(void){
  // M17 2.2, section 3.6
  CHECK(m17_crc((uint8_t const *)"",0) == 0xFFFF,"empty: %04x",m17_crc((uint8_t const *)"",0));
  CHECK(m17_crc((uint8_t const *)"A",1) == 0x206E,"A: %04x",m17_crc((uint8_t const *)"A",1));
  CHECK(m17_crc((uint8_t const *)"123456789",9) == 0x772B,"123456789: %04x",m17_crc((uint8_t const *)"123456789",9));
  uint8_t all[256];
  for(int i=0; i < 256; i++)
    all[i] = (uint8_t)i;
  CHECK(m17_crc(all,256) == 0x1C31,"0-255: %04x",m17_crc(all,256));
  CHECK(gen_crc(all,256) == 0x1C31,"the generator's: %04x",gen_crc(all,256));
}

static void addresses(void){
  uint8_t a[6];
  char text[M17_ADDRESS_TEXT];
  gen_address(a,"AB1CD"); // the specification's example: 0x9FDD51
  CHECK(m17_address_value(a) == 0x9FDD51,"AB1CD: %llx",(unsigned long long)m17_address_value(a));
  CHECK(strcmp(m17_address_text(text,a),"AB1CD") == 0,"AB1CD: %s",text);
  static char const *const calls[] = { "N0CALL", "N0CALL/P", "W1AW-10", "KA9Q.RAD", "A", "999999999", "@ALL", "#M17-XLX" };
  for(size_t i=0; i < sizeof calls / sizeof calls[0]; i++){
    gen_address(a,calls[i]);
    CHECK(strcmp(m17_address_text(text,a),calls[i]) == 0,"%s: %s",calls[i],text);
  }
  memset(a,0,6);
  CHECK(strcmp(m17_address_text(text,a),"?000000000000") == 0,"0 is reserved: %s",text);
  uint8_t const forty9[6] = { 0xEE, 0x6B, 0x28, 0x00, 0x00, 0x00 };
  CHECK(m17_address_text(text,forty9)[0] == '?',"40^9 is reserved: %s",text);
  uint8_t const extended[6] = { 0xF4, 0x61, 0x09, 0x00, 0x00, 0x00 };
  CHECK(m17_address_text(text,extended)[0] == '?',"extended: %s",text);
  uint8_t const hash_last[6] = { 0xF4, 0x61, 0x08, 0xFF, 0xFF, 0xFF };
  CHECK(strcmp(m17_address_text(text,hash_last),"#........") == 0,"the last hash address, 40^8 - 1: %s",text);
}

static void lsf_frames(struct gen_rng *rng){
  uint8_t meta[14];
  for(int i=0; i < 14; i++)
    meta[i] = (uint8_t)(i * 17 + 3);
  uint8_t lsf[30],out[30];
  gen_lsf(lsf,"N0CALL","AB1CD",0x0005,meta);
  CHECK(m17_crc(lsf,30) == 0,"the generator's LSF passes its CRC");
  int8_t frame[192];
  gen_lsf_frame(frame,lsf);
  for(int i=0; i < 8; i++)
    CHECK(frame[i] == M17_sync[M17_KIND_LSF][i],"LSF sync symbol %d",i);
  int passed[12] = { 0 };
  for(int wrong=0; wrong < 12; wrong++)
    for(int trial=0; trial < 50; trial++){
      levels(frame,wrong,rng);
      float soft[M17_PAYLOAD_BITS];
      m17_payload_soft(soft,Symbols + 8);
      int errors = -1;
      bool const ok = m17_decode_lsf(out,soft,&errors);
      if(wrong == 0)
        CHECK(ok && errors == 0 && memcmp(out,lsf,30) == 0,"clean LSF: crc %d errors %d",ok,errors);
      if(ok && memcmp(out,lsf,30) == 0)
        passed[wrong]++;
      if(ok && wrong <= 3)
        CHECK(errors >= wrong && errors <= 2 * wrong,"%d symbols wrong, %d bits counted",wrong,errors);
    }
  // A symbol moved to its neighbour is one bit wrong (Gray coded), with full confidence: the punctured
  // code (rate 0.65) takes one always, and a few more nearly always (two of its words can be equally
  // close to what came, about 1 in 300 with two such errors: the Viterbi's choice is as good as the truth)
  for(int wrong=0; wrong <= 6; wrong++)
    CHECK(passed[wrong] >= (wrong <= 1 ? 50 : 46),"%d symbols wrong: %d of 50 decoded",wrong,passed[wrong]);
  CHECK(passed[11] > 25,"11 symbols wrong: %d of 50 decoded",passed[11]);
  // Any decode of a wrong frame fails its CRC rather than passing wrong
  struct m17_frame f;
  levels(frame,0,rng);
  m17_split_frame(&f,M17_KIND_LSF,Symbols);
  CHECK(f.lsf_valid && memcmp(f.lsf,lsf,30) == 0,"split as an LSF");
  for(int i=8; i < 192; i++)
    Symbols[i] = -Symbols[i];
  m17_split_frame(&f,M17_KIND_LSF,Symbols);
  CHECK(!f.lsf_valid,"an inverted LSF does not pass");
}

static void stream_frames(struct gen_rng *rng){
  uint8_t lsf[30];
  gen_lsf(lsf,"@ALL","N0CALL",0x0005,NULL);
  int passed = 0,trials = 0;
  for(int counter=0; counter < 6; counter++)
    for(int wrong=0; wrong < 8; wrong++){
      uint8_t payload[16];
      for(int i=0; i < 16; i++)
        payload[i] = (uint8_t)gen_next(rng);
      uint16_t const fn = (uint16_t)((counter * 1000 + wrong) | (wrong == 7 ? 0x8000 : 0));
      int8_t frame[192];
      gen_stream_frame(frame,lsf,counter,fn,payload);
      levels(frame,wrong,rng);
      struct m17_frame f;
      m17_split_frame(&f,M17_KIND_STREAM,Symbols);
      if(wrong == 0){
        CHECK(f.lich.valid && f.lich.corrected == 0 && f.lich.counter == counter
              && memcmp(f.lich.chunk,lsf + 5 * counter,5) == 0,"clean LICH %d",counter);
        CHECK(f.fn == fn && memcmp(f.payload,payload,16) == 0 && f.errors == 0,"clean stream frame %d: fn %04x errors %d",
              counter,f.fn,f.errors);
      }
      trials++;
      if(f.lich.valid && f.lich.counter == counter && memcmp(f.lich.chunk,lsf + 5 * counter,5) == 0 && f.fn == fn
         && memcmp(f.payload,payload,16) == 0)
        passed++;
    }
  CHECK(passed == trials,"stream frames with up to 7 symbols wrong: %d of %d",passed,trials);

  // The LICH's Golay words: up to three bits of a word corrected, four detected
  int8_t frame[192];
  uint8_t payload[16] = { 0 };
  gen_stream_frame(frame,lsf,3,7,payload);
  for(int k=0; k <= 4; k++){
    for(int i=0; i < 192; i++)
      Symbols[i] = frame[i];
    float soft[M17_PAYLOAD_BITS];
    m17_payload_soft(soft,Symbols + 8);
    // the second word's first k bits flipped, in the soft bits the LICH is read from
    for(int i=0; i < k; i++)
      soft[24 + 5 * i] = -soft[24 + 5 * i];
    struct m17_lich lich;
    m17_decode_lich(&lich,soft);
    if(k < 4)
      CHECK(lich.valid && lich.corrected == k && memcmp(lich.chunk,lsf + 15,5) == 0,"%d bits wrong in a word: valid %d corrected %d",
            k,lich.valid,lich.corrected);
    else
      CHECK(!lich.valid,"four bits wrong in a word: detected");
  }
  // A counter of 6 or 7 is not sent
  {
    for(int i=0; i < 192; i++)
      Symbols[i] = frame[i];
    float soft[M17_PAYLOAD_BITS];
    m17_payload_soft(soft,Symbols + 8);
    struct m17_lich lich;
    m17_decode_lich(&lich,soft);
    CHECK(lich.valid && lich.counter == 3,"counter 3");
  }
}

static void packets(struct gen_rng *rng){
  // Frames through the decoder and put together
  static char const text[] = "\x05" "Hello from the M17 packet test, more than one frame of it, with its NUL";
  int const length = (int)sizeof text; // the NUL included
  uint8_t lsf[30];
  gen_lsf(lsf,"N0CALL","AB1CD",0x0000,NULL);
  int8_t symbols[192 * 8];
  long const n = gen_packet(symbols,lsf,(uint8_t const *)text,length);
  int const frames = (int)(n / 192) - 3; // preamble, LSF, EoT
  CHECK(frames == (length + 2 + 24) / 25,"%d packet frames",frames);
  struct m17_packet p;
  m17_packet_reset(&p);
  enum m17_packet_state state = M17_PACKET_MORE;
  for(int k=0; k < frames; k++){
    levels(symbols + 192 * (2 + k),3,rng);
    for(int i=0; i < 8; i++)
      CHECK(Symbols[i] == M17_sync[M17_KIND_PACKET][i],"packet sync");
    struct m17_frame f;
    m17_split_frame(&f,M17_KIND_PACKET,Symbols);
    CHECK(f.errors <= 6,"packet frame %d: %d errors",k,f.errors);
    state = m17_packet_add(&p,f.packet);
    CHECK(state == (k == frames - 1 ? M17_PACKET_DONE : M17_PACKET_MORE),"frame %d: state %d",k,state);
  }
  CHECK(state == M17_PACKET_DONE && p.length == length && memcmp(p.data,text,(size_t)length) == 0,"the packet: %d bytes",p.length);
  int used = 0;
  CHECK(m17_packet_protocol(p.data,p.length,&used) == 5 && used == 1,"SMS");

  // Out of order, a bad CRC
  uint8_t frame[26];
  memset(frame,0,sizeof frame);
  m17_packet_reset(&p);
  frame[25] = 1 << 2; // counter 1 first
  CHECK(m17_packet_add(&p,frame) == M17_PACKET_BAD,"frame 1 first");
  frame[25] = 0;
  CHECK(m17_packet_add(&p,frame) == M17_PACKET_MORE,"frame 0 starts again");
  frame[25] = (uint8_t)((0x20 | 5) << 2);
  CHECK(m17_packet_add(&p,frame) == M17_PACKET_BAD,"zeros fail the CRC");
  m17_packet_reset(&p);
  uint8_t one[26] = { 'h', 'i', 0 };
  uint16_t const c = gen_crc(one,3);
  one[3] = (uint8_t)(c >> 8);
  one[4] = (uint8_t)c;
  one[25] = (uint8_t)((0x20 | 5) << 2);
  CHECK(m17_packet_add(&p,one) == M17_PACKET_DONE && p.length == 3,"one frame: %d",p.length);

  // The data type specifier (M17 2.2, section 4.3.2)
  static struct { uint8_t b[4]; int n; long v; } const specs[] = {
    { { 0x7F }, 1, 0x7F }, { { 0xC2, 0x80 }, 2, 0x80 }, { { 0xDF, 0xBF }, 2, 0x7FF },
    { { 0xE0, 0xA0, 0x80 }, 3, 0x800 }, { { 0xEF, 0xBF, 0xBF }, 3, 0xFFFF },
    { { 0xF0, 0x90, 0x80, 0x80 }, 4, 0x10000 }, { { 0xF7, 0xBF, 0xBF, 0xBF }, 4, 0x1FFFFF },
    { { 0xC1, 0xBF }, 2, -1 }, { { 0xE0, 0x80, 0x80 }, 3, -1 }, { { 0xC2, 0x00 }, 2, -1 }, { { 0x80 }, 1, -1 },
    { { 0xF8, 0x80, 0x80, 0x80 }, 4, -1 },
  };
  for(size_t i=0; i < sizeof specs / sizeof specs[0]; i++){
    long const v = m17_packet_protocol(specs[i].b,specs[i].n,&used);
    CHECK(v == specs[i].v && (v < 0 || used == specs[i].n),"specifier %zu: %ld (%d bytes)",i,v,used);
  }
  CHECK(m17_packet_protocol(specs[3].b,2,&used) == -1,"cut short");
}

static void type_and_meta(void){
  uint8_t lsf[30] = { 0 };
  // Signed, CAN 9, AES-256, voice+data, stream
  lsf[12] = 0x08 | (9 >> 1);
  lsf[13] = (uint8_t)((9 & 1) << 7 | 2 << 5 | 2 << 3 | 3 << 1 | 1);
  struct m17_type t = m17_type_of(lsf);
  CHECK(t.stream && t.data == M17_DATA_VOICE_DATA && t.encryption == M17_ENCRYPTION_AES && t.subtype == 2
        && t.signed_stream && t.can == 9,"TYPE");
  CHECK(strcmp(m17_encryption_name(t),"aes-256") == 0,"aes-256");
  CHECK(m17_meta_type(t) == M17_META_RESERVED,"encrypted: no META type");
  lsf[12] = 0;
  lsf[13] = 0x05 | 1 << 5;
  t = m17_type_of(lsf);
  CHECK(m17_encryption_name(t) == NULL && m17_meta_type(t) == M17_META_GNSS && t.data == M17_DATA_VOICE,"GNSS META");

  // Text: three blocks, in any order, the message as sent; then another
  struct m17_text text;
  m17_text_reset(&text);
  char out[M17_TEXT_MAX + 1];
  static char const message[] = "Hello from the M17 decoder, 3 blocks";
  uint8_t meta[14];
  int const order[3] = { 2, 0, 1 };
  for(int k=0; k < 3; k++){
    int const b = order[k];
    memset(meta,' ',14);
    meta[0] = (uint8_t)(0x70 | 1 << b);
    size_t const len = strlen(message);
    for(int i=0; i < 13 && 13 * (size_t)b + (size_t)i < len; i++)
      meta[1 + i] = (uint8_t)message[13 * b + i];
    bool const done = m17_text_add(&text,meta);
    CHECK(done == (k == 2),"block %d: complete %d",b,done);
  }
  m17_text_get(&text,out);
  CHECK(strcmp(out,message) == 0,"text: \"%s\"",out);
  CHECK(!m17_text_add(&text,meta),"the same block again: no news");
  meta[0] = 0x00;
  CHECK(!m17_text_add(&text,meta),"control byte 0: no text");
  meta[0] = 0x14; // block 3 of a one-block message
  CHECK(!m17_text_add(&text,meta),"a block outside the message");
  meta[0] = 0x51; // a map that is not 1, 3, 7 or 15
  CHECK(!m17_text_add(&text,meta),"a map with a hole");
  memset(meta,' ',14);
  meta[0] = 0x11;
  memcpy(meta + 1,"Short",5);
  CHECK(m17_text_add(&text,meta),"another message");
  m17_text_get(&text,out);
  CHECK(strcmp(out,"Short") == 0,"text: \"%s\"",out);
  // A block held that changes: another message, not half of each
  {
    static char const *const Messages[2] = { "OLD PART ONE OLD PART TWO", "NEW PART ONE NEW PART TWO" };
    uint8_t m[2][2][14];
    for(int k=0; k < 2; k++)
      for(int b=0; b < 2; b++){
        memset(m[k][b],' ',14);
        m[k][b][0] = (uint8_t)(0x30 | 1 << b);
        memcpy(m[k][b] + 1,Messages[k] + 13 * b,b == 0 ? 13 : strlen(Messages[k]) - 13);
      }
    m17_text_reset(&text);
    m17_text_add(&text,m[0][0]);
    CHECK(m17_text_add(&text,m[0][1]),"the old message");
    CHECK(!m17_text_add(&text,m[1][0]),"the new one's first block: not complete");
    m17_text_get(&text,out);
    CHECK(out[0] == '\0',"half a new message: \"%s\"",out);
    CHECK(m17_text_add(&text,m[1][1]),"the new one's second block");
    m17_text_get(&text,out);
    CHECK(strcmp(out,Messages[1]) == 0,"text: \"%s\"",out);
  }

  // GNSS: Mt Fuji's summit, 3776 m, 12.5 km/h bearing 270, radius 8 m, OpenRTX, handheld
  int32_t const lat = (int32_t)lround(35.36065 / 90.0 * 8388607.0), lon = (int32_t)lround(138.72750 / 180.0 * 8388607.0);
  uint16_t const alt = (uint16_t)lround((3776.0 + 500.0) * 2.0);
  uint16_t const speed = 25;
  uint8_t const g[14] = {
    0x12, (uint8_t)(0xF0 | 3 << 1 | (270 >> 8)), 270 & 0xFF,
    (uint8_t)(lat >> 16), (uint8_t)(lat >> 8), (uint8_t)lat,
    (uint8_t)(lon >> 16), (uint8_t)(lon >> 8), (uint8_t)lon,
    (uint8_t)(alt >> 8), (uint8_t)alt, (uint8_t)(speed >> 4), (uint8_t)((speed & 0xF) << 4), 0,
  };
  struct m17_gnss gnss;
  CHECK(m17_gnss_parse(&gnss,g),"GNSS parses");
  CHECK(fabs(gnss.latitude - 35.36065) < 1e-5 && fabs(gnss.longitude - 138.72750) < 1e-5,"position %.6f %.6f",
        gnss.latitude,gnss.longitude);
  CHECK(gnss.altitude == 3776.0 && gnss.speed == 12.5 && gnss.bearing == 270 && gnss.radius == 8 && gnss.source == 1
        && gnss.station == 2,"altitude %.1f speed %.1f bearing %d radius %d",gnss.altitude,gnss.speed,gnss.bearing,gnss.radius);
  // South and west; invalid fields
  int32_t const s = -(int32_t)lround(45.0 / 90.0 * 8388607.0), w = -(int32_t)lround(78.0 / 180.0 * 8388607.0);
  uint8_t g2[14] = { 0, 0x80, 0, (uint8_t)(s >> 16), (uint8_t)(s >> 8), (uint8_t)s, (uint8_t)(w >> 16), (uint8_t)(w >> 8), (uint8_t)w };
  CHECK(m17_gnss_parse(&gnss,g2) && gnss.position_valid && !gnss.altitude_valid,"position only");
  CHECK(fabs(gnss.latitude + 45.0) < 1e-5 && fabs(gnss.longitude + 78.0) < 1e-5,"45 S 78 W: %.6f %.6f",gnss.latitude,gnss.longitude);
  g2[1] = 0;
  CHECK(!m17_gnss_parse(&gnss,g2),"nothing valid");
  g2[1] = 0x80;
  g2[3] = 0x80;
  g2[4] = g2[5] = 0;
  CHECK(!m17_gnss_parse(&gnss,g2),"-2^23 is not sent");
}

int main(void){
  struct gen_rng rng = { 0x17171717 };
  crc_vectors();
  printf("-- CRC\n");
  addresses();
  printf("-- addresses\n");
  lsf_frames(&rng);
  printf("-- link setup frames\n");
  stream_frames(&rng);
  printf("-- stream frames, LICH\n");
  packets(&rng);
  printf("-- packets\n");
  type_and_meta();
  printf("-- TYPE, text, GNSS\n");
  printf("m17-fec: %d checks, %d failed\n",checks,failures);
  return failures != 0;
}
