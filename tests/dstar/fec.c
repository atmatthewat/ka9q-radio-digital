// dstar-fec: D-STAR's channel coding (dstarfec.c) and slow data (dstarslow.c) against the generator
// (dstargen.c), written apart from them: the radio header through its code with errors, the AMBE's
// Golay words and mask, D-STAR's silence frame, and the slow data's header, text message and blocks
// Copyright 2026, Chris Hanson
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dstarfec.h"
#include "dstarslow.h"
#include "p25audio.h"
#include "dstargen.h"

#ifndef AMBE_EXPECTED
#define AMBE_EXPECTED 1 // the back end has AMBE (tests/Makefile: mbelib and the test back end)
#endif
static int failures = 0,checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; if(failures < 40){ printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } } while(0)

static uint8_t const No_flags[3] = { 0, 0, 0 };

static void soft(float *out,uint8_t const *bits,int n){
  for(int i=0; i < n; i++)
    out[i] = bits[i] ? 1.0f : -1.0f;
}

// Where bit j of the header's code goes on the air: written in rows of 24, sent by columns (the
// first 12 of 28 bits, the rest 27)
static int air_place(int j){
  int const r = j / 24,c = j % 24;
  return (c < 12 ? 28 * c : 28 * 12 + 27 * (c - 12)) + r;
}

static void header_tests(void){
  uint8_t octets[41],bits[660];
  uint8_t const flags[3] = { 0x40, 0x00, 0x00 };
  gen_header_octets(octets,flags,"AB1CD  G","AB1CD  B","CQCQCQ","N0CALL","DM32");
  CHECK(dstar_crc(octets,39) == (octets[39] | octets[40] << 8),"the CRC: %04x, generator %02x%02x",dstar_crc(octets,39),
        octets[40],octets[39]);
  gen_header_bits(bits,octets);
  float in[660];
  soft(in,bits,660);
  struct dstar_header h;
  bool ok = dstar_header_decode(&h,in);
  CHECK(ok && h.metric == 0,"a clean header: crc %d metric %.0f",ok,h.metric);
  CHECK(memcmp(h.my,"N0CALL  ",8) == 0 && memcmp(h.suffix,"DM32",4) == 0 && memcmp(h.ur,"CQCQCQ  ",8) == 0
        && memcmp(h.rpt1,"AB1CD  B",8) == 0 && memcmp(h.rpt2,"AB1CD  G",8) == 0 && h.flags[0] == 0x40,
        "its fields: my \"%s\" suffix \"%s\" ur \"%s\" rpt1 \"%s\" rpt2 \"%s\" flags %02x",h.my,h.suffix,h.ur,h.rpt1,h.rpt2,
        h.flags[0]);
  // Errors spread through the code (one in each 33 of its bits, 20 in all, wherever the interleaving
  // puts them on the air): the code corrects them
  struct gen_rng rng = { 99 };
  for(int trial=0; trial < 50; trial++){
    soft(in,bits,660);
    for(int k=0; k < 20; k++)
      in[air_place(33 * k + (int)(gen_next(&rng) % 33))] *= -1;
    ok = dstar_header_decode(&h,in);
    CHECK(ok && h.metric == 20,"20 spread errors: crc %d metric %.0f",ok,h.metric);
  }
  // Soft: weak wrong bits lose to strong right ones. Every bit of the first 100 wrong but weak, the
  // rest strong
  soft(in,bits,660);
  for(int i=0; i < 660; i++)
    in[i] *= i < 100 ? -0.1f : 1.0f;
  for(int i=0; i < 100; i += 3)
    in[i] *= -1; // a third of them right
  CHECK(dstar_header_decode(&h,in),"weak errors, soft: not decoded");
  // A header too damaged: the CRC fails
  soft(in,bits,660);
  for(int i=0; i < 660; i += 4)
    in[i] *= -1;
  CHECK(!dstar_header_decode(&h,in),"a quarter of the bits wrong: decoded");
  // Another header: the fields from the octets alone
  ok = dstar_header_fields(&h,octets);
  CHECK(ok && memcmp(h.my,"N0CALL  ",8) == 0,"the fields of octets");
  octets[30] ^= 1;
  CHECK(!dstar_header_fields(&h,octets),"an octet changed: its CRC passed");
}

static void ambe_tests(void){
  struct gen_rng rng = { 7 };
  int clean = 0;
  for(int trial=0; trial < 1000; trial++){
    uint8_t info[48],raw[72];
    for(int i=0; i < 48; i++)
      info[i] = (uint8_t)(gen_next(&rng) & 1);
    gen_ambe_bits(raw,info);
    struct dstar_ambe a;
    dstar_ambe_decode(&a,raw);
    clean += memcmp(a.bits,info,48) == 0 && a.errors[0] == 0 && a.errors[1] == 0;
    // Up to three errors in each Golay word's 23 bits: corrected and counted. (Its parity bit's own
    // error, below, isn't counted, as mbelib counts)
    int const e0 = trial % 4,e1 = (trial / 4) % 4;
    uint8_t bad[72];
    memcpy(bad,raw,72);
    int placed[2] = { 0, 0 };
    for(int k=0; k < 72 && (placed[0] < e0 || placed[1] < e1); k++){
      int const air = (int)(gen_next(&rng) % 72);
      // which word the air bit belongs to
      int word = -1;
      for(int i=0; i < 48; i++)
        if(Dstar_ambe_order[i] == air)
          word = i / 24;
      if(word < 0 || Dstar_ambe_order[23] == air || Dstar_ambe_order[47] == air || placed[word] >= (word == 0 ? e0 : e1)
         || bad[air] != raw[air])
        continue;
      bad[air] ^= 1;
      placed[word]++;
    }
    dstar_ambe_decode(&a,bad);
    CHECK(memcmp(a.bits,info,48) == 0 && a.errors[0] == e0 && a.errors[1] == e1,"errors %d and %d: got %d and %d%s",e0,e1,
          a.errors[0],a.errors[1],memcmp(a.bits,info,48) == 0 ? "" : ", wrong bits");
  }
  CHECK(clean == 1000,"clean frames: %d of 1000 decoded as sent",clean);
  // The unprotected bits are as sent, errors and all
  uint8_t info[48] = {0},raw[72];
  gen_ambe_bits(raw,info);
  raw[Dstar_ambe_order[60]] ^= 1;
  struct dstar_ambe a;
  dstar_ambe_decode(&a,raw);
  CHECK(a.bits[36] == 1 && a.errors[0] == 0 && a.errors[1] == 0,"an unprotected bit: as received");
  // The parity bits' own errors: not counted, the data right
  for(int i=0; i < 48; i++)
    info[i] = (uint8_t)(i % 3 == 0);
  gen_ambe_bits(raw,info);
  raw[Dstar_ambe_order[23]] ^= 1;
  raw[Dstar_ambe_order[47]] ^= 1;
  dstar_ambe_decode(&a,raw);
  CHECK(memcmp(a.bits,info,48) == 0 && a.errors[0] == 0 && a.errors[1] == 0,"the parity bits wrong: errors %d %d",
        a.errors[0],a.errors[1]);
  // Three errors and the parity bit's: four, a word too damaged to trust; its data count 4 too, so the
  // vocoder repeats the frame
  gen_ambe_bits(raw,info);
  for(int i=0; i < 3; i++)
    raw[Dstar_ambe_order[24 + 5 * i]] ^= 1;
  raw[Dstar_ambe_order[47]] ^= 1;
  dstar_ambe_decode(&a,raw);
  CHECK(a.errors[1] == 4 && a.data_errors[1] == 4,"three errors and the parity bit's: %d, data %d",a.errors[1],a.data_errors[1]);
  // Four in the data bits: Golay(23) "corrects" three more, to another codeword, and the parity fails
  for(int w=0; w < 2; w++){
    gen_ambe_bits(raw,info);
    for(int i=0; i < 4; i++)
      raw[Dstar_ambe_order[24 * w + 1 + 3 * i]] ^= 1;
    dstar_ambe_decode(&a,raw);
    CHECK(a.data_errors[w] == 4,"four data errors in c%d: errors %d, data %d",w,a.errors[w],a.data_errors[w]);
    struct p25_vocoder *v = p25_vocoder_create(P25_CODEC_AMBE);
    if(v != NULL){
      int16_t pcm[P25_AUDIO_FRAME];
      p25_vocoder_decode(v,pcm,info,0,0); // a good frame first, to repeat
      enum p25_voice const r = p25_vocoder_decode(v,pcm,a.bits,a.data_errors[0],a.data_errors[0] + a.data_errors[1]);
      CHECK(r == P25_VOICE_REPEAT,"four data errors in c%d through %s: %d, not repeated",w,p25_vocoder_name(P25_CODEC_AMBE),
            (int)r);
      p25_vocoder_destroy(v);
    }
  }

  // D-STAR's silence frame, as sent (octets lsb first): clean, b0 124
  static uint8_t const silence[9] = { 0x9e, 0x8d, 0x32, 0x88, 0x26, 0x1a, 0x3f, 0x61, 0xe8 };
  for(int i=0; i < 72; i++)
    raw[i] = (silence[i / 8] >> (i % 8)) & 1;
  dstar_ambe_decode(&a,raw);
  int b0 = a.bits[47];
  for(int i=0; i < 6; i++)
    b0 |= a.bits[i] << (6 - i);
  CHECK(a.errors[0] == 0 && a.errors[1] == 0 && b0 == 124,"the silence frame: errors %d %d, b0 %d",a.errors[0],a.errors[1],b0);
  // ... and the vocoder (if there is one) makes nothing of it
  struct p25_vocoder *v = p25_vocoder_create(P25_CODEC_AMBE);
  if(v != NULL){
    int16_t pcm[P25_AUDIO_FRAME];
    enum p25_voice const r = p25_vocoder_decode(v,pcm,a.bits,0,0);
    int loud = 0;
    for(int i=0; i < P25_AUDIO_FRAME; i++)
      loud += pcm[i] != 0;
    CHECK(r == P25_VOICE_MUTED && loud == 0,"the silence frame through %s: %d, %d samples not zero",
          p25_vocoder_name(P25_CODEC_AMBE),(int)r,loud);
    p25_vocoder_destroy(v);
  }
}

// A superframe's slow data through dstarslow.c: what it completed, or'ed
static int superframe(struct dstar_slow *s,uint8_t const blocks[10][6]){
  uint8_t frames[20][3],bits[24];
  gen_slow_blocks(frames,blocks);
  int got = dstar_slow_frame(s,0,bits); // the sync's frame
  for(int i=0; i < 20; i++){
    gen_slow_bits(bits,frames[i]);
    got |= dstar_slow_frame(s,i + 1,bits);
  }
  return got;
}
static void filler(uint8_t blocks[10][6]){
  memset(blocks,0x66,60);
}
// The header in blocks 0x55 (5 octets) and the last 0x51 (1), from block 'from'
static int header_blocks(uint8_t blocks[10][6],int from,uint8_t const octets[41],int start){
  int k = start;
  for(int b=from; b < 10 && k < 41; b++){
    int const n = 41 - k < 5 ? 41 - k : 5;
    blocks[b][0] = (uint8_t)(0x50 | n);
    memset(blocks[b] + 1,0x66,5);
    memcpy(blocks[b] + 1,octets + k,(size_t)n);
    k += n;
  }
  return k;
}
static void text_block(uint8_t block[6],int index,char const *message){
  block[0] = (uint8_t)(0x40 | index);
  memcpy(block + 1,message + 5 * index,5);
}

static void slow_tests(void){
  uint8_t octets[3] = { 0x12, 0x34, 0x56 },bits[24],back[3];
  gen_slow_bits(bits,octets);
  dstar_slow_octets(back,bits);
  CHECK(memcmp(back,octets,3) == 0,"slow data octets: %02x %02x %02x",back[0],back[1],back[2]);

  struct dstar_slow s;
  dstar_slow_reset(&s);
  uint8_t header[41],blocks[10][6];
  gen_header_octets(header,No_flags,"DIRECT","DIRECT","CQCQCQ","N0CALL","");
  // The header in the first 9 blocks of a superframe
  filler(blocks);
  header_blocks(blocks,0,header,0);
  int got = superframe(&s,blocks);
  CHECK((got & DSTAR_SLOW_HEADER) && memcmp(s.header.my,"N0CALL  ",8) == 0,"the slow data's header");
  // Begun in one superframe and ended in the next: it starts again with each superframe
  dstar_slow_reset(&s);
  filler(blocks);
  header_blocks(blocks,5,header,0);
  got = superframe(&s,blocks);
  filler(blocks);
  header_blocks(blocks,0,header,25);
  got |= superframe(&s,blocks);
  CHECK(!(got & DSTAR_SLOW_HEADER),"a header split between superframes taken");
  // A damaged one: its CRC fails
  dstar_slow_reset(&s);
  filler(blocks);
  header_blocks(blocks,0,header,0);
  blocks[2][3] ^= 0x20;
  CHECK(!(superframe(&s,blocks) & DSTAR_SLOW_HEADER),"a damaged slow data header taken");

  // The text message: its four blocks in one superframe
  char const *message = "Hello from N0CALL   ";
  dstar_slow_reset(&s);
  filler(blocks);
  for(int i=0; i < 4; i++)
    text_block(blocks[i],i,message);
  got = superframe(&s,blocks);
  CHECK((got & DSTAR_SLOW_MESSAGE) && strcmp(s.message,"Hello from N0CALL") == 0,"the message: \"%s\"",s.message);
  // Straddling two superframes: complete
  dstar_slow_reset(&s);
  filler(blocks);
  text_block(blocks[8],0,message);
  text_block(blocks[9],1,message);
  got = superframe(&s,blocks);
  filler(blocks);
  text_block(blocks[0],2,message);
  text_block(blocks[1],3,message);
  got |= superframe(&s,blocks);
  CHECK((got & DSTAR_SLOW_MESSAGE) && strcmp(s.message,"Hello from N0CALL") == 0,"a message over two superframes");
  // Blocks two superframes apart: too old to go together
  dstar_slow_reset(&s);
  filler(blocks);
  text_block(blocks[0],0,message);
  text_block(blocks[1],1,message);
  got = superframe(&s,blocks);
  filler(blocks);
  got |= superframe(&s,blocks);
  text_block(blocks[0],2,message);
  text_block(blocks[1],3,message);
  got |= superframe(&s,blocks);
  CHECK(!(got & DSTAR_SLOW_MESSAGE),"a message from blocks two superframes apart");
  // A block that changes starts it again: no hybrid of two messages
  dstar_slow_reset(&s);
  filler(blocks);
  for(int i=0; i < 3; i++)
    text_block(blocks[i],i,message);
  text_block(blocks[3],1,"xxxxxyyyyyzzzzzwwwww");
  got = superframe(&s,blocks);
  filler(blocks);
  text_block(blocks[0],3,message);
  got |= superframe(&s,blocks);
  CHECK(!(got & DSTAR_SLOW_MESSAGE),"a hybrid message: \"%s\"",s.message);
  // Unprintable characters as spaces
  dstar_slow_reset(&s);
  filler(blocks);
  for(int i=0; i < 4; i++)
    text_block(blocks[i],i,"Line\x01one\x7f           ");
  CHECK((superframe(&s,blocks) & DSTAR_SLOW_MESSAGE) && strcmp(s.message,"Line one") == 0,"unprintable: \"%s\"",s.message);

  // GPS: a D-PRS line in blocks of five characters
  dstar_slow_reset(&s);
  char line[128];
  {
    char const *packet = "N0CALL>API705,DSTAR*:!4250.12N/07836.45W>";
    char with_cr[100];
    snprintf(with_cr,sizeof with_cr,"%s\r",packet);
    snprintf(line,sizeof line,"$$CRC%04X,%s\r",dstar_crc((uint8_t const *)with_cr,(int)strlen(with_cr)),packet);
  }
  int const len = (int)strlen(line);
  got = 0;
  for(int at=0; at < len;){
    filler(blocks);
    for(int b=0; b < 10 && at < len; b++){
      int const n = len - at < 5 ? len - at : 5;
      blocks[b][0] = (uint8_t)(0x30 | n);
      memcpy(blocks[b] + 1,line + at,(size_t)n);
      at += n;
    }
    got |= superframe(&s,blocks);
  }
  CHECK((got & DSTAR_SLOW_POSITION) && fabs(s.gps.latitude - (42 + 50.12 / 60)) < 1e-9
        && fabs(s.gps.longitude + (78 + 36.45 / 60)) < 1e-9,"a D-PRS position in the slow data: %.5f %.5f",
        s.gps.latitude,s.gps.longitude);
  // A frame of a pair lost: the block is not made of halves of two
  dstar_slow_reset(&s);
  filler(blocks);
  for(int i=0; i < 4; i++)
    text_block(blocks[i],i,message);
  {
    uint8_t frames[20][3];
    gen_slow_blocks(frames,blocks);
    got = dstar_slow_frame(&s,0,bits);
    for(int i=0; i < 20; i++){
      if(i == 2) // frame 3, the first half of block 1
        continue;
      gen_slow_bits(bits,frames[i]);
      got |= dstar_slow_frame(&s,i + 1,bits);
    }
  }
  CHECK(!(got & DSTAR_SLOW_MESSAGE),"a message with a block's first half lost");
}

// Headers decoded on two threads at once, as two channels' would be: each its own, every time
struct header_thread {
  float in[660];
  char my[9];
  int wrong;
};
static void *decode_headers(void *arg){
  struct header_thread *t = arg;
  for(int i=0; i < 2000; i++){
    struct dstar_header h;
    if(!dstar_header_decode(&h,t->in) || memcmp(h.my,t->my,8) != 0)
      t->wrong++;
  }
  return NULL;
}
static void thread_tests(void){
  static struct header_thread t[2] = { { .my = "N0CALL  " }, { .my = "N1CALL  " } };
  pthread_t id[2];
  for(int k=0; k < 2; k++){
    uint8_t octets[41],bits[660];
    gen_header_octets(octets,No_flags,"DIRECT","DIRECT",k == 0 ? "CQCQCQ" : "AB1CD",k == 0 ? "N0CALL" : "N1CALL",
                      k == 0 ? "" : "TEST");
    gen_header_bits(bits,octets);
    soft(t[k].in,bits,660);
    CHECK(pthread_create(&id[k],NULL,decode_headers,&t[k]) == 0,"a thread");
  }
  for(int k=0; k < 2; k++){
    pthread_join(id[k],NULL);
    CHECK(t[k].wrong == 0,"two threads decoding headers: %d of 2000 wrong on thread %d",t[k].wrong,k);
  }
}

int main(void){
  // mbelib and the test back end serve D-STAR's AMBE: without it the voice checks below would skip, and pass
  if(AMBE_EXPECTED)
    CHECK(p25_vocoder_name(P25_CODEC_AMBE) != NULL,"built with a back end that has AMBE, but it has none: voice checks skipped");
  else if(p25_vocoder_name(P25_CODEC_AMBE) == NULL)
    printf("SKIPPED: the vocoder back end has no AMBE, voice not tested\n");
  header_tests();
  thread_tests();
  ambe_tests();
  slow_tests();
  printf("%s: %d checks, %d failed\n",failures == 0 ? "passed" : "FAILED",checks,failures);
  return failures != 0;
}
