// wordtest: the Reed-Solomon margin rule of p25p1unit.c (a decode with 2e + f = parity is refused)
// through p25_hdu_decode(), p25_tdulc_decode() and p25_ldu_decode(). Each case builds a valid
// word (the Reed-Solomon parity found by erasing it and decoding, the inner codewords by search),
// then erases or falsifies inner codewords:
//   - parity-many erasures and one wrong hexbit left standing: before the rule the decode
//     "succeeds" with wrong data; now it is refused
//   - parity-many erasures alone: refused now (accepted before, right by luck of no other error)
//   - two fewer erasures than the parity count: decoded right before and now
//   - errors and erasures one short of the parity count: decoded right before and now
//   wordtest  (prints PASS/FAIL lines; exit 1 if any FAIL)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "p25p1unit.h"
#include "dfec.h"
#include "rs63.h"

static int Fails;
static void check(bool ok,char const *what){ printf("%s %s\n",ok ? "PASS" : "FAIL",what); if(!ok) Fails++; }
static uint64_t S = 0x9e3779b97f4a7c15ULL;
static uint32_t rnd(void){ S ^= S << 13; S ^= S >> 7; S ^= S << 17; return (uint32_t)(S >> 11); }

static void put(uint8_t *b,uint32_t v,int n){ for(int i = 0; i < n; i++) b[i] = (v >> (n-1-i)) & 1; }
static uint32_t get(uint8_t const *b,int n){ uint32_t v = 0; for(int i = 0; i < n; i++) v = (v << 1) | b[i]; return v; }

// A valid RS word over nhex hexbits, hex[0] sent first, data first (as p25p1unit.c)
static void rs_word(int hex[],int nhex,int ndata){
  uint8_t sym[63] = {0};
  int eras[63];
  for(int i = 0; i < ndata; i++)
    hex[i] = rnd() & 63;
  for(int i = 0; i < ndata; i++) // the parity positions stay 0: they are erased
    sym[nhex-1-i] = (uint8_t)hex[i];
  for(int j = 0; j < nhex - ndata; j++)
    eras[j] = j; // the parity positions
  if(rs63_decode(sym,nhex-ndata,nhex,eras,nhex-ndata) < 0){ printf("FAIL could not build an RS word\n"); exit(1); }
  for(int i = 0; i < nhex; i++)
    hex[i] = sym[nhex-1-i];
}
// Inner codewords: the data bits first, the parity found by trying each value
static void golay18(uint8_t b[18],int data){
  for(uint32_t p = 0; p < 4096; p++){
    uint8_t w[18];
    put(w,(uint32_t)data << 12 | p,18);
    uint8_t c[18];
    memcpy(c,w,18);
    if(golay18_decode(c) == 0){ memcpy(b,w,18); return; }
  }
  printf("FAIL no Golay(18,6) codeword\n"); exit(1);
}
static void golay24(uint8_t b[24],int data){
  for(uint32_t p = 0; p < 4096; p++){
    uint8_t w[24];
    put(w,(uint32_t)data << 12 | p,24);
    uint8_t c[24];
    memcpy(c,w,24);
    if(golay24_decode(c) == 0){ memcpy(b,w,24); return; }
  }
  printf("FAIL no Golay(24,12) codeword\n"); exit(1);
}
static void hamming10(uint8_t b[10],int data){
  for(uint32_t p = 0; p < 16; p++){
    uint8_t w[10];
    put(w,(uint32_t)data << 4 | p,10);
    uint8_t c[10];
    memcpy(c,w,10);
    if(hamming10_decode(c) == 0){ memcpy(b,w,10); return; }
  }
  printf("FAIL no Hamming(10,6) codeword\n"); exit(1);
}
// An inner word its decoder refuses (an erasure for Reed-Solomon)
static void undecodable(uint8_t *b,int n,int (*dec)(uint8_t *)){
  for(;;){
    uint8_t w[24];
    put(w,rnd() & ((1u << n) - 1),n);
    uint8_t c[24];
    memcpy(c,w,(size_t)n);
    if(dec(c) < 0){ memcpy(b,w,(size_t)n); return; }
  }
}
static int g18(uint8_t *b){ return golay18_decode(b); }
static int g24(uint8_t *b){ return golay24_decode(b); }
static int h10(uint8_t *b){ return hamming10_decode(b); }

static bool same_data(struct p25_word const *w,int const hex[],int ndata){
  for(int i = 0; i < ndata; i++)
    if((int)get(w->bits + 6*i,6) != hex[i])
      return false;
  return true;
}

// HDU: 36 hexbits, RS(36,20,17): parity 16; one Golay(18,6) word per hexbit
static void hdu(int erase,int wrong,char const *what,bool want_ok){
  int hex[36];
  rs_word(hex,36,20);
  uint8_t bits[P25_HDU_BITS] = {0};
  for(int i = 0; i < 36; i++)
    golay18(bits + 18*i,hex[i]);
  for(int j = 0; j < erase; j++)
    undecodable(bits + 18*j,18,g18);                // hexbits 0 .. erase-1
  for(int j = 0; j < wrong; j++)
    golay18(bits + 18*(35-j),hex[35-j] ^ 1);        // a valid codeword of other data
  struct p25_word w;
  bool const ok = p25_hdu_decode(&w,bits);
  char buf[200];
  snprintf(buf,sizeof buf,"HDU, %d erased, %d wrong (2e+f = %d of 16): %s (got %s%s)",erase,wrong,2*wrong + erase,what,
           ok ? "decoded" : "refused",ok ? (same_data(&w,hex,20) ? ", right" : ", wrong data") : "");
  check(want_ok ? ok && same_data(&w,hex,20) : !ok,buf);
}
// TDULC: 24 hexbits, RS(24,12,13): parity 12; one Golay(24,12) word per two hexbits
static void tdulc(int erase_words,int wrong_words,char const *what,bool want_ok){
  int hex[24];
  rs_word(hex,24,12);
  uint8_t bits[P25_TDULC_BITS] = {0};
  for(int i = 0; i < 12; i++)
    golay24(bits + 24*i,hex[2*i] << 6 | hex[2*i+1]);
  for(int j = 0; j < erase_words; j++)
    undecodable(bits + 24*j,24,g24);
  for(int j = 0; j < wrong_words; j++)
    golay24(bits + 24*(11-j),(hex[22-2*j] << 6 | hex[23-2*j]) ^ 1); // the second hexbit of the pair wrong
  struct p25_word w;
  bool const ok = p25_tdulc_decode(&w,bits);
  char buf[200];
  snprintf(buf,sizeof buf,"TDULC, %d erased, %d wrong (2e+f = %d of 12): %s (got %s%s)",2*erase_words,wrong_words,2*wrong_words + 2*erase_words,what,
           ok ? "decoded" : "refused",ok ? (same_data(&w,hex,12) ? ", right" : ", wrong data") : "");
  check(want_ok ? ok && same_data(&w,hex,12) : !ok,buf);
}
// LDU2 encryption sync: 24 hexbits, RS(24,16,9): parity 8; one Hamming(10,6) word per hexbit
static void ldu2(int erase,int wrong,char const *what,bool want_ok){
  int hex[24];
  rs_word(hex,24,16);
  static uint8_t bits[P25_LDU_BITS];
  memset(bits,0,sizeof bits);
  for(int i = 0; i < 24; i++){
    uint8_t *b = bits + 288 + 184 * (i / 4) + 10 * (i % 4);
    hamming10(b,hex[i]);
  }
  for(int j = 0; j < erase; j++)
    undecodable(bits + 288 + 184 * (j / 4) + 10 * (j % 4),10,h10);
  for(int j = 0; j < wrong; j++){
    int const i = 23 - j;
    hamming10(bits + 288 + 184 * (i / 4) + 10 * (i % 4),hex[i] ^ 1);
  }
  static struct p25_ldu ldu;
  bool const ok = p25_ldu_decode(&ldu,10,bits,NULL);
  char buf[200];
  snprintf(buf,sizeof buf,"LDU2, %d erased, %d wrong (2e+f = %d of 8): %s (got %s%s)",erase,wrong,2*wrong + erase,what,
           ok ? "decoded" : "refused",ok ? (same_data(&ldu.word,hex,16) ? ", right" : ", wrong data") : "");
  check(want_ok ? ok && same_data(&ldu.word,hex,16) : !ok,buf);
}

int main(void){
  for(int k = 0; k < 3; k++){ // three random words of each
    hdu(16,0,"refused, no parity left to check it",false);
    hdu(14,1,"refused, no parity left to check it",false);
    hdu(14,0,"decoded right",true);
    hdu(13,1,"decoded right",true);
    tdulc(6,0,"refused, no parity left to check it",false);
    tdulc(5,1,"refused, no parity left to check it",false);
    tdulc(5,0,"decoded right",true);
    ldu2(8,0,"refused, no parity left to check it",false);
    ldu2(6,1,"refused, no parity left to check it",false);
    ldu2(6,0,"decoded right",true);
    ldu2(5,1,"decoded right",true);
  }
  // 16 erasures and a wrong hexbit standing: the case the margin is for
  int wrong_before = 0;
  for(int k = 0; k < 200; k++){
    int hex[36];
    rs_word(hex,36,20);
    uint8_t bits[P25_HDU_BITS] = {0};
    for(int i = 0; i < 36; i++)
      golay18(bits + 18*i,hex[i]);
    for(int j = 0; j < 16; j++)
      undecodable(bits + 18*j,18,g18);
    golay18(bits + 18*35,hex[35] ^ 1);
    struct p25_word w;
    if(p25_hdu_decode(&w,bits) && !same_data(&w,hex,20))
      wrong_before++;
  }
  char buf[120];
  snprintf(buf,sizeof buf,"HDU, 16 erased and 1 wrong, 200 words: %d decoded with wrong data",wrong_before);
  check(wrong_before == 0,buf);
  printf("%s: %d failed\n",Fails ? "FAIL" : "PASS",Fails);
  return Fails ? 1 : 0;
}
