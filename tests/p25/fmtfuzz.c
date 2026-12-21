// fmtfuzz: decode random messages of every family and format them into buffers of every
// size from 0 to 300, checking termination and the returned length
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "p25msg.h"
#include "p25p1msg.h"
int main(void){
  srand(7);
  struct p25_bandplan plan; p25_bandplan_init(&plan);
  for(int i = 0; i < 16; i++){ plan.band[i] = (struct p25_band){ .valid = true, .tdma = i & 1, .slots = i & 1 ? 2 : 1, .base_hz = 851006250, .spacing_hz = 6250 }; }
  char full[1024], small[310];
  long n = 0;
  for(int it = 0; it < 200000; it++){
    uint8_t b[64]; for(int k = 0; k < 64; k++) b[k] = rand();
    struct p25_msg m;
    switch(it % 6){
    case 0: p25_decode_tsbk(&m, b); break;
    case 1: p25_decode_lc(&m, b, it & 1); break;
    case 2: b[0] = (b[0] & 0xe0) | 0x17; b[1] = (b[1] & 0xc0) | 61; p25_decode_pdu(&m, b, 12 + 12 * (rand() % 5)); break;
    case 3: p25_decode_pdu(&m, b, 12 + rand() % 52); break;
    case 4: p25_decode_hdu(&m, b); break;
    case 5: p25_decode_es(&m, b); break;
    }
    int len = p25_format(full, sizeof full, &m, &plan);
    if(len != (int)strlen(full)){ printf("length mismatch\n"); return 1; }
    for(int sz = 0; sz < 300; sz += 1 + it % 7){
      memset(small, 'X', sizeof small);
      int l2 = p25_format(small, sz, &m, &plan);
      if(l2 != len){ printf("len %d vs %d at size %d\n", l2, len, sz); return 1; }
      if(sz > 0 && (strlen(small) != (size_t)(len < sz ? len : sz - 1) || strncmp(small, full, strlen(small)))){ printf("truncation wrong at %d: %s\n", sz, full); return 1; }
      if(small[sz] != 'X'){ printf("wrote past %d\n", sz); return 1; }
      n++;
    }
  }
  printf("fmtfuzz: %ld formats OK\n", n);
  return 0;
}
