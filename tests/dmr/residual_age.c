// How long the CRC learner keeps a residual (review: "a learned residual is forgotten after 8 others for
// its key, not after 20 lookups as documented"). A residual is forgotten only when the window (2 min)
// passes without it: not after so many lookups of its key, not to make room for another residual or
// another key. A key's table full of residuals still within the window takes no more until one ages out
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrmsg.h"

static int Bad;
static void check(char const *what,bool ok){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  Bad += !ok;
}
#define S 1000000ull // 1 s in us
static bool look(struct dmr_crc_learner *l,uint8_t opcode,uint32_t r,uint64_t t){
  return dmr_crc_learner_check(l,DMR_CRC_CHECK_CSBK,opcode,0x10,r,t);
}
int main(void){
  uint32_t const M = 0x1234; // the system's mask
  struct dmr_crc_learner l;
  {
    dmr_crc_learner_init(&l);
    uint64_t t = 1000 * S;
    look(&l,62,M,t);
    check("the mask on its second sighting: accepted",look(&l,62,M,t += S));
    for(uint32_t k=1; k <= 8; k++)
      look(&l,62,0x5000 + k,t += S); // noise: 8 other residuals for the key
    check("the mask after 8 other residuals for its key, within the window: still accepted",look(&l,62,M,t += S));
  }
  {
    dmr_crc_learner_init(&l);
    uint64_t t = 1000 * S;
    look(&l,62,M,t);
    look(&l,62,M,t += S);
    for(int k=0; k < 30; k++)
      look(&l,62,0x5000 + (uint32_t)(k % 4),t += S); // 30 lookups of 4 other residuals
    check("the mask after 30 lookups of its key without it, within the window: still accepted",look(&l,62,M,t += S));
  }
  {
    dmr_crc_learner_init(&l);
    uint64_t t = 1000 * S;
    look(&l,62,M,t);
    look(&l,62,M,t += S);
    t += 121 * S;
    check("the mask after 121 s without it: forgotten (a first sighting again)",!look(&l,62,M,t));
    check("... and accepted on the next",look(&l,62,M,t += S));
  }
  {
    dmr_crc_learner_init(&l);
    uint64_t t = 1000 * S;
    look(&l,62,M,t);
    for(uint32_t k=1; k <= 7; k++)
      look(&l,62,0x5000 + k,t += S);
    check("a residual seen once, then again after 7 others: accepted",look(&l,62,M,t += S));
    // The key now holds 8, all within the window: a ninth is not taken
    look(&l,62,0x6000,t += S);
    check("a ninth residual while 8 are within the window: not taken",!look(&l,62,0x6000,t += S));
    check("... the mask still accepted",look(&l,62,M,t += S));
    // 121 s on, the 7 seen once have aged out; the mask, seen at t, too. A new one is taken
    t += 121 * S;
    look(&l,62,0x6000,t);
    check("the window passed: room again, a new residual learned",look(&l,62,0x6000,t += S));
  }
  {
    dmr_crc_learner_init(&l);
    uint64_t t = 1000 * S;
    look(&l,62,M,t);
    look(&l,62,M,t += S);
    for(int k=0; k < 70; k++) // noise with 70 other opcode/FID keys: more than the 64 the table holds
      dmr_crc_learner_check(&l,DMR_CRC_CHECK_CSBK,(uint8_t)(k % 64),(uint8_t)(0x20 + k),0x7000,t += S / 2);
    check("the mask after 70 other keys within the window: still accepted",look(&l,62,M,t += S));
  }
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
