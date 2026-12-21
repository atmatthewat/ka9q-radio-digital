// RTP sequence numbers by SSRC (review S11): kept for the 256 streams that sent most recently, the
// stalest making room, so 100 channels' packet streams each count up by one. Since p25d def044f
// every packet takes its number in one step (take_seq())
// Copyright 2026, Matthew Kaufman, KA6SQG
#include "p25audio.c"
static int Bad;
static void check(char const *what,bool ok){ printf("%s %s\n",ok ? "ok  " : "FAIL",what); Bad += !ok; }
int main(void){
  static struct p25_audio_group g;
  pthread_mutex_init(&g.lock,NULL);
  // 100 streams send in turn, 5 times each; each starts at its own 'first'
  bool continuous = true;
  for(int round=0; round < 5; round++){
    for(uint32_t ssrc=1000; ssrc < 1100; ssrc++){
      uint16_t const seq = take_seq(&g,ssrc,(uint16_t)(ssrc * 7));
      if(seq != (uint16_t)(ssrc * 7 + round))
        continuous = false;
    }
  }
  check("100 streams sending in turn: each counts up by one",continuous);
  // One stream busy among 300 others: it keeps its numbering
  uint16_t want = 500;
  bool kept = take_seq(&g,1,500) == want++;
  for(uint32_t ssrc=2000; ssrc < 2300; ssrc++){
    take_seq(&g,ssrc,1);
    if(ssrc % 50 == 0)
      kept = kept && take_seq(&g,1,9999) == want++;
  }
  check("a stream sending every 50 others' sends, among 300: kept",kept && take_seq(&g,1,9999) == want);
  // A stream pushed out (256 others since) starts again at the sender's own count
  for(uint32_t ssrc=3000; ssrc < 3300; ssrc++)
    take_seq(&g,ssrc,1);
  check("a stream pushed out starts from the sender's count",take_seq(&g,1,4242) == 4242);
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
