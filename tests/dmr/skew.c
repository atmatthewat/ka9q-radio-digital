// The voter's clock (review S3): a stream plays by its own sources' times only. Channel A carries a
// 10 s call; channel B, idle, reports a time AHEAD seconds ahead (another radiod's clock, or a session
// polling with the wrong clock). Every frame of A's call must play. Then the same with B also a source
// of the call, its copies 40 ms later and its clock 0.2 s ahead: still nothing lost.
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dmrvote.h"
static int Played,Lost;
static void endfn(void *a,struct dmr_vote_result const *r){ (void)a; Played += r->frames; Lost += r->lost; }
static int Bad;
static void run(char const *name,double ahead,bool b_source){
  Played = Lost = 0;
  struct dmr_voter *v = dmr_voter_create(NULL,DMR_VOTE_DELAY_MS * 1000000LL);
  dmr_voter_set_end_handler(v,endfn,NULL);
  int64_t t = 1000000000000LL;
  int64_t const skew = (int64_t)(ahead * 1e9);
  uint8_t bits[500][72];
  srandom(1);
  for(int i=0; i < 500; i++)
    for(int j=0; j < 72; j++)
      bits[i][j] = random() & 1;
  enum { A = 10011, B = 20021, TG = 7 };
  for(int i=0; i < 500; i++){
    dmr_voter_frame(v,TG,A * 10 + 1,"A",A,A,1,bits[i],t);
    dmr_voter_poll(v,A,t + 20000000);
    if(b_source)
      dmr_voter_frame(v,TG,B * 10 + 1,"B",B,B,1,bits[i],t + 40000000 + skew);
    dmr_voter_poll(v,B,t + 20000000 + skew);
    t += 20000000;
  }
  dmr_voter_source_end(v,TG,A,1);
  if(b_source)
    dmr_voter_source_end(v,TG,B,1);
  for(int k=0; k < 100; k++){
    t += 20000000;
    dmr_voter_poll(v,A,t);
    dmr_voter_poll(v,B,t + skew);
  }
  dmr_voter_destroy(v);
  bool const ok = Played == 500 && Lost == 0;
  printf("%s %s: %d played, %d lost\n",ok ? "ok  " : "FAIL",name,Played,Lost);
  Bad += !ok;
}
int main(void){
  run("idle channel 0.2 s ahead",0.2,false);
  run("idle channel 5 s ahead",5.0,false);
  run("idle channel 0.2 s behind",-0.2,false);
  run("second source, its clock 0.2 s ahead",0.2,true);
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
