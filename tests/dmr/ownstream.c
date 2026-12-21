// Two receivers of one frequency (two radiods: one channel SSRC) each hearing an unrelated private call
// on TS1 at once (a review, P2). Both go to the stream ssrc * 10 + 1, where copies of one call
// would be voted; these never line up, so the second must move to a stream of its own and be heard,
// not be dropped because its fallback is the same stream. dmrd.c included (its voice_frame()); each
// call 100 frames of different content
// Copyright 2026, Matthew Kaufman, KA6SQG
#define main dmrd_main
#include "dmrd.c"
#undef main
static int Played[8],Streams;
static uint32_t Stream_ssrc[8];
static void ended(void *arg,struct dmr_vote_result const *r){
  (void)arg;
  if(Streams < 8){
    Stream_ssrc[Streams] = r->ssrc;
    Played[Streams++] = r->frames;
  }
  printf("     stream %u: %d played, %d lost\n",r->ssrc,r->frames,r->lost);
}
int main(void){
  App_path = "ownstream";
  setlinebuf(stdout);
  Voter = dmr_voter_create(NULL,DMR_VOTE_DELAY_MS * 1000000LL);
  dmr_voter_set_end_handler(Voter,ended,NULL);
  static struct session s1,s2;
  static struct decoder d1,d2;
  s1.ssrc = s2.ssrc = 453425;
  s1.receiver = 1;
  s2.receiver = 2;
  d1.sp = &s1; d2.sp = &s2;
  d1.system_name = d2.system_name = "DMR";
  d1.frequency = d2.frequency = 453425000;
  int64_t t = 1000000000000LL;
  srandom(7);
  for(int i=0; i < 100; i++){
    struct dmr_chan_frame f;
    memset(&f,0,sizeof f);
    f.slot = 1; f.label = DMR_CHAN_CLEAR; f.group = false; f.destination = 1001; f.source = 2001;
    for(int j=0; j < DMR_VOICE_FRAME_BITS; j++) f.bits[j] = random() & 1;
    f.when = t;
    voice_frame(&d1,&f);
    f.destination = 1002; f.source = 2002;
    for(int j=0; j < DMR_VOICE_FRAME_BITS; j++) f.bits[j] = random() & 1;
    f.when = t + 7000000;
    voice_frame(&d2,&f);
    dmr_voter_poll(Voter,0,t + 20000000);
    t += 20000000;
  }
  dmr_voter_source_end(Voter,d1.slot[0].ssrc,1,1);
  dmr_voter_source_end(Voter,d2.slot[0].ssrc,2,1);
  for(int k=0; k < 400; k++){
    t += 20000000;
    dmr_voter_poll(Voter,0,t);
  }
  dmr_voter_destroy(Voter);
  int total = 0,distinct = 1;
  for(int i=0; i < Streams; i++){
    total += Played[i];
    for(int j=0; j < i; j++)
      distinct &= Stream_ssrc[i] != Stream_ssrc[j];
  }
  bool const ok = total == 200 && distinct;
  printf("%s two unrelated private calls on one SSRC from two receivers: %d frames played of 200, %d stream(s)\n",
         ok ? "ok  " : "FAIL",total,Streams);
  printf("%s\n",ok ? "ALL PASS" : "FAILED");
  return !ok;
}
