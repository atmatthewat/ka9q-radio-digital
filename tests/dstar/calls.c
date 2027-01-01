// dstar-calls: dstard's call log, on transmissions from the generator (dstargen.c) through the
// receiver: CALL_START, CALL_UPDATE and CALL_END with the header's callsigns, the slow data's text
// message and position, a transmission joined late (its callsigns from the slow data), one without
// its end, two back to back, another station's after a lost end and header, and text from the air
// that is not a callsign's. dstard.c included, its main renamed, and its dstar_audio_destroy()
// caught, for the voice's counts
// Copyright 2026, Chris Hanson
#include "dstaraudio.h"
static struct dstar_audio_stats Audio_stats; // of the last decode's voice
static void caught_audio_destroy(struct dstar_audio *a){
  if(a != NULL)
    dstar_audio_get_stats(a,&Audio_stats);
  dstar_audio_destroy(a);
}
#define main dstard_main
#define dstar_audio_destroy caught_audio_destroy
#include "dstard.c"
#undef dstar_audio_destroy
#undef main
#include "dstargen.h"

#ifndef AMBE_EXPECTED
#define AMBE_EXPECTED 1 // the back end has AMBE (tests/Makefile: mbelib and the test back end)
#endif
static int failures = 0,checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; if(failures < 40){ printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } } while(0)

enum { Max_bits = 200000 };

// What a transmission's slow data carries
struct slow_content {
  uint8_t const *header;      // the header's octets again (from the second superframe on), or NULL
  char const *message;        // 20 characters, or NULL
  char const *gps;            // a GPS line, or NULL
};

// The slow data of frames from 'first' (its place in its superframe) for 'n' frames: each superframe
// the header (if any), the message's four blocks, then the GPS line's blocks, filler after. The GPS
// line again from its start in the next superframe without the header after it has all been sent
static void slow_data(uint8_t (*out)[3],int first,int n,struct slow_content const *c){
  int const superframes = (first + n) / 21 + 1;
  int gps_at = 0;
  int const gps_len = c->gps != NULL ? (int)strlen(c->gps) : 0;
  for(int sf=0; sf < superframes; sf++){
    uint8_t blocks[10][6];
    memset(blocks,0x66,sizeof blocks);
    int b = 0;
    if(c->header != NULL && sf % 2 == 1){ // every other superframe: the header in 9 blocks
      for(int k=0; k < 41; k += 5,b++){
        int const len = 41 - k < 5 ? 41 - k : 5;
        blocks[b][0] = (uint8_t)(0x50 | len);
        memcpy(blocks[b] + 1,c->header + k,(size_t)len);
      }
    } else {
      if(gps_at == gps_len)
        gps_at = 0;
      if(c->message != NULL)
        for(int i=0; i < 4; i++,b++){
          blocks[b][0] = (uint8_t)(0x40 | i);
          memcpy(blocks[b] + 1,c->message + 5 * i,5);
        }
      for(; b < 10 && gps_at < gps_len; b++){
        int const len = gps_len - gps_at < 5 ? gps_len - gps_at : 5;
        blocks[b][0] = (uint8_t)(0x30 | len);
        memcpy(blocks[b] + 1,c->gps + gps_at,(size_t)len);
        gps_at += len;
      }
    }
    uint8_t frames[20][3];
    gen_slow_blocks(frames,blocks);
    for(int i=0; i < 20; i++){
      int const f = sf * 21 + 1 + i - first; // the transmission's frame
      if(f >= 0 && f < n)
        memcpy(out[f],frames[i],3);
    }
  }
}

// The header's repeaters and first flag octet: DIRECT, simplex, unless a test sets them
static char const *Rpt1 = "DIRECT",*Rpt2 = "DIRECT";
static uint8_t Flag0;

// A transmission; its bits appended at 'bits' from 'k', the new count returned
static long transmission(uint8_t *bits,long k,char const *my,char const *suffix,char const *ur,bool header,int first,int n,
                         bool end,struct slow_content const *content){
  struct gen_transmission t = { .preamble = header ? 64 : 0, .header = header, .frames = n, .first = first, .end = end };
  uint8_t const flags[3] = { Flag0, 0, 0 };
  gen_header_octets(t.header_octets,flags,Rpt2,Rpt1,ur,my,suffix);
  static uint8_t slow[2000][3];
  struct slow_content c = *content;
  if(c.header == (uint8_t const *)1)
    c.header = t.header_octets;
  slow_data(slow,first,n,&c);
  t.slow = slow;
  return k + gen_transmission(bits + k,&t);
}

// The bits through dstard's decode thread (decode_task(), on this one), in blocks of 20 ms as radiod
// sends them; its log lines in 'log'
static int64_t const T0 = 1450000000LL * BILLION; // sender time of the stream's first sample
static void decode(uint8_t const *bits,long nbits,char *log,size_t size){
  struct gen_mod_config const c = {
    .samprate = DSTAR_RX_SAMPRATE, .deviation = DSTAR_DEVIATION, .carrier = 150, .start = 0.3, .tail = 2.0, .esn0_db = 20,
    .seed = 3,
  };
  long n = 0;
  float complex *iq = gen_modulate(&c,bits,nbits,&n);
  static struct session session;
  memset(&session,0,sizeof session);
  memset(&Audio_stats,0,sizeof Audio_stats);
  session.ssrc = 446575;
  pthread_mutex_init(&session.qmutex,NULL);
  pthread_cond_init(&session.qcond,NULL);
  struct block **tail = &session.queue;
  long const Block = 384;
  for(long i=0; i < n; i += Block){
    int const count = (int)(n - i < Block ? n - i : Block);
    struct block *bp = calloc(1,sizeof *bp + (size_t)count * sizeof bp->samples[0]);
    bp->timestamp = (uint32_t)i;
    bp->samprate = DSTAR_RX_SAMPRATE;
    bp->frequency = 446.575e6;
    bp->time = T0 + (int64_t)llrint(1e9 * i / DSTAR_RX_SAMPRATE);
    bp->count = count;
    memcpy(bp->samples,iq + i,(size_t)count * sizeof bp->samples[0]);
    *tail = bp;
    tail = &bp->next;
  }
  atomic_store(&session.terminate,true); // what is queued, then the end
  free(iq);
  // dstard's log (its standard output) caught in a file: the descriptor pointed at it, as stdout
  // can't be assigned everywhere (musl's is const)
  fflush(stdout);
  FILE * const out = tmpfile();
  int const saved = dup(STDOUT_FILENO);
  if(out == NULL || saved < 0 || dup2(fileno(out),STDOUT_FILENO) < 0){
    perror("dstar-calls: can't catch standard output");
    exit(1);
  }
  decode_task(&session);
  fflush(stdout);
  dup2(saved,STDOUT_FILENO);
  close(saved);
  rewind(out);
  size_t const got = fread(log,1,size - 1,out);
  log[got] = '\0';
  fclose(out);
  pthread_mutex_destroy(&session.qmutex);
  pthread_cond_destroy(&session.qcond);
}
static int count(char const *log,char const *what){
  int k = 0;
  for(char const *p = log; (p = strstr(p,what)) != NULL; p++)
    k++;
  return k;
}
// The line with 'what' in it, from 'what' on
static char const *line(char const *log,char const *what,char *out,size_t size){
  char const *p = strstr(log,what);
  out[0] = '\0';
  if(p == NULL)
    return out;
  size_t n = strcspn(p,"\n");
  if(n >= size)
    n = size - 1;
  memcpy(out,p,n);
  out[n] = '\0';
  return out;
}

// A D-PRS line with 'packet' (short enough for one superframe's blocks), its CRC computed here
static void dprs(char *out,size_t size,char const *packet){
  char with_cr[100];
  snprintf(with_cr,sizeof with_cr,"%s\r",packet);
  // CRC-CCITT as D-STAR's, bit by bit, written apart from dstar_crc()
  uint16_t reg = 0xffff;
  for(char const *p = with_cr; *p != '\0'; p++)
    for(int b=0; b < 8; b++){
      int const in = ((uint8_t)*p >> b) & 1;
      int const o = reg & 1;
      reg >>= 1;
      if(in ^ o)
        reg ^= 0x8408;
    }
  snprintf(out,size,"$$CRC%04X,%s\r",(uint16_t)~reg,packet);
}

int main(void){
  static uint8_t bits[Max_bits];
  static char log[16384];
  char l[400];
  struct slow_content const none = { NULL, NULL, NULL };
  // mbelib and the test back end serve D-STAR's AMBE: without it the voice checks below would skip, and pass
  if(AMBE_EXPECTED)
    CHECK(p25_vocoder_name(P25_CODEC_AMBE) != NULL,"built with a back end that has AMBE, but it has none: voice checks skipped");
  else if(p25_vocoder_name(P25_CODEC_AMBE) == NULL)
    printf("SKIPPED: the vocoder back end has no AMBE, voice not tested\n");
  Audio_group = p25_audio_open("239.26.9.43",NULL,0,0,NULL); // ttl 0: this host only; for the voice's counts
  // The voice checks want a vocoder and the output group (none: no multicast here)
  bool const voice = p25_vocoder_name(P25_CODEC_AMBE) != NULL && Audio_group != NULL;
  if(p25_vocoder_name(P25_CODEC_AMBE) != NULL && Audio_group == NULL)
    printf("-- can't open the output group 239.26.9.43: voice not tested\n");

  // A whole transmission: header, two superframes (from frame 0), the end; the header again in the
  // slow data, and a message
  {
    struct slow_content const c = { (uint8_t const *)1, "Hello from N0CALL   ", NULL };
    long const n = transmission(bits,0,"N0CALL","TEST","CQCQCQ",true,0,63,true,&c);
    decode(bits,n,log,sizeof log);
    printf("-- whole\n%s",log);
    CHECK(count(log,"CALL_START") == 1 && count(log,"CALL_END") == 1,"whole: %d starts, %d ends",count(log,"CALL_START"),
          count(log,"CALL_END"));
    line(log,"CALL_START",l,sizeof l);
    CHECK(strcmp(l,"CALL_START src=\"N0CALL\" suffix=\"TEST\" dst=\"CQCQCQ\" rpt1=\"DIRECT\" rpt2=\"DIRECT\"") == 0,"whole: \"%s\"",l);
    line(log,"CALL_UPDATE",l,sizeof l);
    CHECK(strcmp(l,"CALL_UPDATE src=\"N0CALL\" suffix=\"TEST\" dst=\"CQCQCQ\" rpt1=\"DIRECT\" rpt2=\"DIRECT\" msg=\"Hello from N0CALL\"") == 0,
          "whole: \"%s\"",l);
    CHECK(count(log,"CALL_UPDATE") == 1,"whole: %d updates",count(log,"CALL_UPDATE"));
    line(log,"CALL_END",l,sizeof l);
    CHECK(strcmp(l,"CALL_END src=\"N0CALL\" suffix=\"TEST\" dst=\"CQCQCQ\" rpt1=\"DIRECT\" rpt2=\"DIRECT\" msg=\"Hello from N0CALL\" end after 1.3 s, "
          "1.3 s of voice") == 0,"whole: \"%s\"",l);
    if(!voice)
      printf("-- whole: no vocoder or no output group, voice not tested\n");
    else {
      CHECK(Audio_stats.spurts == 1 && Audio_stats.frames == 63 && Audio_stats.repeats == 0 && Audio_stats.muted == 0
            && Audio_stats.lost == 0,
            "whole: voice %llu spurts, %llu frames, %llu repeats, %llu muted, %llu lost",(unsigned long long)Audio_stats.spurts,
            (unsigned long long)Audio_stats.frames,(unsigned long long)Audio_stats.repeats,(unsigned long long)Audio_stats.muted,
            (unsigned long long)Audio_stats.lost);
    }
  }
  // Joined late (no header, from frame 5): the callsigns from the slow data's header
  {
    struct slow_content const c = { (uint8_t const *)1, NULL, NULL };
    long const n = transmission(bits,0,"N0CALL","","CQCQCQ",false,5,100,true,&c);
    decode(bits,n,log,sizeof log);
    printf("-- late\n%s",log);
    line(log,"CALL_START",l,sizeof l);
    CHECK(strcmp(l,"CALL_START src=? dst=?") == 0,"late: \"%s\"",l);
    line(log,"CALL_UPDATE",l,sizeof l);
    CHECK(strcmp(l,"CALL_UPDATE src=\"N0CALL\" dst=\"CQCQCQ\" rpt1=\"DIRECT\" rpt2=\"DIRECT\"") == 0,"late: \"%s\"",l);
    CHECK(count(log,"CALL_UPDATE") == 1 && count(log,"CALL_END") == 1,"late: %d updates, %d ends",count(log,"CALL_UPDATE"),
          count(log,"CALL_END"));
  }
  // A position (D-PRS) in the slow data, at 45 S 78 W (fictional), taken when the header after it says
  // the station is the call's
  {
    char gps[128];
    dprs(gps,sizeof gps,"N0CALL>APRS:!4500.00S/07800.00W>");
    struct slow_content const c = { (uint8_t const *)1, NULL, gps };
    long const n = transmission(bits,0,"N0CALL","","CQCQCQ",true,0,63,true,&c);
    decode(bits,n,log,sizeof log);
    printf("-- position\n%s",log);
    line(log,"CALL_UPDATE",l,sizeof l);
    CHECK(strcmp(l,"CALL_UPDATE src=\"N0CALL\" dst=\"CQCQCQ\" rpt1=\"DIRECT\" rpt2=\"DIRECT\" lat=-45.00000 lon=-78.00000") == 0,
          "position: \"%s\"",l);
  }
  // The D-PRS packet's sender: the call's station with an SSID is the call's; another is not, and its
  // position is dropped
  for(int k=0; k < 2; k++){
    char gps[128];
    dprs(gps,sizeof gps,k == 0 ? "N0CALL-9>APRS:!4500.00S/07800.00W>" : "N1CALL-9>APRS:!4500.00S/07800.00W>");
    struct slow_content const c = { (uint8_t const *)1, NULL, gps };
    long const n = transmission(bits,0,"N0CALL","","CQCQCQ",true,0,63,true,&c);
    decode(bits,n,log,sizeof log);
    printf("-- position from %s\n%s",k == 0 ? "the caller, an SSID" : "another",log);
    line(log,"CALL_END",l,sizeof l);
    CHECK((strstr(l," lat=-45.00000 lon=-78.00000 ") != NULL) == (k == 0),"position from %s: \"%s\"",
          k == 0 ? "the caller" : "another",l);
  }
  // An Icom radio's GPS message (NMEA mode): logged, if its callsign is the call's station
  for(int k=0; k < 2; k++){
    char const *gps = k == 0 ? "N0CALL  ,hi \"there\"          \r" : "N1CALL  ,hi there            \r";
    struct slow_content const c = { (uint8_t const *)1, NULL, gps };
    long const n = transmission(bits,0,"N0CALL","","CQCQCQ",true,0,63,true,&c);
    decode(bits,n,log,sizeof log);
    printf("-- GPS message from %s\n%s",k == 0 ? "the caller" : "another",log);
    line(log,"CALL_END",l,sizeof l);
    if(k == 0)
      CHECK(strcmp(l,"CALL_END src=\"N0CALL\" dst=\"CQCQCQ\" rpt1=\"DIRECT\" rpt2=\"DIRECT\" gpsmsg=\"hi 'there'\" end after 1.3 s, 1.3 s of voice") == 0,
            "GPS message: \"%s\"",l);
    else
      CHECK(strstr(l,"gpsmsg") == NULL && count(log,"CALL_UPDATE") == 0,"GPS message from another: \"%s\"",l);
  }
  // The caller's position, then another station's before any header in the slow data (none is sent):
  // the other's does not displace the caller's
  {
    char gps1[128],gps2[128],gps[256];
    dprs(gps1,sizeof gps1,"N0CALL-9>APRS:!4500.00S/07800.00W>");
    dprs(gps2,sizeof gps2,"N1CALL-9>APRS:!4400.00S/07700.00W>");
    snprintf(gps,sizeof gps,"%s%s",gps1,gps2);
    struct slow_content const c = { NULL, NULL, gps };
    // (two superframes: the caller's line and the start of the other's, then the rest of the other's)
    long const n = transmission(bits,0,"N0CALL","","CQCQCQ",true,0,42,true,&c);
    decode(bits,n,log,sizeof log);
    printf("-- the caller's position, then another's\n%s",log);
    line(log,"CALL_END",l,sizeof l);
    CHECK(strstr(l," lat=-45.00000 lon=-78.00000 ") != NULL,"the caller's position kept: \"%s\"",l);
  }
  // Joined late with no header at all: a GPS message and a D-PRS position name a sender no header
  // confirms, and are not taken; the same with its header, taken (so that the first's position was
  // there whole to be refused: the lock comes at frame 21, and the 77 characters, 50 a superframe,
  // start again in superframe 2 and end in 3); with a '$' in the message, read whole when the header
  // is there
  for(int k=0; k < 3; k++){
    char gps[256];
    if(k < 2){
      char p[128];
      dprs(p,sizeof p,"N0CALL-9>APRS:!4500.00S/07800.00W>");
      snprintf(gps,sizeof gps,"N0CALL  ,Hi                  \r%s",p);
    } else
      snprintf(gps,sizeof gps,"N0CALL  ,cost $5             \r");
    struct slow_content const c = { NULL, NULL, gps };
    long const n = transmission(bits,0,"N0CALL","","CQCQCQ",k > 0,0,105,true,&c);
    decode(bits,n,log,sizeof log);
    char const *what = k == 0 ? "no header, a GPS message and a position" : k == 1 ? "the same with its header"
      : "a GPS message with a '$'";
    printf("-- %s\n%s",what,log);
    line(log,"CALL_END",l,sizeof l);
    if(k == 0) // (the call decoded, and nothing of its position anywhere in the log, not for a moment)
      CHECK(strstr(l,"CALL_END src=? dst=? ") != NULL && strstr(log,"gpsmsg") == NULL && strstr(log,"lat=") == NULL,
            "no header: \"%s\"",l);
    else if(k == 1)
      CHECK(strstr(l," gpsmsg=\"Hi\" lat=-45.00000 lon=-78.00000 ") != NULL,"with its header: \"%s\"",l);
    else
      CHECK(strstr(l," gpsmsg=\"cost $5\" ") != NULL,"a '$' in the GPS message: \"%s\"",l);
  }
  // No end: the call ends when the lock is lost
  {
    long const n = transmission(bits,0,"N0CALL","","CQCQCQ",true,0,50,false,&none);
    decode(bits,n,log,sizeof log);
    printf("-- no end\n%s",log);
    line(log,"CALL_END",l,sizeof l);
    CHECK(strstr(l," lost after 1.0 s, 1.0 s of voice") != NULL,"no end: \"%s\"",l);
  }
  // Two back to back, the first without its end: two calls, the second from its header. The first
  // is lost in the second's preamble and header, which look like noise, or ends at its header
  {
    long n = transmission(bits,0,"N0CALL","","CQCQCQ",true,0,30,false,&none);
    n = transmission(bits,n,"N1CALL","","CQCQCQ",true,0,30,true,&none);
    decode(bits,n,log,sizeof log);
    printf("-- back to back\n%s",log);
    CHECK(count(log,"CALL_START") == 2 && count(log,"CALL_END") == 2,"back to back: %d starts, %d ends",
          count(log,"CALL_START"),count(log,"CALL_END"));
    line(log,"CALL_END src=\"N0CALL\"",l,sizeof l);
    CHECK(strstr(l," after 0.6 s, 0.6 s of voice") != NULL,"back to back: the first's end: \"%s\"",l);
    CHECK(strstr(log,"CALL_START src=\"N1CALL\" dst=\"CQCQCQ\"") != NULL,"back to back: the second's start");
  }
  // Another station's frames straight after the first's, its header and the first's end lost (the
  // frames keep their count): the slow data's header says it is another
  {
    struct slow_content const c = { (uint8_t const *)1, NULL, NULL };
    long n = transmission(bits,0,"N0CALL","","CQCQCQ",true,0,63,false,&c);
    n = transmission(bits,n,"N1CALL","","CQCQCQ",false,0,63,true,&c);
    decode(bits,n,log,sizeof log);
    printf("-- new source\n%s",log);
    CHECK(strstr(log,"CALL_END src=\"N0CALL\" dst=\"CQCQCQ\" rpt1=\"DIRECT\" rpt2=\"DIRECT\" new source") != NULL,"new source: the first's end");
    line(log,"CALL_START src=\"N1CALL\"",l,sizeof l);
    CHECK(strcmp(l,"CALL_START src=\"N1CALL\" dst=\"CQCQCQ\" rpt1=\"DIRECT\" rpt2=\"DIRECT\"") == 0,"new source: \"%s\"",l);
    CHECK(count(log,"CALL_START") == 2 && count(log,"CALL_END") == 2,"new source: %d starts, %d ends",count(log,"CALL_START"),
          count(log,"CALL_END"));
  }
  // As that, but the second sends a position or a message before its slow data's header: not the
  // first's, and dropped (it could be either's); the second's taken when sent again
  for(int k=0; k < 2; k++){
    char gps[128];
    dprs(gps,sizeof gps,"N1CALL>APRS:!4400.00S/07700.00W>");
    struct slow_content const first = { (uint8_t const *)1, NULL, NULL };
    struct slow_content const second = { (uint8_t const *)1, k == 1 ? "Hello from N1CALL   " : NULL, k == 0 ? gps : NULL };
    long n = transmission(bits,0,"N0CALL","","CQCQCQ",true,0,63,false,&first);
    n = transmission(bits,n,"N1CALL","","CQCQCQ",false,0,63,true,&second);
    decode(bits,n,log,sizeof log);
    printf("-- new source with %s\n%s",k == 0 ? "a position" : "a message",log);
    line(log,"CALL_END src=\"N0CALL\"",l,sizeof l);
    CHECK(strcmp(l,"CALL_END src=\"N0CALL\" dst=\"CQCQCQ\" rpt1=\"DIRECT\" rpt2=\"DIRECT\" new source after 2.1 s, 2.1 s of voice") == 0,
          "new source with %s: the first's end \"%s\"",k == 0 ? "a position" : "a message",l);
    line(log,"CALL_END src=\"N1CALL\"",l,sizeof l);
    CHECK(strstr(l,k == 0 ? " lat=-44.00000 lon=-77.00000 end" : " msg=\"Hello from N1CALL\" end") != NULL,
          "new source with %s: the second's end \"%s\"",k == 0 ? "a position" : "a message",l);
    CHECK(count(log,"CALL_UPDATE src=\"N0CALL\"") == 0,"new source with %s: %d updates of the first",
          k == 0 ? "a position" : "a message",count(log,"CALL_UPDATE src=\"N0CALL\""));
  }
  // An unchanged message with a quote, over five superframes: one update
  {
    struct slow_content const c = { (uint8_t const *)1, "Hello \"DSTAR\"       ", NULL };
    long const n = transmission(bits,0,"N0CALL","","CQCQCQ",true,0,105,true,&c);
    decode(bits,n,log,sizeof log);
    printf("-- quoted\n%s",log);
    CHECK(count(log,"CALL_UPDATE") == 1 && strstr(log,"msg=\"Hello 'DSTAR'\"") != NULL,"quoted: %d updates",
          count(log,"CALL_UPDATE"));
  }
  // Joined late: ALPHA (from the slow data's header), then a header copy with MY blank, then BRAVO: the
  // blank one names no one, so ALPHA's call and message stay ALPHA's, and BRAVO's call has no message
  {
    struct slow_content const a = { (uint8_t const *)1, "FROM ALPHA          ", NULL };
    struct slow_content const h = { (uint8_t const *)1, NULL, NULL };
    long n = transmission(bits,0,"ALPHA","","CQCQCQ",false,0,105,false,&a); // its message confirmed by a second header
    n = transmission(bits,n,"","","CQCQCQ",false,0,42,false,&h);
    n = transmission(bits,n,"BRAVO","","CQCQCQ",false,0,63,true,&h);
    decode(bits,n,log,sizeof log);
    printf("-- blank source\n%s",log);
    line(log,"CALL_END src=\"ALPHA\"",l,sizeof l);
    CHECK(strstr(l,"msg=\"FROM ALPHA\" new source") != NULL,"blank source: ALPHA's end \"%s\"",l);
    line(log,"CALL_END src=\"BRAVO\"",l,sizeof l);
    CHECK(l[0] != '\0' && strstr(l,"msg=") == NULL,"blank source: BRAVO's end \"%s\"",l);
    CHECK(count(log,"CALL_UPDATE src=? ") == 0 && count(log,"CALL_START") == 2,"blank source: %d starts",
          count(log,"CALL_START"));
  }
  // A slow drift, 0.000004 degrees a report: news each time it adds up to a step of the 5 decimals
  {
    static struct decoder d;
    memset(&d,0,sizeof d);
    int updates = 0,steps = 0;
    long last = 0;
    for(int k=0; k <= 10; k++){
      d.next_latitude = 45.000001 + 4e-6 * k;
      d.next_longitude = -78;
      d.pending_position = true;
      updates += take_pending(&d);
      long const r = lround(d.next_latitude * 1e5);
      steps += k == 0 || r != last;
      last = r;
    }
    CHECK(updates == steps && steps > 1 && lround(d.latitude * 1e5) == last,"drift: %d updates for %d steps, %.6f logged",
          updates,steps,d.latitude);
  }
  // Frames that are noise, or whose c0 is known wrong, are concealed (repeated), not read: not even
  // a silence code in them
  {
    struct dstar_audio *au = voice ? dstar_audio_create(Audio_group,446576) : NULL;
    if(voice)
      CHECK(au != NULL,"erasures: no voice output, though there is a vocoder");
    if(au != NULL){
      struct dstar_ambe f;
      memset(&f,0,sizeof f);
      for(int i=0; i < 48; i++)
        f.bits[i] = (uint8_t)(i % 3 == 0); // b0 72: speech
      int64_t when = T0;
      dstar_audio_frame(au,&f,when);
      f.errors[0] = f.data_errors[0] = 4;
      for(int i=0; i < 6; i++)
        f.bits[i] = (124 >> (6 - i)) & 1; // b0 124 (bit 47 0): a silence code
      f.bits[47] = 0;
      dstar_audio_frame(au,&f,when += 20000000);
      f.errors[0] = f.data_errors[0] = 0;
      f.errors[1] = 3; // noise, its data bits perhaps fewer
      f.data_errors[1] = 1;
      dstar_audio_frame(au,&f,when += 20000000);
      struct dstar_audio_stats s;
      dstar_audio_get_stats(au,&s);
      CHECK(s.frames == 3 && s.erased == 2 && s.repeats == 2 && s.muted == 0,
            "erasures: %llu frames, %llu erased, %llu repeated, %llu muted",(unsigned long long)s.frames,
            (unsigned long long)s.erased,(unsigned long long)s.repeats,(unsigned long long)s.muted);
      dstar_audio_destroy(au);
    } else
      printf("-- erasures: no vocoder or no output group, not tested\n");
  }
  // Text from the air that is not a callsign's: quotes and control characters
  {
    long const n = transmission(bits,0,"N0\"C\x01L","","   ECHO",true,0,21,true,&none);
    decode(bits,n,log,sizeof log);
    printf("-- odd text\n%s",log);
    line(log,"CALL_START",l,sizeof l);
    CHECK(strcmp(l,"CALL_START src=\"N0'C?L\" dst=\"ECHO\" rpt1=\"DIRECT\" rpt2=\"DIRECT\"") == 0,"odd text: \"%s\"",l);
  }
  // A frame that is noise (three corrections in c1) inside the message's second block, its slow data
  // wrong too: that block is dropped, so the message comes whole from the next superframe, right,
  // and never with the wrong character
  {
    struct slow_content const c = { (uint8_t const *)1, "Hello from N0CALL   ", NULL };
    long const n = transmission(bits,0,"N0CALL","","CQCQCQ",true,0,63,true,&c);
    long const frame3 = 64 + 15 + 660 + 3 * 96; // superframe 0, frame 3: block 1's first half
    bits[frame3 + 5] ^= 1; // air bits 5, 9 and 15 carry c1's code bits 24, 26 and 25
    bits[frame3 + 9] ^= 1;
    bits[frame3 + 15] ^= 1;
    bits[frame3 + 72 + 12] ^= 1; // a bit of one of the block's characters
    decode(bits,n,log,sizeof log);
    printf("-- noise in the message\n%s",log);
    CHECK(count(log,"msg=") > 0 && count(log,"msg=") == count(log,"msg=\"Hello from N0CALL\""),
          "noise in the message: a message other than the one sent, or none");
  }
  // Through a repeater: RPT1 and RPT2 the repeater's callsign with its module, blanks between, the
  // repeater flag set. Each field quoted whole, so a blank, a '/' or an '=' in one (a MY of
  // "N0/A R=X") is no other field
  {
    Rpt1 = "W1ABC  B";
    Rpt2 = "W1ABC  G";
    Flag0 = 0x40;
    struct slow_content const none = { NULL, NULL, NULL };
    long const n = transmission(bits,0,"N0/A R=X","RPTR","CQCQCQ",true,0,21,true,&none);
    Rpt1 = Rpt2 = "DIRECT";
    Flag0 = 0;
    decode(bits,n,log,sizeof log);
    printf("-- repeater\n%s",log);
    line(log,"CALL_START",l,sizeof l);
    CHECK(strcmp(l,"CALL_START src=\"N0/A R=X\" suffix=\"RPTR\" dst=\"CQCQCQ\" rpt1=\"W1ABC  B\" rpt2=\"W1ABC  G\" flags=400000") == 0,
          "repeater: \"%s\"",l);
  }
  if(Audio_group != NULL)
    p25_audio_close(Audio_group);
  printf("%s: %d checks, %d failed\n",failures == 0 ? "passed" : "FAILED",checks,failures);
  return failures != 0;
}
