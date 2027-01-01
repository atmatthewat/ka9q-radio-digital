// ysf-calls: ysfd's call log, on transmissions from the generator (ysfgen.c) through the receiver:
// CALL_START, CALL_UPDATE and CALL_END with the callsigns, a transmission whose header was missed,
// one without a terminator, VW, and text from the air that is not a callsign's. ysfd.c included, its
// main renamed, and its ysf_audio_destroy() caught, for the voice's counts
// Copyright 2026, Chris Hanson
#include "ysfaudio.h"
static struct ysf_audio_stats Audio_stats; // of the last decode's voice
static void caught_audio_destroy(struct ysf_audio *a){
  if(a != NULL)
    ysf_audio_get_stats(a,&Audio_stats);
  ysf_audio_destroy(a);
}
#define main ysfd_main
#define ysf_audio_destroy caught_audio_destroy
#include "ysfd.c"
#undef ysf_audio_destroy
#undef main
#include "ysfgen.h"

static int failures = 0, checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; if(failures < 40){ printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } } while(0)

// ysfd's log (its standard output) caught in a file: standard output's descriptor pointed at it, as
// assigning to stdout can't be done everywhere (musl's is const)
static FILE *Capture;
static int Saved_stdout = -1;
static void capture_start(void){
  fflush(stdout);
  Capture = tmpfile();
  Saved_stdout = dup(STDOUT_FILENO);
  if(Capture == NULL || Saved_stdout < 0 || dup2(fileno(Capture),STDOUT_FILENO) < 0){
    perror("ysf-calls: can't catch standard output");
    exit(1);
  }
}
// The log into 'log' (if not NULL), standard output back
static void capture_end(char *log,size_t size){
  fflush(stdout);
  dup2(Saved_stdout,STDOUT_FILENO);
  close(Saved_stdout);
  Saved_stdout = -1;
  if(log != NULL){
    rewind(Capture);
    size_t const got = fread(log,1,size - 1,Capture);
    log[got] = '\0';
  }
  fclose(Capture);
  Capture = NULL;
}

// For the voice checks: an output group (TTL 0, this host only), or NULL if there is no vocoder or the
// group can't be opened (no multicast here): then those checks are skipped, and audio_missing() says
// why
static struct p25_audio_group *audio_group(char const *name){
  if(p25_vocoder_name(P25_CODEC_AMBE2) == NULL)
    return NULL;
  return p25_audio_open(name,NULL,0,0,NULL);
}
static char const *audio_missing(char const *name){
  static char why[100];
  if(p25_vocoder_name(P25_CODEC_AMBE2) == NULL)
    return "no vocoder";
  snprintf(why,sizeof why,"can't open the output group %s",name);
  return why;
}

// If set, fields are padded with NULs, not spaces; and frame 0's destination, not ten '*'
static bool Nul_pad;
static char const *Dest = "**********";
static int Dgid = 12;   // dn_call()'s DG-ID

static void text(uint8_t *out,char const *s,int n){
  memset(out,Nul_pad ? 0 : ' ',(size_t)n);
  memcpy(out,s,strlen(s) < (size_t)n ? strlen(s) : (size_t)n);
}

// A DN transmission: a header (if 'header'), 'n' communication frames from frame number 'first', a
// terminator (if 'terminator'). Returns the frames' count
// If set, DN calls are sent with 8 frames a superframe and this position in frames 6 and 7
static uint8_t const *Position;

static int dn_call(int8_t *symbols,char const *src,char const *radio,bool header,int first,int n,bool terminator){
  int k = 0;
  struct gen_rng rng = { 5 };
  struct gen_frame f;
  memset(&f,0,sizeof f);
  char csd1[21];
  snprintf(csd1,sizeof csd1,"%-10s%s","**********",src);
  text(f.csd[0],csd1,20);
  text(f.csd[1],"",20);
  if(header){
    f.fich = gen_fich(0,0,0,6,2,Dgid);
    gen_build(&f,symbols + GEN_FRAME * k++);
  }
  for(int i=first; i < first + n; i++){
    int const ft = Position != NULL ? 7 : 6;
    int const fn = i % (ft + 1);
    f.fich = gen_fich(1,0,fn,ft,2,Dgid);
    switch(fn){
    case 0: text(f.dch,Dest,10); break;
    case 1: text(f.dch,src,10); break;
    case 5: memset(f.dch,' ',10); memcpy(f.dch + 5,radio,5); break;
    case 6: case 7:
      if(Position != NULL){
        memcpy(f.dch,Position + 10 * (fn - 6),10);
        break;
      }
      // fall through
    default: memset(f.dch,' ',10); break;
    }
    for(int b=0; b < 5; b++)
      for(int j=0; j < 49; j++)
        f.dn[b][j] = gen_next(&rng) & 1;
    gen_build(&f,symbols + GEN_FRAME * k++);
  }
  if(terminator){
    f.fich = gen_fich(2,0,0,6,2,Dgid);
    gen_build(&f,symbols + GEN_FRAME * k++);
  }
  return k;
}

// The frames through ysfd's decode thread (decode_task(), on this one), in blocks of 20 ms as radiod
// sends them; its log lines in 'log'. 'clock' (if >= 0): the blocks from that sample on carry the
// sender's time, the ones before none. From sample
// 'retune' on (if > 0) the blocks say another frequency
static int64_t const T0 = 1450000000LL * BILLION; // sender time of the stream's first sample
static long Jump_from = -1;  // from this sample (if >= 0), the sender's clock 2 s ahead
static long Block = 384;     // samples a block
static void decode_at(int8_t const *symbols,int nframes,char *log,size_t size,long clock,long retune){
  struct gen_mod_config const c = {
    .samprate = YSF_RX_SAMPRATE, .deviation = 2700, .start = 0.3, .tail = 1.0, .esn0_db = 20, .seed = 3,
  };
  long n = 0;
  float complex *iq = gen_modulate(&c,symbols,(long)nframes * GEN_FRAME,&n);
  static struct session session;
  memset(&session,0,sizeof session);
  memset(&Audio_stats,0,sizeof Audio_stats);
  session.ssrc = 446900;
  pthread_mutex_init(&session.qmutex,NULL);
  pthread_cond_init(&session.qcond,NULL);
  struct block **tail = &session.queue;
  for(long i=0; i < n; i += Block){
    int const count = (int)(n - i < Block ? n - i : Block);
    struct block *bp = calloc(1,sizeof *bp + (size_t)count * sizeof bp->samples[0]);
    bp->timestamp = (uint32_t)i;
    bp->samprate = YSF_RX_SAMPRATE;
    bp->frequency = retune > 0 && i >= retune ? 447.0e6 : 446.9e6;
    bp->time = clock >= 0 && i >= clock ? T0 + (int64_t)llrint(1e9 * i / YSF_RX_SAMPRATE) : 0;
    if(bp->time != 0 && Jump_from >= 0 && i >= Jump_from)
      bp->time += 2 * BILLION;
    bp->count = count;
    memcpy(bp->samples,iq + i,(size_t)count * sizeof bp->samples[0]);
    *tail = bp;
    tail = &bp->next;
  }
  atomic_store(&session.terminate,true); // what is queued, then the end
  free(iq);
  capture_start();
  decode_task(&session);
  capture_end(log,size);
  pthread_mutex_destroy(&session.qmutex);
  pthread_cond_destroy(&session.qcond);
}
static void decode(int8_t const *symbols,int nframes,char *log,size_t size){
  decode_at(symbols,nframes,log,size,0,0);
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

int main(void){
  static int8_t symbols[64 * GEN_FRAME];
  static char log[16384];
  char l[400];

  // A whole DN transmission: header, two superframes, terminator
  {
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,14,true);
    decode(symbols,n,log,sizeof log);
    printf("-- whole\n%s",log);
    CHECK(count(log,"CALL_START") == 1 && count(log,"CALL_END") == 1,"whole: %d starts, %d ends",count(log,"CALL_START"),count(log,"CALL_END"));
    line(log,"CALL_START",l,sizeof l);
    CHECK(strcmp(l,"CALL_START src=\"N0CALL\" dst=\"**********\" dgid=12 DN") == 0,"whole: \"%s\"",l);
    line(log,"CALL_UPDATE",l,sizeof l);
    CHECK(strcmp(l,"CALL_UPDATE src=\"N0CALL\" dst=\"**********\" radio=\"AB1CD\" dgid=12 DN") == 0,"whole: \"%s\"",l);
    CHECK(count(log,"CALL_UPDATE") == 1,"whole: %d updates",count(log,"CALL_UPDATE"));
    line(log,"CALL_END",l,sizeof l);
    CHECK(strcmp(l,"CALL_END src=\"N0CALL\" dst=\"**********\" radio=\"AB1CD\" dgid=12 DN end after 1.6 s, 1.4 s of voice") == 0,"whole: \"%s\"",l);
  }
  // The header missed: the source comes from the data channel, the destination first
  {
    int const n = dn_call(symbols,"N0CALL","AB1CD",false,0,14,true);
    decode(symbols,n,log,sizeof log);
    printf("-- no header\n%s",log);
    line(log,"CALL_START",l,sizeof l);
    CHECK(strcmp(l,"CALL_START src=? dst=? dgid=12 DN") == 0,"no header: \"%s\"",l);
    line(log,"CALL_UPDATE src=\"N0CALL\" dst",l,sizeof l); // the superframe's fields, at its end
    CHECK(strcmp(l,"CALL_UPDATE src=\"N0CALL\" dst=\"**********\" radio=\"AB1CD\" dgid=12 DN") == 0,"no header: \"%s\"",l);
    CHECK(count(log,"CALL_UPDATE") == 1 && count(log,"CALL_END") == 1,"no header: %d updates, %d ends",
          count(log,"CALL_UPDATE"),count(log,"CALL_END"));
  }
  // No terminator: the call ends when the lock is lost
  {
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,10,false);
    decode(symbols,n,log,sizeof log);
    printf("-- no terminator\n%s",log);
    line(log,"CALL_END",l,sizeof l);
    CHECK(strstr(l," DN lost after 1.1 s, 1.0 s of voice") != NULL,"no terminator: \"%s\"",l);
  }
  // Two transmissions back to back, the first without its terminator: two calls
  {
    int n = dn_call(symbols,"N0CALL","AB1CD",true,0,4,false);
    n += dn_call(symbols + GEN_FRAME * n,"N1CALL","EF2GH",true,0,8,true);
    decode(symbols,n,log,sizeof log);
    printf("-- back to back\n%s",log);
    CHECK(count(log,"CALL_START") == 2 && count(log,"CALL_END") == 2,"back to back: %d starts, %d ends",
          count(log,"CALL_START"),count(log,"CALL_END"));
    CHECK(strstr(log,"CALL_END src=\"N0CALL\" dst=\"**********\" dgid=12 DN new header after 0.5 s") != NULL,"back to back: the first's end");
    CHECK(strstr(log,"CALL_START src=\"N1CALL\"") != NULL,"back to back: the second's start");
  }
  // Text that is not a callsign's (garbage, which passes the CRC now and then): not taken
  {
    int const n = dn_call(symbols,"N0\nCA\x1bL\"","A\tB%C",true,0,7,true);
    decode(symbols,n,log,sizeof log);
    printf("-- text\n%s",log);
    line(log,"CALL_START",l,sizeof l);
    CHECK(strcmp(l,"CALL_START src=? dst=\"**********\" dgid=12 DN") == 0,"text: \"%s\"",l);
    CHECK(strstr(log,"radio=") == NULL,"text: the radio's ID taken");
    CHECK(count(log,"\n") == 2,"text: %d lines",count(log,"\n"));
  }
  // Fields padded with NULs: the callsign as it is
  {
    Nul_pad = true;
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,7,true);
    Nul_pad = false;
    decode(symbols,n,log,sizeof log);
    printf("-- NULs\n%s",log);
    line(log,"CALL_END",l,sizeof l);
    CHECK(strstr(l,"CALL_END src=\"N0CALL\" dst=\"**********\" radio=\"AB1CD\" dgid=12 DN end ") == l,"NULs: \"%s\"",l);
  }
  // A destination of five '*' and the radio's ID in frame 0, ten in the header: one destination, no update
  // for it each superframe
  {
    Dest = "*****AB1CD";
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,21,true);
    Dest = "**********";
    decode(symbols,n,log,sizeof log);
    printf("-- five '*'\n%s",log);
    CHECK(count(log,"CALL_UPDATE") == 1 && count(log,"dst=\"**********\"") == 3,"five '*': %d updates",
          count(log,"CALL_UPDATE"));
  }
  // VW: the callsigns from the header only
  {
    struct gen_rng rng = { 9 };
    struct gen_frame f;
    memset(&f,0,sizeof f);
    text(f.csd[0],"**********N0CALL",20);
    text(f.csd[1],"",20);
    int k = 0;
    f.fich = gen_fich(0,0,0,6,3,0);
    gen_build(&f,symbols + GEN_FRAME * k++);
    for(int i=0; i < 6; i++){
      f.fich = gen_fich(1,0,i,6,3,0);
      for(int b=0; b < 5; b++)
        for(int j=0; j < 144; j++)
          f.vw[b][j] = gen_next(&rng) & 1;
      gen_build(&f,symbols + GEN_FRAME * k++);
    }
    f.fich = gen_fich(2,0,0,6,3,0);
    gen_build(&f,symbols + GEN_FRAME * k++);
    decode(symbols,k,log,sizeof log);
    printf("-- VW\n%s",log);
    line(log,"CALL_START",l,sizeof l);
    CHECK(strcmp(l,"CALL_START src=\"N0CALL\" dst=\"**********\" dgid=0 VW") == 0,"VW: \"%s\"",l);
    line(log,"CALL_END",l,sizeof l);
    CHECK(strcmp(l,"CALL_END src=\"N0CALL\" dst=\"**********\" dgid=0 VW end after 0.8 s, 0.6 s of voice") == 0,"VW: \"%s\"",l);
  }
  // A callsign with a blank in it: quoted, so the next field is still one
  {
    int const n = dn_call(symbols,"AB1CD BOB","AB1CD",true,0,7,true);
    decode(symbols,n,log,sizeof log);
    printf("-- a blank in a callsign\n%s",log);
    line(log,"CALL_START",l,sizeof l);
    CHECK(strcmp(l,"CALL_START src=\"AB1CD BOB\" dst=\"**********\" dgid=12 DN") == 0,"a blank: \"%s\"",l);
  }
  // A call with a radio ID and no source (late entry), then a VW terminator from another station: its
  // callsigns, DG-ID and mode are not the call's, which ends as DN
  {
    int n = dn_call(symbols,"N0CALL","AB1CD",false,2,6,false);
    struct gen_frame f;
    memset(&f,0,sizeof f);
    text(f.csd[0],"**********N1CALL",20);
    text(f.csd[1],"",20);
    f.fich = gen_fich(2,0,0,6,3,34);
    gen_build(&f,symbols + (long)n++ * GEN_FRAME);
    decode(symbols,n,log,sizeof log);
    printf("-- another's VW terminator\n%s",log);
    CHECK(strstr(log,"CALL_END src=? dst=? radio=\"AB1CD\" dgid=12 DN end") != NULL,"another's VW terminator: the end");
    CHECK(count(log,"VW") == 0,"another's VW terminator: its mode taken");
  }
  // DN, then VW with no new header: the mode's change is a CALL_UPDATE, not left to CALL_END
  {
    int k = dn_call(symbols,"N0CALL","AB1CD",true,0,7,false);
    struct gen_rng rng = { 9 };
    struct gen_frame f;
    memset(&f,0,sizeof f);
    text(f.csd[0],"**********N0CALL",20);
    text(f.csd[1],"",20);
    for(int i=0; i < 4; i++){
      f.fich = gen_fich(1,0,i,6,3,12);
      for(int b=0; b < 5; b++)
        for(int j=0; j < 144; j++)
          f.vw[b][j] = gen_next(&rng) & 1;
      gen_build(&f,symbols + GEN_FRAME * k++);
    }
    f.fich = gen_fich(2,0,0,6,3,12);
    gen_build(&f,symbols + GEN_FRAME * k++);
    decode(symbols,k,log,sizeof log);
    printf("-- DN, then VW\n%s",log);
    CHECK(strstr(log,"CALL_UPDATE src=\"N0CALL\" dst=\"**********\" radio=\"AB1CD\" dgid=12 VW\n") != NULL,
          "DN, then VW: no CALL_UPDATE for the mode");
    CHECK(count(log,"CALL_START") == 1,"DN, then VW: %d calls",count(log,"CALL_START"));
  }
  // A terminator alone starts no call
  {
    struct gen_frame f;
    memset(&f,0,sizeof f);
    text(f.csd[0],"**********N0CALL",20);
    f.fich = gen_fich(2,0,0,6,2,0);
    gen_build(&f,symbols);
    decode(symbols,1,log,sizeof log);
    printf("-- terminator alone\n%s",log);
    CHECK(log[0] == '\0',"terminator alone: \"%s\"",log);
  }
  // Without the sender's time: a call's length still from the samples, not from how fast they came
  {
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,14,true);
    decode_at(symbols,n,log,sizeof log,-1,0);
    printf("-- no clock\n%s",log);
    CHECK(strstr(log,"DN end after 1.6 s, 1.4 s of voice") != NULL,"no clock: the call's length");
    // The sender's time found halfway through the call (years from ours): its length the same
    decode_at(symbols,n,log,sizeof log,(long)((0.3 + 0.8) * YSF_RX_SAMPRATE),0);
    printf("-- clock found in a call\n%s",log);
    CHECK(strstr(log,"DN end after 1.6 s, 1.4 s of voice") != NULL,"clock found in a call: the call's length");
  }
  // Retuned in the middle of a header: no call on either frequency from it
  {
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,0,false);
    // 0.3 s of noise, then 80 ms of the header, then the other frequency
    decode_at(symbols,n,log,sizeof log,0,(long)((0.3 + 0.08) * YSF_RX_SAMPRATE));
    printf("-- retuned\n%s",log);
    CHECK(count(log,"CALL_") == 0,"retuned: \"%s\"",log);
  }
  // Retuned in a call: it ends there, and the other frequency's frames are no part of it
  {
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,14,true);
    decode_at(symbols,n,log,sizeof log,0,(long)((0.3 + 0.75) * YSF_RX_SAMPRATE));
    printf("-- retuned in a call\n%s",log);
    CHECK(strstr(log,"446.900000 MHz CALL_END src=\"N0CALL\" dst=\"**********\" radio=\"AB1CD\" dgid=12 DN retuned") != NULL,
          "retuned in a call: its end");
    CHECK(strstr(log,"447.000000 MHz CALL_START src=?") != NULL,"retuned in a call: the rest, a call of its own there");
  }
  // Voice without the sender's time: the five blocks of a frame 20 ms apart, so no frame is taken as
  // lost (they were all stamped "now", and the audio layer filled four lost frames after each)
  struct p25_audio_group *g = audio_group("239.26.9.41");
  if(g != NULL){
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,14,true);
    struct gen_mod_config const c = {
      .samprate = YSF_RX_SAMPRATE, .deviation = 2700, .start = 0.3, .tail = 1.0, .esn0_db = 20, .seed = 3,
    };
    long ns = 0;
    float complex *iq = gen_modulate(&c,symbols,(long)n * GEN_FRAME,&ns);
    static struct session session;
    session.ssrc = 446901;
    struct decoder dec = { .sp = &session, .frequency = 446.9e6 };
    struct decoder * const dp = &dec;
    dp->audio = ysf_audio_create(g,session.ssrc);
    capture_start();
    start_receiver(dp,YSF_RX_SAMPRATE);
    dp->local_origin = gps_time_ns();
    for(long i=0; i < ns; i += 384){ // as fast as it goes: the clock is the samples'
      int const count = (int)(ns - i < 384 ? ns - i : 384);
      dp->block_start = dp->samples;
      ysf_rx_samples(dp->rx,iq + i,count);
      dp->samples += (uint64_t)count;
    }
    end_call(dp,"closed");
    capture_end(NULL,0);
    struct ysf_audio_stats st;
    ysf_audio_get_stats(dp->audio,&st);
    printf("-- audio, no clock: %llu frames, %llu lost, %llu spurts\n",(unsigned long long)st.frames,
           (unsigned long long)st.lost,(unsigned long long)st.spurts);
    CHECK(st.frames == 70 && st.lost == 0 && st.spurts == 1,"audio, no clock: %llu frames, %llu lost, %llu spurts",
          (unsigned long long)st.frames,(unsigned long long)st.lost,(unsigned long long)st.spurts);
    ysf_audio_destroy(dp->audio);
    delete_ysf_rx(dp->rx);
    free(iq);
    p25_audio_close(g);
  } else
    printf("-- audio: %s, not tested\n",audio_missing("239.26.9.41"));
  // A position: 45.00 S 78.00 W, as a DM32UV sends it
  {
    static uint8_t const dm32[20] = {
      0x00, 0x22, 0x62, 0x5f, 0x2b, 0x54, 0x35, 0x50, 0x30, 0x30,
      0x50, 0x6a, 0x58, 0x1c, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0x40,
    };
    Position = dm32;
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,24,true);
    Position = NULL;
    decode(symbols,n,log,sizeof log);
    printf("-- position\n%s",log);
    CHECK(strstr(log,"CALL_UPDATE src=\"N0CALL\" dst=\"**********\" radio=\"AB1CD\" lat=-45.00000 lon=-78.00000 dgid=12 DN\n") != NULL,
          "position: its CALL_UPDATE");
    CHECK(count(log,"CALL_UPDATE") == 1,"position: %d CALL_UPDATEs (logged again each superframe?)",count(log,"CALL_UPDATE"));
    CHECK(strstr(log,"lon=-78.00000 dgid=12 DN end after") != NULL,"position: in its CALL_END");
  }
  // A terminator from another station, ending a call not heard: the call ends, no other is made
  {
    int n = dn_call(symbols,"N0CALL","AB1CD",true,0,7,false);
    struct gen_frame f;
    memset(&f,0,sizeof f);
    text(f.csd[0],"**********N1CALL",20);
    text(f.csd[1],"",20);
    f.fich = gen_fich(2,0,0,6,2,12);
    gen_build(&f,symbols + (long)n++ * GEN_FRAME);
    decode(symbols,n,log,sizeof log);
    printf("-- another's terminator\n%s",log);
    CHECK(count(log,"CALL_START") == 1 && strstr(log,"DN new source") != NULL,"another's terminator: %d calls",
          count(log,"CALL_START"));
  }
  // The sender's clock 2 s ahead from halfway through a call: its voice one spurt, nothing lost
  if((g = audio_group("239.26.9.42")) != NULL){
    Audio_group = g;
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,14,true);
    Jump_from = (long)((0.3 + 0.8) * YSF_RX_SAMPRATE);
    decode(symbols,n,log,sizeof log);
    Jump_from = -1;
    Audio_group = NULL;
    p25_audio_close(g);
    printf("-- clock jump: %llu frames, %llu lost, %llu spurts\n%s",(unsigned long long)Audio_stats.frames,
           (unsigned long long)Audio_stats.lost,(unsigned long long)Audio_stats.spurts,log);
    CHECK(Audio_stats.frames == 70 && Audio_stats.lost == 0 && Audio_stats.spurts == 1,
          "clock jump: %llu frames, %llu lost, %llu spurts",(unsigned long long)Audio_stats.frames,
          (unsigned long long)Audio_stats.lost,(unsigned long long)Audio_stats.spurts);
    CHECK(strstr(log,"DN end after 1.6 s, 1.4 s of voice") != NULL,"clock jump: the call's length");
  } else
    printf("-- clock jump: %s, not tested\n",audio_missing("239.26.9.42"));
  // Another station in the same call (its header and the last one's terminator missed): a call of its
  // own, with nothing of the last one's: not its radio, not its position
  {
    static uint8_t const dm32[20] = {
      0x00, 0x22, 0x62, 0x5f, 0x2b, 0x54, 0x35, 0x50, 0x30, 0x30,
      0x50, 0x6a, 0x58, 0x1c, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0x40,
    };
    // Another callsign, another radio
    Position = dm32;
    int n = dn_call(symbols,"N0CALL","AB1CD",true,0,16,false);
    Position = NULL;
    n += dn_call(symbols + (long)n * GEN_FRAME,"N1CALL","EF2GH",false,0,14,true);
    decode(symbols,n,log,sizeof log);
    printf("-- another station\n%s",log);
    CHECK(strstr(log,"CALL_END src=\"N0CALL\" dst=\"**********\" radio=\"AB1CD\" lat=-45.00000 lon=-78.00000 dgid=12 DN new source") != NULL,
          "another station: the first call's end");
    CHECK(count(log,"CALL_START") == 2,"another station: %d calls",count(log,"CALL_START"));
    CHECK(strstr(log,"src=\"N1CALL\" dst=\"**********\" radio=\"AB1CD\"") == NULL,"another station: the first's radio");
    CHECK(strstr(log,"CALL_END src=\"N1CALL\" dst=\"**********\" radio=\"EF2GH\" dgid=12 DN end") != NULL,
          "another station: the second's end");
    // The same callsign, another radio: its position is not the first radio's
    Position = dm32;
    n = dn_call(symbols,"N0CALL","AB1CD",true,0,16,false);
    Position = NULL;
    n += dn_call(symbols + (long)n * GEN_FRAME,"N0CALL","EF2GH",false,0,14,true);
    decode(symbols,n,log,sizeof log);
    printf("-- another radio\n%s",log);
    CHECK(count(log,"CALL_START") == 2 && strstr(log,"DN new source") != NULL,"another radio: %d calls",
          count(log,"CALL_START"));
    CHECK(strstr(log,"CALL_END src=\"N0CALL\" dst=\"**********\" radio=\"EF2GH\" dgid=12 DN end") != NULL,
          "another radio: the second's end, without the position");
  }
  // Late entry: a station heard from its frame 2 (its callsign missed) with its radio and position,
  // then another (its header and the first's terminator missed): the second's callsign is never the
  // first's radio's or position's
  {
    static uint8_t const dm32[20] = {
      0x00, 0x22, 0x62, 0x5f, 0x2b, 0x54, 0x35, 0x50, 0x30, 0x30,
      0x50, 0x6a, 0x58, 0x1c, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0x40,
    };
    Position = dm32;
    int n = dn_call(symbols,"N0CALL","AB1CD",false,2,6,false);
    Position = NULL;
    n += dn_call(symbols + (long)n * GEN_FRAME,"N1CALL","EF2GH",false,0,16,true);
    decode(symbols,n,log,sizeof log);
    printf("-- late entry, another station\n%s",log);
    CHECK(strstr(log,"src=\"N1CALL\" dst=\"**********\" radio=\"AB1CD\"") == NULL,"late entry: the second's callsign with the first's radio");
    CHECK(strstr(log,"CALL_END src=? dst=? radio=\"AB1CD\" lat=-45.00000 lon=-78.00000 dgid=12 DN new source") != NULL,
          "late entry: the first's end");
    CHECK(strstr(log,"CALL_END src=\"N1CALL\" dst=\"**********\" radio=\"EF2GH\" dgid=12 DN end") != NULL,"late entry: the second's end");
  }
  // Another station whose frame 0 (its destination) comes before frame 1 (its source): the
  // destination is its, not the last station's
  {
    int n = dn_call(symbols,"N0CALL","AB1CD",true,0,14,false);
    Dest = "NEWDEST";
    n += dn_call(symbols + (long)n * GEN_FRAME,"N1CALL","EF2GH",false,0,14,true);
    Dest = "**********";
    decode(symbols,n,log,sizeof log);
    printf("-- destination first\n%s",log);
    CHECK(strstr(log,"src=\"N0CALL\" dst=\"NEWDEST\"") == NULL,"destination first: the first's with the second's destination");
    CHECK(strstr(log,"CALL_UPDATE src=\"N1CALL\" dst=\"NEWDEST\" radio=\"EF2GH\" dgid=12 DN\n") != NULL,"destination first: the second's fields");
  }
  // VW's first frame after the header, frame 0 of a superframe of two: data in blocks 0 to 2, voice in
  // 3 and 4 only. Header, frames 0 and 1, terminator: 7 blocks of voice
  {
    struct gen_rng rng = { 11 };
    struct gen_frame f;
    memset(&f,0,sizeof f);
    text(f.csd[0],"**********N0CALL",20);
    text(f.csd[1],"",20);
    int k = 0;
    f.fich = gen_fich(0,0,0,1,3,0);
    gen_build(&f,symbols + GEN_FRAME * k++);
    for(int i=0; i < 2; i++){
      f.fich = gen_fich(1,0,i,1,3,0);
      for(int b=0; b < 5; b++)
        for(int j=0; j < 144; j++)
          f.vw[b][j] = gen_next(&rng) & 1;
      gen_build(&f,symbols + GEN_FRAME * k++);
    }
    f.fich = gen_fich(2,0,0,1,3,0);
    gen_build(&f,symbols + GEN_FRAME * k++);
    decode(symbols,k,log,sizeof log);
    printf("-- VW, frame 0 of two\n%s",log);
    CHECK(strstr(log,"VW end after 0.4 s, 0.1 s of voice") != NULL,"VW, frame 0 of two: its voice");
  }
  // A call's FICH lost for 15 frames, its sync word not: 3 of them taken as voice, not all
  {
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,22,false);
    struct gen_rng rng = { 13 };
    for(int k=8; k < n; k++) // frames 7 to 21
      for(int i=20; i < 120; i++)
        symbols[(long)k * GEN_FRAME + i] = (int8_t)(2 * (int)(gen_next(&rng) & 3) - 3);
    decode(symbols,n,log,sizeof log);
    printf("-- FICH lost\n%s",log);
    CHECK(strstr(log,"DN lost after") != NULL && strstr(log,", 1.0 s of voice") != NULL,"FICH lost: its voice");
  }
  // The whole signal in one block: the lock found and lost in it, the call still ends as lost
  {
    int const n = dn_call(symbols,"N0CALL","AB1CD",true,0,10,false);
    Block = 1L << 30;
    decode(symbols,n,log,sizeof log);
    Block = 384;
    printf("-- one block\n%s",log);
    CHECK(strstr(log," DN lost after 1.1 s, 1.0 s of voice") != NULL,"one block: \"%s\"",log);
  }
  // A station's fields put with another's call at the edges: a late entry, another station's
  // terminator, a position with no callsign or radio ID, and a DG-ID from the wrong station
  {
    static uint8_t const dm32[20] = {
      0x00, 0x22, 0x62, 0x5f, 0x2b, 0x54, 0x35, 0x50, 0x30, 0x30,
      0x50, 0x6a, 0x58, 0x1c, 0x6c, 0x20, 0x1c, 0x20, 0x03, 0x40,
    };
    // Late entry with a radio ID and position, then another station's frames 0 to 2 and its
    // terminator (its radio ID never heard): its callsign is not put with the first's radio
    Position = dm32;
    int n = dn_call(symbols,"N0CALL","AB1CD",false,2,6,false);
    Position = NULL;
    n += dn_call(symbols + (long)n * GEN_FRAME,"N1CALL","EF2GH",false,0,3,true);
    decode(symbols,n,log,sizeof log);
    printf("-- late entry, another's terminator\n%s",log);
    CHECK(strstr(log,"src=\"N1CALL\"") == NULL,"late entry, another's terminator: its callsign taken");
    CHECK(strstr(log,"CALL_END src=? dst=? radio=\"AB1CD\" lat=-45.00000 lon=-78.00000 dgid=12 DN end") != NULL,
          "late entry, another's terminator: the end");
    // The same, the other station on another DG-ID: the call keeps its own
    Position = dm32;
    n = dn_call(symbols,"N0CALL","AB1CD",false,2,6,false);
    Position = NULL;
    Dgid = 99;
    n += dn_call(symbols + (long)n * GEN_FRAME,"N1CALL","EF2GH",false,0,3,true);
    Dgid = 12;
    decode(symbols,n,log,sizeof log);
    printf("-- late entry, another's terminator on another DG-ID\n%s",log);
    CHECK(strstr(log,"dgid=99") == NULL && strstr(log,"radio=\"AB1CD\" lat=-45.00000 lon=-78.00000 dgid=12 DN end") != NULL,
          "late entry, another's terminator on another DG-ID: its DG-ID taken");
    // Late entry into a station with no radio ID (a position, and nothing to say whose), then
    // another: the position is no one's
    Position = dm32;
    n = dn_call(symbols,"N0CALL","",false,2,6,false);
    Position = NULL;
    n += dn_call(symbols + (long)n * GEN_FRAME,"N1CALL","EF2GH",false,0,16,true);
    decode(symbols,n,log,sizeof log);
    printf("-- a position, no one's\n%s",log);
    CHECK(strstr(log,"lat=") == NULL,"a position, no one's: taken");
    // The same callsign on another radio, its destination first: not the first radio's
    n = dn_call(symbols,"N0CALL","AB1CD",true,0,14,false);
    Dest = "NEWDEST";
    n += dn_call(symbols + (long)n * GEN_FRAME,"N0CALL","EF2GH",false,0,14,true);
    Dest = "**********";
    decode(symbols,n,log,sizeof log);
    printf("-- same callsign, destination first\n%s",log);
    CHECK(strstr(log,"dst=\"NEWDEST\" radio=\"AB1CD\"") == NULL,"same callsign, destination first: the first radio's");
    CHECK(strstr(log,"CALL_UPDATE src=\"N0CALL\" dst=\"NEWDEST\" radio=\"EF2GH\"") != NULL,"same callsign, destination first: the second's");
    // Another station on another DG-ID: the first call ends with its own
    n = dn_call(symbols,"N0CALL","AB1CD",true,0,14,false);
    Dgid = 99;
    n += dn_call(symbols + (long)n * GEN_FRAME,"N1CALL","EF2GH",false,0,14,true);
    Dgid = 12;
    decode(symbols,n,log,sizeof log);
    printf("-- another DG-ID\n%s",log);
    CHECK(strstr(log,"CALL_END src=\"N0CALL\" dst=\"**********\" radio=\"AB1CD\" dgid=12 DN new source") != NULL,"another DG-ID: the first's end");
    CHECK(strstr(log,"CALL_END src=\"N1CALL\" dst=\"**********\" radio=\"EF2GH\" dgid=99 DN end") != NULL,"another DG-ID: the second's end");
    // The same station's DG-ID changed: an update
    n = dn_call(symbols,"N0CALL","AB1CD",true,0,7,false);
    Dgid = 99;
    n += dn_call(symbols + (long)n * GEN_FRAME,"N0CALL","AB1CD",false,0,7,true);
    Dgid = 12;
    decode(symbols,n,log,sizeof log);
    printf("-- DG-ID changed\n%s",log);
    CHECK(count(log,"CALL_START") == 1 && strstr(log,"CALL_UPDATE src=\"N0CALL\" dst=\"**********\" radio=\"AB1CD\" dgid=99 DN") != NULL,
          "DG-ID changed: no update");
  }
  // A failed FICH after a frame the framer did not deliver: the frame it is, by the frame numbers.
  // VW frame 0 of two (number 20), 21 not delivered, 22 with its FICH failed: frame 0 again, 2 blocks
  // of voice; 26, five frames after the last good FICH, none
  {
    static struct session session;
    session.ssrc = 446902;
    struct decoder dec = { .sp = &session, .frequency = 446.9e6 };
    static struct ysf_received r;
    memset(&r,0,sizeof r);
    capture_start();
    r.fich.valid = true;
    r.fich.value = gen_fich(1,0,0,1,3,0);
    r.number = 20;
    r.sync_found = true;
    on_frame(&dec,&r);
    uint64_t const first = dec.voice_frames;
    r.fich.valid = false;
    r.number = 22;
    r.time = 0.2;
    on_frame(&dec,&r);
    uint64_t const second = dec.voice_frames - first;
    r.number = 26;
    r.time = 0.6;
    on_frame(&dec,&r);
    uint64_t const third = dec.voice_frames - first - second;
    capture_end(NULL,0);
    printf("-- frame undelivered: %llu, %llu, %llu blocks\n",(unsigned long long)first,(unsigned long long)second,
           (unsigned long long)third);
    CHECK(first == 2 && second == 2 && third == 0,"frame undelivered: %llu, %llu, %llu blocks",
          (unsigned long long)first,(unsigned long long)second,(unsigned long long)third);
  }
  printf("%s: %d checks, %d failed\n",failures ? "FAILED" : "passed",checks,failures);
  return failures != 0;
}
