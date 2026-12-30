// m17-calls: m17d's call and packet log, on transmissions from the generator (m17gen.c) through the
// receiver: CALL_START, CALL_UPDATE and CALL_END with the LSF's addresses and TYPE, a text message in
// two blocks from the LICH, a GNSS position, extended callsigns, an encrypted stream (not played), a
// signed one (its signer; its signature frames not voice), a stream joined late (its LSF from the
// LICH), another station's after a lost end and LSF, one without its end, and an SMS packet. m17d.c
// included, its main renamed, and its m17_audio_destroy() caught, for the voice's counts
// Copyright 2026, Chris Hanson
#include "m17audio.h"
static struct m17_audio_stats Audio_stats; // of the last decode's voice
static void caught_audio_destroy(struct m17_audio *a){
  if(a != NULL)
    m17_audio_get_stats(a,&Audio_stats);
  m17_audio_destroy(a);
}
#define main m17d_main
#define m17_audio_destroy caught_audio_destroy
#include "m17d.c"
#undef m17_audio_destroy
#undef main
#include "m17gen.h"

static int failures = 0,checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; if(failures < 40){ printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } } while(0)

enum { Max_symbols = 192 * 400 };
static int8_t Symbols[Max_symbols];

// A stream transmission's symbols appended at k: preamble and LSF (if 'lsf'), frames first .. first + n - 1,
// the end of stream bit and EoT (if 'end'); the LICH carries lich[] by superframe if nlich > 0
static long stream(long k,uint8_t const lsf[30],bool with_lsf,int first,int n,bool end,uint8_t (*lich)[30],int nlich){
  struct gen_stream t = { .preamble = with_lsf, .lsf = with_lsf, .frames = n, .first = first, .eos = end, .eot = end,
    .lich = lich, .nlich = nlich };
  memcpy(t.lsf_bytes,lsf,30);
  return k + gen_stream(Symbols + k,&t);
}

// The symbols through m17d's decode thread (decode_task(), on this one), in blocks of 20 ms as radiod
// sends them; its log lines in 'log'
static int64_t const T0 = 1450000000LL * BILLION; // sender time of the stream's first sample
static long Block = 384; // samples a block
static void decode(long nsym,char *log,size_t size){
  struct gen_mod_config const c = {
    .samprate = M17_RX_SAMPRATE, .deviation = M17_OUTER_DEVIATION, .carrier = 150, .start = 0.3, .tail = 2.0, .esn0_db = 20,
    .seed = 3,
  };
  long n = 0;
  float complex *iq = gen_modulate(&c,Symbols,nsym,&n);
  static struct session session;
  memset(&session,0,sizeof session);
  memset(&Audio_stats,0,sizeof Audio_stats);
  session.ssrc = 446875;
  pthread_mutex_init(&session.qmutex,NULL);
  pthread_cond_init(&session.qcond,NULL);
  struct block **tail = &session.queue;
  for(long i=0; i < n; i += Block){
    int const count = (int)(n - i < Block ? n - i : Block);
    struct block *bp = calloc(1,sizeof *bp + (size_t)count * sizeof bp->samples[0]);
    bp->timestamp = (uint32_t)i;
    bp->samprate = M17_RX_SAMPRATE;
    bp->frequency = 446.875e6;
    bp->time = T0 + (int64_t)llrint(1e9 * i / M17_RX_SAMPRATE);
    bp->count = count;
    memcpy(bp->samples,iq + i,(size_t)count * sizeof bp->samples[0]);
    *tail = bp;
    tail = &bp->next;
  }
  atomic_store(&session.terminate,true); // what is queued, then the end
  free(iq);
  FILE * const saved = stdout;
  FILE * const out = tmpfile();
  stdout = out;
  decode_task(&session);
  fflush(out);
  stdout = saved;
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
// The line with 'what' in it, from 'what' on; the n'th (from 0)
static char const *line(char const *log,char const *what,int nth,char *out,size_t size){
  char const *p = strstr(log,what);
  for(int i=0; i < nth && p != NULL; i++)
    p = strstr(p + 1,what);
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
#define EXPECT(what,nth,want) do { char l_[512]; line(log,what,nth,l_,sizeof l_); \
    CHECK(strcmp(l_,want) == 0,"\n  got  \"%s\"\n  want \"%s\"",l_,want); } while(0)

static bool Voice; // built with Codec 2
static void voice(double seconds,char const *what){
  if(!Voice)
    return;
  CHECK(llround(Audio_stats.frames * 0.04 * 10) == llround(seconds * 10),"%s: %.2f s of voice played",what,
        Audio_stats.frames * 0.04);
}

// META: text blocks (control byte, 13 bytes), GNSS, extended callsigns
static void text_meta(uint8_t meta[14],int blocks,int block,char const *text){
  memset(meta,' ',14);
  meta[0] = (uint8_t)(((1 << blocks) - 1) << 4 | 1 << block);
  size_t const len = strlen(text);
  for(int i=0; i < 13 && 13 * (size_t)block + (size_t)i < len; i++)
    meta[1 + i] = (uint8_t)text[13 * block + i];
}
static void gnss_meta(uint8_t meta[14],double lat,double lon,double alt){
  int32_t const a = (int32_t)lround(lat / 90.0 * 8388607.0), o = (int32_t)lround(lon / 180.0 * 8388607.0);
  uint16_t const h = (uint16_t)lround((alt + 500.0) * 2.0);
  uint8_t const m[14] = { 0x12, 0xC0, 0, (uint8_t)(a >> 16), (uint8_t)(a >> 8), (uint8_t)a, (uint8_t)(o >> 16),
    (uint8_t)(o >> 8), (uint8_t)o, (uint8_t)(h >> 8), (uint8_t)h, 0, 0, 0 };
  memcpy(meta,m,14);
}

int main(void){
  static char log[16384];
  Audio_group = p25_audio_open("239.26.9.44",NULL,0,0,NULL); // ttl 0: this host only; for the voice's counts
  Voice = m17_codec_name() != NULL;
  if(Voice)
    CHECK(Audio_group != NULL,"the voice's group");
  else
    printf("-- built without Codec 2: voice not tested\n");

  // A whole call: LSF, 30 frames, EoT; a two-block text message, block 0 in the LSF, block 1 in the
  // second superframe's LICH
  {
    static char const message[] = "Hello from N0CALL on M17";
    uint8_t meta[2][14],lsf[2][30];
    text_meta(meta[0],2,0,message);
    text_meta(meta[1],2,1,message);
    gen_lsf(lsf[0],"@ALL","N0CALL",0x0005,meta[0]);
    gen_lsf(lsf[1],"@ALL","N0CALL",0x0005,meta[1]);
    long const n = stream(0,lsf[0],true,0,30,true,lsf,2);
    decode(n,log,sizeof log);
    printf("-- whole\n%s",log);
    CHECK(count(log,"CALL_START") == 1 && count(log,"CALL_UPDATE") == 1 && count(log,"CALL_END") == 1,
          "whole: %d starts, %d updates, %d ends",count(log,"CALL_START"),count(log,"CALL_UPDATE"),count(log,"CALL_END"));
    EXPECT("CALL_START",0,"CALL_START src=N0CALL dst=@ALL voice");
    EXPECT("CALL_UPDATE",0,"CALL_UPDATE src=N0CALL dst=@ALL voice msg=\"Hello from N0CALL on M17\"");
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice msg=\"Hello from N0CALL on M17\" end after 1.2 s, 1.2 s of voice");
    voice(1.2,"whole");
  }
  // Joined late: no preamble, no LSF, frame 40 first; the LSF from the LICH. Its voice is played from
  // there (the LSF says it may be)
  {
    uint8_t lsf[30];
    gen_lsf(lsf,"AB1CD","N0CALL",0x0005 | 3 << 8,NULL); // CAN 6
    long const n = stream(0,lsf,false,40,24,true,NULL,0);
    decode(n,log,sizeof log);
    printf("-- late\n%s",log);
    EXPECT("CALL_START",0,"CALL_START src=? dst=?");
    EXPECT("CALL_UPDATE",0,"CALL_UPDATE src=N0CALL dst=AB1CD voice can=6");
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=AB1CD voice can=6 end after 1.0 s, 0.8 s of voice");
    voice(0.76,"late");
  }
  // Joined late at each LICH counter, the META text changing every superframe (block 0, block 1, ...):
  // the LSF from the LICH as soon as six chunks of one superframe are held
  for(int first=0; first < 6; first++){
    static char const message[] = "Hello from N0CALL on M17";
    uint8_t meta[2][14],lsf[2][30];
    text_meta(meta[0],2,0,message);
    text_meta(meta[1],2,1,message);
    gen_lsf(lsf[0],"@ALL","N0CALL",0x0005,meta[0]);
    gen_lsf(lsf[1],"@ALL","N0CALL",0x0005,meta[1]);
    long const n = stream(0,lsf[0],false,60 + first,30,true,lsf,2);
    decode(n,log,sizeof log);
    if(first == 3)
      printf("-- late, META changing, at counter %d\n%s",first,log);
    // the LSF from the first superframe held whole; its text complete with the next one's
    EXPECT("CALL_UPDATE",0,"CALL_UPDATE src=N0CALL dst=@ALL voice");
    char l[512];
    line(log,"CALL_END",0,l,sizeof l);
    CHECK(strstr(l,"msg=\"Hello from N0CALL on M17\" end after") != NULL,"late at counter %d: \"%s\"",first,l);
  }
  // GNSS in the LSF (45 S 78 W, fictional), then a move in the LICH; the same position again is no news
  {
    uint8_t meta[4][14],lsf[4][30];
    gnss_meta(meta[0],-45.0,-78.0,120.0);
    gnss_meta(meta[1],-45.0,-78.0,120.0);
    gnss_meta(meta[2],-45.00010,-78.0,121.0);
    gnss_meta(meta[3],-45.00010,-78.0,221.0); // climbing, not moving
    for(int i=0; i < 4; i++)
      gen_lsf(lsf[i],"@ALL","N0CALL",0x0005 | 1 << 5,meta[i]);
    long const n = stream(0,lsf[0],true,0,24,true,lsf,4);
    decode(n,log,sizeof log);
    printf("-- GNSS\n%s",log);
    // (45 S is -4194303.5 units, sent as -4194304: -45.0000054 degrees)
    EXPECT("CALL_START",0,"CALL_START src=N0CALL dst=@ALL voice lat=-45.00001 lon=-78.00000 alt=120");
    CHECK(count(log,"CALL_UPDATE") == 2,"GNSS: %d updates",count(log,"CALL_UPDATE"));
    EXPECT("CALL_UPDATE",0,"CALL_UPDATE src=N0CALL dst=@ALL voice lat=-45.00010 lon=-78.00000 alt=121");
    EXPECT("CALL_UPDATE",1,"CALL_UPDATE src=N0CALL dst=@ALL voice lat=-45.00010 lon=-78.00000 alt=221");
  }
  // Extended callsigns (a repeater's: the originator, the reflector)
  {
    uint8_t meta[14] = { 0 },lsf[30];
    gen_address(meta,"AB1CD");
    gen_address(meta + 6,"M17-XYZ A");
    gen_lsf(lsf,"@ALL","N0CALL-R",0x0005 | 2 << 5,meta);
    long const n = stream(0,lsf,true,0,12,true,NULL,0);
    decode(n,log,sizeof log);
    printf("-- extended\n%s",log);
    EXPECT("CALL_START",0,"CALL_START src=N0CALL-R dst=@ALL voice orig=AB1CD refl=M17-XYZ A");
    CHECK(count(log,"CALL_UPDATE") == 0,"extended: %d updates",count(log,"CALL_UPDATE"));
  }
  // Encrypted (AES-256): logged, not played
  {
    uint8_t meta[14],lsf[30];
    for(int i=0; i < 14; i++)
      meta[i] = (uint8_t)(i * 37 + 5); // the nonce
    gen_lsf(lsf,"@ALL","N0CALL",0x0005 | 2 << 3 | 2 << 5,meta);
    long const n = stream(0,lsf,true,0,12,true,NULL,0);
    decode(n,log,sizeof log);
    printf("-- encrypted\n%s",log);
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice enc=aes-256 end after 0.5 s, 0.0 s of voice");
    voice(0,"encrypted");
  }
  // Signed: 10 frames of voice, the authentication frame (7FFB: the signer, AB1CD), four of signature
  {
    uint8_t lsf[30];
    gen_lsf(lsf,"@ALL","N0CALL",0x0805,NULL);
    long k = 0;
    gen_preamble(Symbols + k);
    k += 192;
    gen_lsf_frame(Symbols + k,lsf);
    k += 192;
    for(int f=0; f < 15; f++){
      uint8_t payload[16];
      for(int i=0; i < 16; i++)
        payload[i] = (uint8_t)(f * 13 + i);
      uint16_t fn = (uint16_t)f;
      if(f == 10){
        fn = 0x7FFB;
        memset(payload,0,16);
        gen_address(payload,"AB1CD");
        gen_address(payload + 6,"@ALL");
      } else if(f > 10)
        fn = f == 14 ? 0xFFFF : (uint16_t)(0x7FFB + f - 10);
      gen_stream_frame(Symbols + k,lsf,f % 6,fn,payload);
      k += 192;
    }
    gen_eot(Symbols + k);
    k += 192;
    decode(k,log,sizeof log);
    printf("-- signed\n%s",log);
    EXPECT("CALL_START",0,"CALL_START src=N0CALL dst=@ALL voice signed");
    EXPECT("CALL_UPDATE",0,"CALL_UPDATE src=N0CALL dst=@ALL voice signed signer=AB1CD");
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice signed signer=AB1CD end after 0.6 s, 0.4 s of voice");
    voice(0.4,"signed");
  }
  // Two stations, the first's end and the second's LSF missed (the frames run on): the frame number
  // goes back to 0, and the LICH names the second
  {
    uint8_t lsf1[30],lsf2[30];
    gen_lsf(lsf1,"@ALL","N0CALL",0x0005,NULL);
    gen_lsf(lsf2,"@ALL","AB1CD",0x0005,NULL);
    long k = stream(0,lsf1,true,0,18,false,NULL,0);
    k = stream(k,lsf2,false,0,18,true,NULL,0);
    decode(k,log,sizeof log);
    printf("-- new source\n%s",log);
    CHECK(count(log,"CALL_START") == 2 && count(log,"CALL_END") == 2,"new source: %d starts, %d ends",count(log,"CALL_START"),
          count(log,"CALL_END"));
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice new stream after 0.8 s, 0.7 s of voice");
    EXPECT("CALL_START",1,"CALL_START src=? dst=?");
    EXPECT("CALL_UPDATE",0,"CALL_UPDATE src=AB1CD dst=@ALL voice");
    EXPECT("CALL_END",1,"CALL_END src=AB1CD dst=@ALL voice end after 0.7 s, 0.5 s of voice");
  }
  // The same, but the second's numbers run on from the first's: only the LICH tells
  {
    uint8_t lsf1[30],lsf2[30];
    gen_lsf(lsf1,"@ALL","N0CALL",0x0005,NULL);
    gen_lsf(lsf2,"@ALL","AB1CD",0x0005,NULL);
    long k = stream(0,lsf1,true,0,18,false,NULL,0);
    k = stream(k,lsf2,false,18,18,true,NULL,0);
    decode(k,log,sizeof log);
    printf("-- new source, numbers running on\n%s",log);
    // (the second's first five frames are taken as the first's: its LICH tells with the sixth)
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice new source after 1.0 s, 0.9 s of voice");
    EXPECT("CALL_START",1,"CALL_START src=AB1CD dst=@ALL voice");
    EXPECT("CALL_END",1,"CALL_END src=AB1CD dst=@ALL voice end after 0.5 s, 0.5 s of voice");
  }
  // Without its end: the lock lost when the frames stop
  {
    uint8_t lsf[30];
    gen_lsf(lsf,"@ALL","N0CALL",0x0005,NULL);
    long const n = stream(0,lsf,true,0,12,false,NULL,0);
    decode(n,log,sizeof log);
    printf("-- no end\n%s",log);
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice lost after 0.5 s, 0.5 s of voice");
  }
  // Voice+data (Codec 2 at 1600)
  {
    uint8_t lsf[30];
    gen_lsf(lsf,"@ALL","N0CALL",0x0007,NULL);
    long const n = stream(0,lsf,true,0,12,true,NULL,0);
    decode(n,log,sizeof log);
    printf("-- voice+data\n%s",log);
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice+data end after 0.5 s, 0.5 s of voice");
    voice(0.48,"voice+data");
  }
  // An SMS packet (three frames), its META a one-block text; then a packet whose middle frame is lost
  {
    static char const sms[] = "\x05" "Hello from N0CALL by M17 packet, three frames of it";
    uint8_t meta[14],lsf[30];
    text_meta(meta,1,0,"Packet text");
    gen_lsf(lsf,"AB1CD","N0CALL",0x0000,meta);
    long k = gen_packet(Symbols,lsf,(uint8_t const *)sms,(int)sizeof sms);
    long const second = k;
    k += gen_packet(Symbols + k,lsf,(uint8_t const *)sms,(int)sizeof sms);
    // the second packet's second frame (after preamble and LSF) noise-like: another frame's symbols reversed
    for(int i=8; i < 192; i++)
      Symbols[second + 3 * 192 + i] = (int8_t)-Symbols[second + 3 * 192 + i];
    decode(k,log,sizeof log);
    printf("-- packet\n%s",log);
    CHECK(count(log,"PACKET ") == 2 && count(log,"CALL_") == 0,"packet: %d packets, %d calls",count(log,"PACKET"),
          count(log,"CALL_"));
    EXPECT("PACKET",0,"PACKET src=N0CALL dst=AB1CD proto=SMS msg=\"Hello from N0CALL by M17 packet, three frames of it\" meta=\"Packet text\"");
    EXPECT("PACKET",1,"PACKET src=N0CALL dst=AB1CD failed (a frame lost, or its CRC) meta=\"Packet text\"");
  }
  // An end of stream bit in a frame read with many errors: not believed (the EoT ends the call)
  {
    uint8_t lsf[30];
    gen_lsf(lsf,"@ALL","N0CALL",0x0005,NULL);
    long k = 0;
    gen_preamble(Symbols + k);
    k += 192;
    gen_lsf_frame(Symbols + k,lsf);
    k += 192;
    for(int f=0; f < 12; f++){
      uint8_t payload[16];
      for(int i=0; i < 16; i++)
        payload[i] = (uint8_t)(f * 7 + i);
      gen_stream_frame(Symbols + k,lsf,f % 6,(uint16_t)(f == 5 ? 0x8005 : f == 11 ? 0x800B : f),payload);
      if(f == 5)
        for(int i=56; i < 192; i += 7)
          Symbols[k + i] = (int8_t)-Symbols[k + i]; // 20 bits wrong: corrected, but not believed
      k += 192;
    }
    gen_eot(Symbols + k);
    k += 192;
    decode(k,log,sizeof log);
    printf("-- end of stream bit with errors\n%s",log);
    CHECK(count(log,"CALL_START") == 1 && count(log,"CALL_END") == 1,"EOS with errors: %d starts, %d ends",
          count(log,"CALL_START"),count(log,"CALL_END"));
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice end after 0.5 s, 0.5 s of voice");
  }
  // A packet's other frames and EoT lost, then another station's packet whose LSF failed: not the first's
  {
    static char const data1[] = "\x05" "Alpha's packet, two frames of it at the least";
    static char const data2[] = "\x05" "Bravo's packet, in two frames";
    uint8_t lsf1[30],lsf2[30];
    gen_lsf(lsf1,"@ALL","N0CALL",0x0000,NULL);
    gen_lsf(lsf2,"@ALL","AB1CD",0x0000,NULL);
    gen_packet(Symbols,lsf1,(uint8_t const *)data1,(int)sizeof data1);
    long k = 3 * 192; // preamble, LSF, the first frame
    long const second = k;
    k += gen_packet(Symbols + k,lsf2,(uint8_t const *)data2,(int)sizeof data2);
    for(int i=8; i < 192; i++)
      Symbols[second + 192 + i] = (int8_t)-Symbols[second + 192 + i]; // its LSF wrecked
    decode(k,log,sizeof log);
    printf("-- packet restarted\n%s",log);
    EXPECT("PACKET",0,"PACKET src=N0CALL dst=@ALL incomplete (new LSF)"); // (its LSF failed, but is one)
    EXPECT("PACKET",1,"PACKET src=? dst=? proto=SMS msg=\"Bravo's packet, in two frames\"");
  }
  // A voice call without its end, then another station's data stream whose LSF failed: not played as
  // the first's voice; the second known from its LICH
  {
    uint8_t lsf1[30],lsf2[30];
    gen_lsf(lsf1,"@ALL","N0CALL",0x0005,NULL);
    gen_lsf(lsf2,"@ALL","AB1CD",0x0003,NULL);
    long k = stream(0,lsf1,true,0,12,false,NULL,0);
    long const second = k;
    k = stream(k,lsf2,true,0,18,true,NULL,0);
    for(int i=8; i < 192; i++)
      Symbols[second + 192 + i] = (int8_t)-Symbols[second + 192 + i]; // its LSF wrecked
    decode(k,log,sizeof log);
    printf("-- voice, then data whose LSF failed\n%s",log);
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice new LSF after 0.5 s, 0.5 s of voice");
    EXPECT("CALL_START",1,"CALL_START src=? dst=?");
    EXPECT("CALL_UPDATE",0,"CALL_UPDATE src=AB1CD dst=@ALL data");
    voice(0.48,"voice, then data");
  }
  // A packet's LSF alone (its frames and EoT lost), then another station's packet whose LSF failed, of
  // one frame and of two: not the first's
  for(int two=0; two < 2; two++){
    static char const *const Data2[2] = { "\x05" "Hi", "\x05" "Bravo's packet, in two frames" };
    uint8_t lsf1[30],lsf2[30];
    gen_lsf(lsf1,"@ALL","N0CALL",0x0000,NULL);
    gen_lsf(lsf2,"@ALL","AB1CD",0x0000,NULL);
    gen_packet(Symbols,lsf1,(uint8_t const *)"\x05" "Alpha",7);
    long k = 2 * 192; // preamble, LSF
    long const second = k;
    k += gen_packet(Symbols + k,lsf2,(uint8_t const *)Data2[two],(int)strlen(Data2[two]) + 1);
    for(int i=8; i < 192; i++)
      Symbols[second + 192 + i] = (int8_t)-Symbols[second + 192 + i];
    decode(k,log,sizeof log);
    printf("-- a packet's LSF alone, then another's (%d frames)\n%s",two + 1,log);
    EXPECT("PACKET",0,"PACKET src=N0CALL dst=@ALL incomplete (new LSF)");
    char want[128];
    snprintf(want,sizeof want,"PACKET src=? dst=? proto=SMS msg=\"%s\"",Data2[two] + 1);
    EXPECT("PACKET",1,want);
  }
  // A voice call without its end, then a packet of one frame whose LSF failed: the framer takes it
  {
    uint8_t lsf1[30],lsf2[30];
    gen_lsf(lsf1,"@ALL","N0CALL",0x0005,NULL);
    gen_lsf(lsf2,"@ALL","AB1CD",0x0000,NULL);
    long k = stream(0,lsf1,true,0,12,false,NULL,0);
    long const second = k;
    k += gen_packet(Symbols + k,lsf2,(uint8_t const *)"\x05" "Hi",4);
    for(int i=8; i < 192; i++)
      Symbols[second + 192 + i] = (int8_t)-Symbols[second + 192 + i];
    decode(k,log,sizeof log);
    printf("-- voice, then a packet whose LSF failed\n%s",log);
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice new LSF after 0.5 s, 0.5 s of voice");
    EXPECT("PACKET",0,"PACKET src=? dst=? proto=SMS msg=\"Hi\"");
  }
  // The same with the second LSF's body gone after its burst (no deviation: an unmodulated carrier, off
  // every level; a body of noise does the same), after a packet's LSF alone and after a voice call
  // without its end: still the end of the first
  for(int stream_first=0; stream_first < 2; stream_first++){
    uint8_t lsf1[30],lsf2[30];
    gen_lsf(lsf1,"@ALL","N0CALL",stream_first ? 0x0005 : 0x0000,NULL);
    long k,second;
    if(stream_first){
      gen_lsf(lsf2,"@ALL","AB1CD",0x0003,NULL);
      k = stream(0,lsf1,true,0,12,false,NULL,0);
      second = k;
      k = stream(k,lsf2,true,0,18,true,NULL,0);
    } else {
      gen_lsf(lsf2,"@ALL","AB1CD",0x0000,NULL);
      gen_packet(Symbols,lsf1,(uint8_t const *)"\x05" "Alpha",7);
      k = second = 2 * 192;
      k += gen_packet(Symbols + k,lsf2,(uint8_t const *)"\x05" "Hi",4);
    }
    for(int i=8; i < 192; i++)
      Symbols[second + 192 + i] = 0;
    decode(k,log,sizeof log);
    printf("-- %s, then an LSF faded\n%s",stream_first ? "voice" : "a packet's LSF",log);
    if(stream_first){
      EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice new LSF after 0.5 s, 0.5 s of voice");
      EXPECT("CALL_UPDATE",0,"CALL_UPDATE src=AB1CD dst=@ALL data");
      voice(0.48,"voice, then a faded LSF");
    } else {
      EXPECT("PACKET",0,"PACKET src=N0CALL dst=@ALL incomplete (new LSF)");
      EXPECT("PACKET",1,"PACKET src=? dst=? proto=SMS msg=\"Hi\"");
    }
  }
  // A call without its end, then noise, all in one block: the lock's loss ends it, not the channel's close
  {
    uint8_t lsf[30];
    gen_lsf(lsf,"@ALL","N0CALL",0x0005,NULL);
    long const n = stream(0,lsf,true,0,12,false,NULL,0);
    Block = 1 << 30;
    decode(n,log,sizeof log);
    Block = 384;
    printf("-- one block\n%s",log);
    EXPECT("CALL_END",0,"CALL_END src=N0CALL dst=@ALL voice lost after 0.5 s, 0.5 s of voice");
  }
  p25_audio_close(Audio_group);
  printf("m17-calls: %d checks, %d failed\n",checks,failures);
  return failures != 0;
}
