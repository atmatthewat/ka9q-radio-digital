// framertest: the Phase 1 framer (p25p1.c, included, so its own functions are used) fed soft
// dibits made here: noise, crafted frame syncs and NIDs. Items 1 and 2 of the fixes.
//   framertest [noise-dibits] [trials]
// Prints INFO lines with counts and PASS/FAIL lines whose expectation depends on -DAFTER
// (the fixed framer, as the makefile builds it) or not (the framer before the fixes)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include "p25p1.c"
#include <stdarg.h>
#include <stdio.h>

static int Fails,Checks;
static void check(bool ok,char const *fmt,...) __attribute__((format(printf,2,3)));
static void check(bool ok,char const *fmt,...){
  va_list ap; va_start(ap,fmt); printf("%s ",ok ? "PASS" : "FAIL"); vprintf(fmt,ap); printf("\n"); va_end(ap);
  Checks++; if(!ok) Fails++;
}

static uint64_t Rng = 0x9e3779b97f4a7c15ull;
static inline uint64_t next(void){ Rng ^= Rng << 13; Rng ^= Rng >> 7; Rng ^= Rng << 17; return Rng; }
static inline float uniform(void){ return (float)((next() >> 11) * (1.0 / 9007199254740992.0)); }

// ---- BCH(63,16,23) encoder: generator = product of the minimal polynomials of alpha^1..alpha^22
// over GF(2), GF(64) from x^6 + x + 1. bits[k] is the coefficient of x^(62-k)
static int Exp[128],Log[64];
static uint64_t Gen; // bit i = coefficient of x^i, degree 47
static int gmul(int a,int b){ return a && b ? Exp[(Log[a] + Log[b]) % 63] : 0; }
static void bch_init(void){
  int x = 1;
  for(int i=0;i<63;i++){ Exp[i] = Exp[i+63] = x; Log[x] = i; x <<= 1; if(x & 64) x ^= 0x43; }
  bool used[63] = {false};
  uint64_t g = 1; // over GF(2)
  for(int i=1;i<=22;i++){
    if(used[i]) continue;
    // minimal polynomial of alpha^i: product over the coset of (x - alpha^j), coefficients in GF(64)
    int poly[8] = {1}; int deg = 0;
    int j = i;
    do {
      used[j] = true;
      int const r = Exp[j];
      // poly *= (x + r)
      for(int k=deg+1;k>=0;k--) poly[k] = (k > 0 ? poly[k-1] : 0) ^ gmul(poly[k],r);
      deg++;
      j = (2 * j) % 63;
    } while(j != i);
    uint64_t m = 0;
    for(int k=0;k<=deg;k++){ assert(poly[k] == 0 || poly[k] == 1); if(poly[k]) m |= 1ull << k; }
    uint64_t prod = 0; // g * m over GF(2)
    for(int k=0;k<64;k++) if(m >> k & 1) prod ^= g << k;
    g = prod;
  }
  Gen = g;
  assert((g >> 47) == 1);
}
static void nid_encode(uint8_t bits[64],int nac,int duid){
  uint64_t d = (uint64_t)((nac & 0xfff) << 4 | (duid & 0xf));
  uint64_t r = d << 47; // d(x) x^47, reduced mod g
  for(int k=62;k>=47;k--) if(r >> k & 1) r ^= Gen << (k - 47);
  uint64_t const c = (d << 47) | r;
  for(int k=0;k<63;k++) bits[k] = (uint8_t)(c >> (62 - k) & 1);
  bits[63] = 0;
}

// ---- soft dibits
static struct softdibit at_phase(float phase){ return make_softdibit(cosf(phase) + I * sinf(phase)); }
static struct softdibit ideal(int dibit){ return at_phase(Nominal_phase[dibit & 3]); }
static struct softdibit noise(void){ return at_phase((float)(2 * M_PI) * uniform() - (float)M_PI); }
static void feed(struct p25p1 *p,struct softdibit sd){ p25p1_dibit(p,&sd); }
static void feed_noise(struct p25p1 *p,int n){ for(int i=0;i<n;i++) feed(p,noise()); }
// Frame sync, each dibit's phase turned by +-'turn' (alternately): correlation 24 cos(turn)
// (turn > pi: random phases, a sync that is not there); then the NID, the status symbol at window index 35
static void feed_sync_nid(struct p25p1 *p,float turn,int nac,int duid){
  for(int i=0;i<SYNC;i++){
    if(turn > (float)M_PI) feed(p,noise());
    else feed(p,at_phase(Nominal_phase[Sync_pattern[i]] + ((i & 1) ? turn : -turn)));
  }
  uint8_t bits[64]; nid_encode(bits,nac,duid);
  int n = 0;
  for(int i=SYNC;i<WINDOW;i++){
    if(i == STATUS_INTERVAL){ feed(p,ideal(2)); continue; }
    feed(p,ideal(bits[2*n] << 1 | bits[2*n+1]));
    n++;
  }
}
// A whole terminator (TDU): sync, NID, 14 dibits, its trailing status symbol
static void feed_tdu(struct p25p1 *p,float turn,int nac){
  feed_sync_nid(p,turn,nac,P25_DUID_TDU);
  for(int i=0;i<14;i++) feed(p,ideal((int)(next() & 3)));
  feed(p,ideal(2));
}
static struct p25p1_stats stats(struct p25p1 const *p){ struct p25p1_stats s; p25p1_get_stats(p,&s); return s; }

#ifdef AFTER
static bool const After = true;
#else
static bool const After = false;
#endif

int main(int argc,char *argv[]){
  long const noise_dibits = argc > 1 ? atol(argv[1]) : 200000000;
  int const trials = argc > 2 ? atoi(argv[2]) : 1000000;
  bch_init();
  printf("# %s\n",After ? "after (fixed tree)" : "before (HEAD)");
  // The encoder makes BCH codewords
  {
    int bad = 0;
    for(int t=0;t<1000;t++){
      uint8_t bits[64]; int const nac = (int)(next() & 0xfff), duid = (int)(next() & 0xf);
      nid_encode(bits,nac,duid);
      if(bch_63_16_decode(bits,NULL,0) != 0) bad++;
    }
    check(bad == 0,"T0 the test's BCH(63,16) encoder: 1000 random NIDs are codewords to the decoder (%d not)",bad);
  }
  float const weak_turn = acosf(13.0f / 24); // correlation 13: weak (10 < 13 <= 17)

  // Item 1. T1: a fresh receiver, noise, then a weak sync whose NID says NAC 0 (a header)
  {
    struct p25p1 *p = create_p25p1(19200);
    feed_noise(p,500);
    struct p25p1_stats const s0 = stats(p);
    feed_sync_nid(p,weak_turn,0,P25_DUID_HDU);
    feed_noise(p,400);
    struct p25p1_stats const s = stats(p);
    printf("INFO T1 fresh receiver, weak sync (correlation %.1f) with NAC 0: strong %llu weak %llu HDU %llu\n",
	   (double)(24 * cosf(weak_turn)),(unsigned long long)(s.syncs - s0.syncs),(unsigned long long)(s.weak_syncs - s0.weak_syncs),(unsigned long long)s.hdu);
    if(After)
      check(s.weak_syncs == 0 && s.hdu == 0,"T1 a weak sync with NAC 0 before any strong sync is not taken (weak %llu, HDU %llu)",(unsigned long long)s.weak_syncs,(unsigned long long)s.hdu);
    else
      check(s.weak_syncs == 1 && s.hdu == 1,"T1 (HEAD) a weak sync with NAC 0 before any strong sync IS taken: the defect (weak %llu, HDU %llu)",(unsigned long long)s.weak_syncs,(unsigned long long)s.hdu);
    delete_p25p1(p);
  }
  // T2: the same weak sync after a strong one has set NAC 0, or NAC 0x293: taken (NAC 0) or not (0x293), both trees
  for(int v=0;v<2;v++){
    int const nac = v == 0 ? 0 : 0x293;
    struct p25p1 *p = create_p25p1(19200);
    feed_noise(p,500);
    feed_tdu(p,0,nac); // strong
    feed_noise(p,200);
    feed_sync_nid(p,weak_turn,0,P25_DUID_HDU);
    feed_noise(p,400);
    struct p25p1_stats const s = stats(p);
    bool const want = nac == 0;
    // With NAC 0 the terminator's own NID one dibit on (the sync's sidelobe there is about 14) can
    // decode to NAC 0 too and count as a weak sync: hence "at least one"
    check(s.syncs == 1 && (want ? s.weak_syncs >= 1 : s.weak_syncs == 0) && s.hdu == (want ? 1 : 0),
	  "T2 strong sync with NAC 0x%03x first, then the weak NAC 0 sync: %s (strong %llu weak %llu HDU %llu)",
	  nac,want ? "taken" : "not taken",(unsigned long long)s.syncs,(unsigned long long)s.weak_syncs,(unsigned long long)s.hdu);
    delete_p25p1(p);
  }
  // T3: noise alone into a fresh receiver: how often does anything sync?
  {
    struct p25p1 *p = create_p25p1(19200);
    feed_noise(p,(int)(noise_dibits > 2000000000 ? 2000000000 : noise_dibits));
    struct p25p1_stats const s = stats(p);
    printf("INFO T3 noise, %ld dibits (%.1f hours): strong %llu weak %llu NID failures %llu (%.2e per dibit); units HDU %llu LDU %llu TDU %llu TDULC %llu TSBK ok %llu bad %llu PDU %llu other %llu\n",
	   noise_dibits,noise_dibits / 4800.0 / 3600,(unsigned long long)s.syncs,(unsigned long long)s.weak_syncs,(unsigned long long)s.nid_failures,(double)s.nid_failures / noise_dibits,
	   (unsigned long long)s.hdu,(unsigned long long)(s.ldu1 + s.ldu2),(unsigned long long)s.tdu,(unsigned long long)s.tdulc,
	   (unsigned long long)(s.tsbk_ok + s.tsbk_fixed),(unsigned long long)s.tsbk_bad,(unsigned long long)s.pdu,(unsigned long long)s.other);
    if(After)
      check(s.weak_syncs == 0 || s.syncs > 0,"T3 no weak sync on noise before a strong one (weak %llu, strong %llu)",(unsigned long long)s.weak_syncs,(unsigned long long)s.syncs);
    delete_p25p1(p);
  }
  // T4: the parts of the rate on noise, measured with the framer's own functions. A window of
  // random dibits: P(correlation > Weak_sync), P(its NID decodes), and among NIDs that decode
  // the share with NAC 0. The rate of the defect is their product
  {
    struct p25p1 *p = create_p25p1(19200);
    long nwin = (long)trials * 100, over = 0;
    struct wdibit w[WINDOW];
    for(long t=0;t<nwin;t++){
      float corr = 0;
      for(int i=0;i<SYNC;i++){
	float const ph = (float)(2 * M_PI) * uniform();
	corr += cosf(ph);
      }
      if(corr > Weak_sync) over++;
    }
    long decoded = 0,nac0 = 0;
    for(long t=0;t<trials;t++){
      for(int i=0;i<WINDOW;i++){
	struct softdibit const sd = noise();
	w[i] = (struct wdibit){ .dibit = sd.dibit, .confidence = sd.confidence, .c = cosf(sd.phase), .s = sinf(sd.phase) };
      }
      int nac,duid; bool rec;
      if(decode_nid(p,w,false,&nac,&duid,&rec)){
	decoded++;
	if(nac == 0) nac0++;
      }
    }
    double const pc = (double)over / nwin, pd = (double)decoded / trials, rate = pc * pd / 4096;
    printf("INFO T4 noise windows: P(correlation > %.0f) = %.3e (%ld of %ld); P(NID decodes) = %.3e (%ld of %ld), NAC 0 among them %ld (uniform: %.1f); "
	   "weak-with-NAC-0 rate before the first strong sync = %.2e per dibit = %.3f per hour\n",
	   (double)Weak_sync,pc,over,nwin,pd,decoded,(long)trials,nac0,decoded / 4096.0,rate,rate * 4800 * 3600);
    delete_p25p1(p);
  }
  // Item 2. T5: back-to-back terminators, the second's frame sync replaced by noise but its NID
  // clean: the window "where the next data unit's NID would end" is tried; is it taken?
  {
    struct p25p1 *p = create_p25p1(19200);
    feed_noise(p,500);
    long taken = 0,tried = 0;
    for(int t=0;t<1000;t++){
      feed_tdu(p,0,0x293);
      struct p25p1_stats const s0 = stats(p);
      feed_tdu(p,4,0x293); // no sync
      struct p25p1_stats const s1 = stats(p);
      tried++;
      if(s1.tdu > s0.tdu) taken++;
    }
    struct p25p1_stats const s = stats(p);
    if(After)
      check(taken >= 990,"T5 a data unit directly after another, its frame sync lost, is taken on its NID (%ld of %ld)",taken,tried);
    else
      check(taken <= 10,"T5 (HEAD) a data unit directly after another, its frame sync lost, is not taken: the try there is dead (%ld of %ld)",taken,tried);
    printf("INFO T5 1000 terminators each followed directly by one whose frame sync is noise but whose NID is clean: %ld of %ld taken; strong %llu weak %llu NID failures %llu\n",
	   taken,tried,(unsigned long long)s.syncs,(unsigned long long)s.weak_syncs,(unsigned long long)s.nid_failures);
    delete_p25p1(p);
  }
  // T6: a terminator, then noise: how often does the window where the next NID would end take noise?
  // And what that window costs: NID decodes tried there
  {
    struct p25p1 *p = create_p25p1(19200);
    feed_noise(p,500);
    struct p25p1_stats const s0 = stats(p);
    long const n = trials / 10;
    for(long t=0;t<n;t++){
      feed_tdu(p,0,0x293);
      feed_noise(p,WINDOW);
    }
    struct p25p1_stats const s = stats(p);
    long const extra = (long)(s.syncs - s0.syncs) - n;
    printf("INFO T6 %ld terminators each followed by noise: syncs beyond the terminators' own %ld, weak %llu, NID failures %llu (%.3f per terminator), data units other than TDU: HDU %llu LDU %llu TDULC %llu TSBK %llu PDU %llu other %llu\n",
	   n,extra,(unsigned long long)(s.weak_syncs - s0.weak_syncs),(unsigned long long)(s.nid_failures - s0.nid_failures),(double)(s.nid_failures - s0.nid_failures) / n,
	   (unsigned long long)s.hdu,(unsigned long long)(s.ldu1 + s.ldu2),(unsigned long long)s.tdulc,(unsigned long long)(s.tsbk_ok + s.tsbk_fixed + s.tsbk_bad),(unsigned long long)s.pdu,(unsigned long long)s.other);
    delete_p25p1(p);
  }
  printf("%s: %d of %d checks failed\n",Fails ? "FAIL" : "PASS",Fails,Checks);
  return Fails ? 1 : 0;
}
