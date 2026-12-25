// duidtest: the Phase 2 DUID decode of p25p2unit.c, p25p2_duid_decode()
//   - no error and every single error: the value sent, for all eight values taken (DATCH too), and
//     unknown for the eight reserved ones
//   - two errors: never DATCH or a reserved value, whatever the confidences; nothing without
//     confidences; the value sent when the two wrong dibits are the weak ones
//   - two errors where a reserved value or DATCH is as cheap as the value sent: the value sent
//     (before the choice was kept to voice, SACCH, FACCH and LCCH this was unknown)
//   - in noise: of the words with two errors, how many decode to the value sent and how many to
//     another, for a voice burst and for a control channel's
//   duidtest  (prints PASS/FAIL lines; exit 1 if any FAIL)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <complex.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "digital.h"
#include "p25p2unit.h"

static int Fails;
static void check(bool ok,char const *what){ printf("%s %s\n",ok ? "PASS" : "FAIL",what); if(!ok) Fails++; }
static uint64_t S = 0x9e3779b97f4a7c15ULL;
static uint64_t rnd(void){ S ^= S << 13; S ^= S >> 7; S ^= S << 17; return S; }
static double uniform(void){ return (double)(rnd() >> 11) / 9007199254740992.0; }
static double gauss(void){
  double const u = uniform(),v = uniform();
  return sqrt(-2 * log(u > 1e-300 ? u : 1e-300)) * cos(2 * M_PI * v);
}

// Where the DUID's eight bits are in a burst, msb first (as p25p2unit.c), four dibits
static int const Duid_bits[8] = { 0, 1, 74, 75, 244, 245, 318, 319 };
static int const Taken[8] = { P25P2_DUID_4V, P25P2_DUID_SACCH_S, P25P2_DUID_2V, P25P2_DUID_FACCH_S,
			      P25P2_DUID_DATCH_S, P25P2_DUID_SACCH, P25P2_DUID_LCCH, P25P2_DUID_FACCH };
static bool taken(int v){
  for(int i=0; i < 8; i++)
    if(Taken[i] == v)
      return true;
  return false;
}
// A burst with this DUID word, and the four DUID dibits' confidences (the others are 1)
static int decode(int word,float const c4[4],bool soft,int *errors){
  uint8_t bits[P25P2_BURST_BITS];
  float conf[P25P2_BURST_DIBITS];
  memset(bits,0,sizeof bits);
  for(int i=0; i < P25P2_BURST_DIBITS; i++)
    conf[i] = 1;
  for(int i=0; i < 8; i++){
    bits[Duid_bits[i]] = (word >> (7 - i)) & 1;
    if(c4 != NULL)
      conf[Duid_bits[i] / 2] = c4[i / 2];
  }
  return p25p2_duid_decode(bits,soft ? conf : NULL,errors);
}

int main(void){
  // No error, and each single error
  bool ok = true;
  for(int v=0; v < 16; v++){
    int const cw = p25p2_duid_codeword(v);
    int const want = taken(v) ? v : P25P2_DUID_UNKNOWN;
    int e;
    if(decode(cw,NULL,true,&e) != want || e != (taken(v) ? 0 : -1))
      ok = false;
    for(int i=0; i < 8; i++){
      if(decode(cw ^ (0x80 >> i),NULL,true,&e) != want || e != (taken(v) ? 1 : -1))
	ok = false;
      if(decode(cw ^ (0x80 >> i),NULL,false,&e) != want)
	ok = false;
    }
  }
  check(ok,"no error and one error: the value sent, unknown for a reserved value");

  // Two errors, any confidences: never DATCH, never a reserved value; and nothing without confidences
  bool never = true,hard = true,weak = true;
  for(int v=0; v < 16; v++){
    int const cw = p25p2_duid_codeword(v);
    for(int i=0; i < 8; i++){
      for(int j=i+1; j < 8; j++){
	int const word = cw ^ (0x80 >> i) ^ (0x80 >> j);
	int e;
	if(decode(word,NULL,false,&e) != P25P2_DUID_UNKNOWN || e != -1)
	  hard = false;
	for(int t=0; t < 200; t++){
	  float c4[4];
	  for(int d=0; d < 4; d++)
	    c4[d] = (float)uniform();
	  int const got = decode(word,c4,true,&e);
	  if(got == P25P2_DUID_DATCH_S || (got != P25P2_DUID_UNKNOWN && !taken(got)))
	    never = false;
	  if(got != P25P2_DUID_UNKNOWN && e != 2)
	    never = false;
	}
	// The two wrong bits in two weak dibits, the other dibits sure: the value sent, unless it
	// is DATCH or reserved. (Both in one dibit is a symbol turned half way round: not tried)
	if(i / 2 == j / 2)
	  continue;
	float c4[4] = { 1, 1, 1, 1 };
	c4[i / 2] = c4[j / 2] = 0.1f;
	int const got = decode(word,c4,true,&e);
	bool const candidate = taken(v) && v != P25P2_DUID_DATCH_S;
	if(candidate && (got != v || e != 2))
	  weak = false;
	if(!candidate && got == v)
	  weak = false;
      }
    }
  }
  check(hard,"two errors without confidences: unknown");
  check(never,"two errors: never DATCH or a reserved value");
  check(weak,"two errors in the two weak dibits: the value sent");

  // The two wrong dibits weak and the others not much better. For each value and pair of errors
  // where a reserved value or DATCH then costs within the margin of the value sent, and no other
  // candidate does, the value sent must come back: only the candidates are weighed
  bool alone = true;
  int cases = 0;
  for(int k=0; k < 8; k++){
    int const v = Taken[k];
    if(v == P25P2_DUID_DATCH_S)
      continue;
    int const cw = p25p2_duid_codeword(v);
    for(int i=0; i < 8; i++){
      for(int j=i+1; j < 8; j++){
	if(i / 2 == j / 2)
	  continue;
	int const word = cw ^ (0x80 >> i) ^ (0x80 >> j);
	float c4[4] = { 0.4f, 0.4f, 0.4f, 0.4f };
	c4[i / 2] = c4[j / 2] = 0.1f; // the value sent costs 0.2
	bool candidate_near = false,other_near = false;
	for(int o=0; o < 16; o++){
	  int const diff = word ^ p25p2_duid_codeword(o);
	  if(o == v || __builtin_popcount(diff) != 2)
	    continue;
	  float cost = 0;
	  for(int n=0; n < 8; n++)
	    if((diff >> (7 - n)) & 1)
	      cost += c4[n / 2];
	  if(cost > 0.75f)
	    continue; // clear of the margin of 0.5
	  if(taken(o) && o != P25P2_DUID_DATCH_S)
	    candidate_near = true;
	  else
	    other_near = true;
	}
	if(candidate_near || !other_near)
	  continue;
	int e;
	if(decode(word,c4,true,&e) != v)
	  alone = false;
	cases++;
      }
    }
  }
  printf("%d words where only a reserved value or DATCH is near the value sent\n",cases);
  check(alone && cases > 0,"two errors, a reserved value or DATCH as cheap: the value sent");

  // In noise. Four H-DQPSK symbols with Gaussian noise on each axis, to dibits and confidences
  // as the receiver makes them
  static int const sent[2] = { P25P2_DUID_4V, P25P2_DUID_LCCH };
  for(int k=0; k < 2; k++){
    int const cw = p25p2_duid_codeword(sent[k]);
    long two = 0,right = 0,wrong = 0;
    for(long t=0; t < 400000; t++){
      float c4[4];
      int word = 0;
      for(int d=0; d < 4; d++){
	int const dibit = (cw >> (6 - 2 * d)) & 3;
	// dibit 0 at +45 degrees, 1 at +135, 2 at -45, 3 at -135 (digital.h)
	float const re = (dibit & 1) ? -1 : 1,im = (dibit & 2) ? -1 : 1;
	float complex const z = (float)((re + 0.55 * gauss()) * M_SQRT1_2) + I * (float)((im + 0.55 * gauss()) * M_SQRT1_2);
	struct softdibit const sd = make_softdibit(z);
	word = word << 2 | sd.dibit;
	c4[d] = sd.confidence;
      }
      int nearest = 8;
      for(int v=0; v < 16; v++){
	int const h = __builtin_popcount(word ^ p25p2_duid_codeword(v));
	if(h < nearest)
	  nearest = h;
      }
      if(nearest != 2)
	continue;
      two++;
      int e;
      int const got = decode(word,c4,true,&e);
      if(got == sent[k])
	right++;
      else if(got != P25P2_DUID_UNKNOWN)
	wrong++;
    }
    double const pr = 100.0 * (double)right / (double)two,pw = 100.0 * (double)wrong / (double)two;
    printf("%s in noise: %ld words with two errors, %.1f%% to the value sent, %.1f%% to another\n",p25p2_duid_name(sent[k]),two,pr,pw);
    char what[100];
    snprintf(what,sizeof what,"%s with two errors in noise: over a third corrected, under 1 in 20 wrong",p25p2_duid_name(sent[k]));
    check(pr > 33.3 && pw < 5.0,what);
  }
  printf("%s\n",Fails ? "duidtest: FAILED" : "duidtest: all passed");
  return Fails ? 1 : 0;
}
