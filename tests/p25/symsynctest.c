// symsynctest: item 7 of the fixes. Which sample rates init_symsync() accepts, and how well the
// resampler times its outputs at the top of its ratio range (out_max) at rates near 2 samples per
// symbol: a complex tone well inside the band, the loop frozen at out_max, each output's instant read from
// the tone's phase and its spacing from the last compared with 1 / ratio. Every output in time
// down to 2 samples per symbol is a PASS: init_symsync() can do all it accepts
//   symsynctest
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "digital.h"

struct st { double f; long n,bad; double worst; double step; long k; bool have; double last; };
static struct symsync S;
// Each output's instant, read from the tone's phase (unambiguous to +-10 samples at f = 0.05),
// against the one before: the spacing should be 1 / ratio input samples
static void cb(void *arg,float complex y,bool is_symbol){
  (void)is_symbol;
  struct st *a = arg;
  a->k++;
  double t = carg(y) / (2 * M_PI * a->f);
  if(a->have){
    double const period = 1 / a->f;
    double d = t - a->last;
    while(d - a->step > period / 2) d -= period;
    while(d - a->step < -period / 2) d += period;
    double const err = fabs(d - a->step);
    if(a->k > 50){
      a->n++;
      if(err > 1.0 / 32 + 0.01) a->bad++; // more than one arm off
      if(err > a->worst) a->worst = err;
    }
  }
  a->last = t; a->have = true;
}

int main(void){
  int fails = 0;
  double const sym = 4800;
  double const sps_list[] = { 2.0, 2.05, 2.1, 2.15, 2.2, 2.3, 2.5, 3.0, 4.0 };
  for(unsigned i=0;i<sizeof sps_list / sizeof sps_list[0];i++){
    double const sps = sps_list[i];
    int const r = init_symsync(&S,sym * sps,sym,32,0.01f,0.01f,1.0f,1e30f,0);
    bool const want_ok = sps >= 2.0;
    if((r == 0) != want_ok) fails++;
    if(r != 0){
      printf("%s %.2f samples per symbol: init_symsync refuses\n",(r == 0) == want_ok ? "PASS" : "FAIL",sps);
      continue;
    }
    // Frozen at the top of its range
    S.kp = S.ki = 0;
    S.ratio = S.integral = S.int_min = S.int_max = S.out_max;
    struct st a; memset(&a,0,sizeof a);
    a.f = 0.05; // cycles per input sample: well inside the interpolator's band
    a.step = 1.0 / S.ratio;
    float complex buf[4096];
    for(int k=0;k<4096;k++) buf[k] = (float complex)cexp(I * 2 * M_PI * a.f * k);
    run_symsync(&S,buf,4096,cb,&a);
    if(a.bad != 0) fails++;
    printf("%s %.2f samples per symbol: accepted; ratio at out_max %.4f outputs per input sample; output spacings off by more than one arm %ld of %ld, worst %.3f input samples\n",
	   (r == 0) == want_ok ? "PASS" : "FAIL",sps,(double)S.ratio,a.bad,a.n,a.worst);
    free_symsync(&S);
  }
  printf("%s: %d failed\n",fails ? "FAIL" : "PASS",fails);
  return fails != 0;
}
