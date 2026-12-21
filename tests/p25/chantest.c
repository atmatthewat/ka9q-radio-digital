// Review findings 2 and 3 on chanctl.c, as white-box tests (the file is included)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <arpa/inet.h>
#include "chanctl.c"
static int Fails, Checks;
static void check(bool c, char const *w){ Checks++; if(!c) Fails++; printf("%s %s\n", c ? "PASS" : "FAIL", w); }
int main(void){
  // 2. same_form() and a destination on another port of the same group
  struct chanctl_format a, b;
  memset(&a,0,sizeof a); memset(&b,0,sizeof b);
  a.demod_type = b.demod_type = LINEAR_DEMOD; a.samprate = b.samprate = 19200; a.channels = b.channels = 2;
  struct sockaddr_in *sa = (struct sockaddr_in *)&a.data, *sb = (struct sockaddr_in *)&b.data;
  sa->sin_family = sb->sin_family = AF_INET;
  inet_pton(AF_INET,"239.1.2.3",&sa->sin_addr); inet_pton(AF_INET,"239.1.2.3",&sb->sin_addr);
  sa->sin_port = htons(5004); sb->sin_port = htons(5004);
  check(same_form(851e6,&a,851e6,&b),"same group and port: the same form");
  sb->sin_port = htons(6004);
  check(!same_form(851e6,&a,851e6,&b),"same group, port 6004 against 5004: not the same form");
  // 3. a shared channel with 1 s left, borrowed with a request lifetime of 10 s
  struct sockaddr_storage radio; memset(&radio,0,sizeof radio);
  struct sockaddr_in *r = (struct sockaddr_in *)&radio; r->sin_family = AF_INET; inet_pton(AF_INET,"239.9.9.9",&r->sin_addr); r->sin_port = htons(5006);
  struct chanctl *ctl = chanctl_create(&radio,NULL,0);
  check(ctl != NULL,"handle created");
  int64_t const t0 = now_ns();
  struct seen *s = calloc(1,sizeof *s);
  s->ssrc = 851012; s->frequency = 851.0125e6; s->format = a; s->have_format = true; s->lifetime = 1.0; s->when = t0;
  s->next = ctl->seen; ctl->seen = s;
  ctl->observing = true;
  struct entry *e = calloc(1,sizeof *e);
  e->ssrc = 851012; e->frequency = 851.0125e6; e->format = a; e->lifetime = 10; e->kind = SHARED; e->state = CHANCTL_UP;
  e->last_send = t0; e->last_wanted = t0; e->next = ctl->entries; ctl->entries = e;
  // 0.4 s later (a third of 1 s has passed, half has not): a poll is due under its own lifetime
  int r1 = keep_alive(ctl,e,t0 + 400000000LL);
  check(r1 == 1 && e->kind == SHARED,"1 s left at its status: polled 0.4 s later (a third of what was left), still shared");
  // 0.8 s after its last status (more than half its 1 s): no longer surely there, taken as ours
  e->last_send = t0 + 400000000LL;
  int r2 = keep_alive(ctl,e,t0 + 800000000LL);
  check(r2 == 1 && e->kind == OWN && e->state == CHANCTL_PENDING,"more than half its lifetime since its status: asked for in full as ours, not left UP");
  printf("%s: %d of %d checks failed\n", Fails ? "FAIL" : "PASS", Fails, Checks);
  return Fails != 0;
}
