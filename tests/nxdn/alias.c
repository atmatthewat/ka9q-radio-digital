// The Kenwood talker alias (nxdnalias.c): constructed cases, two aliases seen on the air, and random
// parts against the bounds
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nxdnalias.h"

static int failures = 0, checks = 0;
#define CHECK(c,...) do { checks++; if(!(c)){ failures++; printf("FAIL %s:%d: ",__FILE__,__LINE__); printf(__VA_ARGS__); printf("\n"); } } while(0)

static struct nxdn_msg msg(char const *hex){
  uint8_t o[NXDN_MSG_MAX_OCTETS];
  int n = 0;
  for(; hex[2*n] && hex[2*n+1] && n < NXDN_MSG_MAX_OCTETS; n++){
    unsigned v;
    sscanf(hex + 2*n,"%2x",&v);
    o[n] = (uint8_t)v;
  }
  struct nxdn_msg m;
  nxdn_msg_parse(&m,o,n,NXDN_RF_TRAFFIC,NXDN_CARRIER_SACCH,NULL);
  return m;
}
static struct nxdn_alias_part part(char const *hex){
  struct nxdn_msg const m = msg(hex);
  struct nxdn_alias_part p;
  memset(&p,0,sizeof p);
  bool const ok = nxdn_alias_part_of(&m,&p);
  CHECK(ok,"%s is a part",hex);
  return p;
}
// The four parts of a text, with its sum or without
static void parts_of(char const *text,bool with_sum,struct nxdn_alias_part out[4]){
  uint8_t all[16] = {0};
  unsigned sum = 0;
  for(size_t i=0; i < strlen(text) && i < 14; i++){
    all[i] = (uint8_t)text[i];
    sum += all[i];
  }
  if(with_sum){
    all[14] = (uint8_t)(sum >> 8);
    all[15] = (uint8_t)sum;
  }
  for(int i=0; i < 4; i++){
    out[i].part = (uint8_t)i;
    memcpy(out[i].octets,all + 4*i,4);
  }
}

struct fixture {
  struct nxdn_alias_book *b;
  struct nxdn_alias_pending p;
};
static void setup(struct fixture *f){
  f->b = create_nxdn_alias_book();
  memset(&f->p,0,sizeof f->p);
  nxdn_alias_transmission(f->b,&f->p);
}
static void teardown(struct fixture *f){ delete_nxdn_alias_book(f->b); }
static bool add(struct fixture *f,struct nxdn_alias_part const *p,uint16_t source,struct nxdn_alias *out){
  struct nxdn_alias a;
  return nxdn_alias_add(f->b,&f->p,p,source,out != NULL ? out : &a);
}

int main(void){
  struct fixture f;
  struct nxdn_alias a;
  struct nxdn_alias_part p[4];

  printf("off the air, without a sum (the NXDN48 recording)\n");
  setup(&f);
  struct nxdn_alias_part const r4 = part("3F6882044400000000");
  CHECK(!add(&f,&r4,5,NULL),"it began with part 4");
  struct nxdn_alias_part const r1 = part("3F6882041452455045"), r2 = part("3F6882042441544552"), r3 = part("3F6882043400000000");
  CHECK(!add(&f,&r1,5,NULL),"part 1");
  CHECK(!add(&f,&r2,5,NULL),"part 2");
  CHECK(add(&f,&r3,5,&a) && strcmp(a.text,"REPEATER") == 0 && a.source == 5 && !a.verified,"REPEATER, unverified (%s)",a.text);
  CHECK(!add(&f,&r4,5,NULL),"reported once");
  teardown(&f);

  printf("off the air, with its sum (sdrtrunk's sample: FACCH1 messages)\n");
  setup(&f);
  struct nxdn_alias_part const d1 = part("3F688204144449535000CF10"), d2 = part("3F688204244154434800C7D0"),
    d3 = part("3F6882043400000000008330"), d4 = part("3F6882044400000250007CF0");
  CHECK(!add(&f,&d1,1,NULL) && !add(&f,&d2,1,NULL) && !add(&f,&d3,1,NULL),"three parts");
  memset(&a,0,sizeof a);
  CHECK(add(&f,&d4,1,&a) && strcmp(a.text,"DISPATCH") == 0 && a.verified,"DISPATCH, verified (%s)",a.text);
  CHECK(nxdn_alias_lookup(f.b,1) != NULL && strcmp(nxdn_alias_lookup(f.b,1)->text,"DISPATCH") == 0,"looked up");
  CHECK(nxdn_alias_lookup(f.b,2) == NULL,"no alias for another radio");
  teardown(&f);

  printf("other messages are not parts\n");
  char const *nots[] = { "010022226E00000000", "3F6983041444495350", "3F6882040444495350", "3F6882041344495350",
    "3F68820414444953", "3F6882045444495350" };
  for(int i=0; i < 6; i++){
    struct nxdn_msg const m = msg(nots[i]);
    CHECK(!nxdn_alias_part_of(&m,NULL),"%s",nots[i]);
  }

  printf("short transmissions add up when there is a sum\n");
  setup(&f);
  parts_of("ENGINE 12 CAPT",true,p);
  CHECK(!add(&f,&p[0],7,NULL),"part 1 alone");
  nxdn_alias_transmission(f.b,&f.p);
  CHECK(!add(&f,&p[3],8,NULL),"another radio");
  nxdn_alias_transmission(f.b,&f.p);
  CHECK(!add(&f,&p[1],7,NULL) && !add(&f,&p[2],7,NULL),"parts 2 and 3");
  nxdn_alias_transmission(f.b,&f.p);
  CHECK(add(&f,&p[3],7,&a) && strcmp(a.text,"ENGINE 12 CAPT") == 0 && a.verified,"over three transmissions (%s)",a.text);
  teardown(&f);

  printf("without a sum one transmission has to hold all four\n");
  setup(&f);
  parts_of("E12",false,p);
  add(&f,&p[0],7,NULL);
  add(&f,&p[1],7,NULL);
  nxdn_alias_transmission(f.b,&f.p);
  CHECK(!add(&f,&p[2],7,NULL) && !add(&f,&p[3],7,NULL) && !add(&f,&p[0],7,NULL),"not across transmissions");
  CHECK(add(&f,&p[1],7,&a) && strcmp(a.text,"E12") == 0,"all four in one");
  teardown(&f);

  printf("a damaged part is mended by its next copy\n");
  setup(&f);
  parts_of("BATTALION 3",true,p);
  struct nxdn_alias_part damaged = p[1];
  damaged.octets[2] ^= 0x10;
  add(&f,&p[0],7,NULL);
  add(&f,&damaged,7,NULL);
  add(&f,&p[2],7,NULL);
  CHECK(!add(&f,&p[3],7,NULL),"a wrong sum reports nothing");
  CHECK(add(&f,&p[1],7,&a) && strcmp(a.text,"BATTALION 3") == 0,"mended");
  teardown(&f);

  printf("a new alias replaces the old one\n");
  setup(&f);
  parts_of("ENGINE 1",true,p);
  for(int i=0; i < 4; i++)
    add(&f,&p[i],7,NULL);
  nxdn_alias_transmission(f.b,&f.p);
  parts_of("TRUCK 1",true,p);
  bool found = false;
  for(int i=0; i < 4; i++)
    found = add(&f,&p[i],7,&a) || found;
  CHECK(found && strcmp(a.text,"TRUCK 1") == 0,"TRUCK 1 (%s)",a.text);
  teardown(&f);

  printf("parts ahead of the talker wait for it\n");
  setup(&f);
  parts_of("MEDIC 4",true,p);
  for(int i=0; i < 4; i++)
    CHECK(!add(&f,&p[i],0,NULL),"waits");
  CHECK(nxdn_alias_source(f.b,&f.p,9,&a) && a.source == 9 && strcmp(a.text,"MEDIC 4") == 0,"added as 9's");
  for(int i=0; i < 4; i++)
    add(&f,&p[i],0,NULL);
  nxdn_alias_transmission(f.b,&f.p); // who it was never came
  CHECK(!nxdn_alias_source(f.b,&f.p,10,&a),"dropped at the transmission's end");
  CHECK(!nxdn_alias_source(f.b,&f.p,0,&a),"source 0 adds nothing");
  for(int i=0; i < 40; i++)
    add(&f,&p[i % 4],0,NULL);
  CHECK(f.p.nparts == NXDN_ALIAS_WAITING,"waiting parts bounded (%d)",f.p.nparts);
  teardown(&f);

  printf("the text is safe in a log\n");
  setup(&f);
  parts_of("A\nB\xE9 ",true,p);
  found = false;
  for(int i=0; i < 4; i++)
    found = add(&f,&p[i],7,&a) || found;
  CHECK(found && strcmp(a.text,"A B\xC3\xA9") == 0,"control to space, Latin-1 to UTF-8, trailing space gone (%s)",a.text);
  parts_of("",false,p);
  found = false;
  for(int i=0; i < 4; i++)
    found = add(&f,&p[i],11,NULL) || found;
  CHECK(!found,"an empty alias is not reported");
  parts_of("\xA0\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFF",true,p);
  found = false;
  for(int i=0; i < 4; i++)
    found = add(&f,&p[i],12,&a) || found;
  CHECK(found && strlen(a.text) < NXDN_ALIAS_TEXT && strlen(a.text) == 28,"fourteen high octets fit (%zu)",strlen(a.text));
  teardown(&f);

  printf("an unverified copy does not repeat a verified alias; a verified one does an unverified\n");
  setup(&f);
  parts_of("UNIT 9",false,p);
  found = false;
  for(int i=0; i < 4; i++)
    found = add(&f,&p[i],9,&a) || found;
  CHECK(found && !a.verified,"unverified first");
  nxdn_alias_transmission(f.b,&f.p);
  parts_of("UNIT 9",true,p);
  found = false;
  for(int i=0; i < 4; i++)
    found = add(&f,&p[i],9,&a) || found;
  CHECK(found && a.verified,"then verified");
  nxdn_alias_transmission(f.b,&f.p);
  parts_of("UNIT 9",false,p);
  found = false;
  for(int i=0; i < 4; i++)
    found = add(&f,&p[i],9,&a) || found;
  CHECK(!found,"unverified again: not reported");
  teardown(&f);

  printf("many radios: the least recently heard go\n");
  setup(&f);
  for(int s=1; s <= NXDN_ALIAS_RADIOS + 100; s++){
    char text[16];
    snprintf(text,sizeof text,"R%d",s);
    parts_of(text,true,p);
    for(int i=0; i < 4; i++)
      add(&f,&p[i],(uint16_t)s,NULL);
  }
  CHECK(nxdn_alias_lookup(f.b,1) == NULL && nxdn_alias_lookup(f.b,NXDN_ALIAS_RADIOS + 100) != NULL,"bounded");
  teardown(&f);

  printf("random parts\n");
  setup(&f);
  srand(1);
  int reported = 0, wrong = 0;
  char const *names[] = { "ENGINE 7", "MEDIC 12", "UNIT 3", "DISPATCH" };
  for(int i=0; i < 200000; i++){
    // a radio's own alias's parts, some damaged, some of another radio's alias, some random
    uint16_t const s = (uint16_t)(1 + rand() % 4);
    int const which = rand() % 10 == 0 ? rand() % 4 : s - 1;
    struct nxdn_alias_part all[4];
    parts_of(names[which],rand() % 3 != 0,all);
    struct nxdn_alias_part q = all[rand() % 4];
    if(rand() % 20 == 0)
      q.octets[rand() % 4] ^= (uint8_t)(1 + rand() % 255);
    if(rand() % 50 == 0){
      q.part = (uint8_t)(rand() % 5);
      for(int k=0; k < 4; k++)
	q.octets[k] = (uint8_t)rand();
    }
    if(rand() % 97 == 0)
      nxdn_alias_transmission(f.b,&f.p);
    if(rand() % 13 == 0)
      reported += nxdn_alias_source(f.b,&f.p,(uint16_t)(rand() % 50),&a);
    if(add(&f,&q,s,&a)){
      reported++;
      CHECK(strlen(a.text) > 0 && strlen(a.text) < NXDN_ALIAS_TEXT,"length");
      if(a.verified && strcmp(a.text,names[a.source - 1]) != 0)
	wrong++;
    }
  }
  CHECK(reported > 0,"some reported");
  printf("  %d reported, %d verified ones not the radio's own (a damaged part whose sum still matched, or another radio's alias)\n",reported,wrong);
  teardown(&f);

  printf("%s: %d checks, %d failed\n",failures ? "FAILED" : "ALL PASS",checks,failures);
  return failures != 0;
}
