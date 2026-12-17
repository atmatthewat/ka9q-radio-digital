// NXDN talker alias in Kenwood's form: the parts of a proprietary message, kept for each radio until
// they make a whole alias
// Copyright 2026, Matthew Kaufman, KA6SQG
//
// Theory of operation
//
// The specification has no talker alias. Kenwood's radios send one in a proprietary message
// (PROP_FORM, 1-A 6.4.1), repeated in the SACCH while they talk and in the FACCH1s of the header.
// The layout is as sdrtrunk has it (GPL-3, Copyright Dennis Sheirer,
// module/decode/nxdn/layer3/proprietary/TalkerAlias.java), as dsd-neo reads it (GPL-3, Copyright
// arancormonk, src/protocol/nxdn/nxdn_alias_decode.c), and as recordings show it:
//
//   octet 0    0x3F
//         1    manufacturer, 0x68
//         2-3  0x82 0x04
//         4    part (1 to 4) and number of parts (4), four bits each
//         5-8  four octets of the sixteen: fourteen of text, filled with zeros, then a sum
//
// The sum is the text's octets added up, 16 bits. sdrtrunk leaves those two octets out as unknown;
// the sum is right in both samples that have one ("DISPATCH", 0x0250, in sdrtrunk's source; "V2M-",
// 0x0134), and 0 in an older recording ("REPEATER").
//
// The parts come one to a SACCH message, between those of the VCALL, so a whole alias takes 1.3 s at
// 9600 bps and 2.6 s at 4800: longer than many transmissions. So the parts are kept for each radio
// from one transmission to the next. A right sum proves four parts one alias, whenever they came.
// Without a sum all four have to come in one transmission. A part that differs from the one held
// for its place means another alias, or an error in one of the two: only the parts of this
// transmission stay. With a wrong sum nothing is reported, and the next copy of the bad part mends
// it. An alias is reported once for a radio, and again only when it changes (or a verified copy
// comes of one reported unverified).
//
// The radio is the transmission's talker, which a VCALL names. Parts heard before it wait, and are
// added as the talker's once it is known; parts still waiting when the transmission ends are
// dropped. The text is made safe on one line of a log: control characters become spaces, octets
// from 0xA0 up are read as ISO 8859-1 (no sample has any), and spaces at the end go.
#include <stdlib.h>
#include <string.h>
#include "nxdnalias.h"

enum { Text_octets = 14 };

struct radio {
  bool used;
  uint16_t source;
  uint8_t parts[4][4];
  uint8_t have;               // a bit for each part held
  uint8_t heard_now;          // of those, the ones of the radio's current transmission
  uint64_t transmission;
  uint64_t last_use;
  bool reported;
  struct nxdn_alias alias;    // the last reported
};
struct nxdn_alias_book {
  struct radio *radios;
  uint64_t transmissions;
  uint64_t clock;
};

bool nxdn_alias_part_of(struct nxdn_msg const *m,struct nxdn_alias_part *p){
  if(m == NULL || m->type != NXDN_MSG_PROP_FORM || m->length < 9 || m->octets[1] != 0x68 || m->octets[2] != 0x82
     || m->octets[3] != 0x04)
    return false;
  int const number = m->octets[4] >> 4, count = m->octets[4] & 0x0F;
  if(count != 4 || number < 1 || number > 4)
    return false;
  if(p != NULL){
    p->part = (uint8_t)(number - 1);
    memcpy(p->octets,&m->octets[5],4);
  }
  return true;
}

struct nxdn_alias_book *create_nxdn_alias_book(void){
  struct nxdn_alias_book *b = calloc(1,sizeof *b);
  if(b == NULL)
    return NULL;
  b->radios = calloc(NXDN_ALIAS_RADIOS,sizeof *b->radios);
  if(b->radios == NULL){
    free(b);
    return NULL;
  }
  return b;
}
void delete_nxdn_alias_book(struct nxdn_alias_book *b){
  if(b == NULL)
    return;
  free(b->radios);
  free(b);
}

void nxdn_alias_transmission(struct nxdn_alias_book *b,struct nxdn_alias_pending *p){
  p->nparts = 0;
  p->transmission = ++b->transmissions;
}

static struct radio *find(struct nxdn_alias_book const *b,uint16_t source){
  for(int i=0; i < NXDN_ALIAS_RADIOS; i++)
    if(b->radios[i].used && b->radios[i].source == source)
      return &b->radios[i];
  return NULL;
}
static struct radio *radio_of(struct nxdn_alias_book *b,uint16_t source){
  struct radio *r = find(b,source);
  if(r == NULL){
    r = &b->radios[0];
    for(int i=0; i < NXDN_ALIAS_RADIOS; i++){
      if(!b->radios[i].used){
	r = &b->radios[i];
	break;
      }
      if(b->radios[i].last_use < r->last_use)
	r = &b->radios[i];
    }
    memset(r,0,sizeof *r);
    r->used = true;
    r->source = source;
  }
  r->last_use = ++b->clock;
  return r;
}

static void text_of(char out[NXDN_ALIAS_TEXT],uint8_t const all[16]){
  int n = 0;
  for(int k=0; k < Text_octets && all[k] != 0; k++){
    uint8_t const c = all[k];
    if(c < 0x20 || (c >= 0x7F && c < 0xA0))
      out[n++] = ' ';
    else if(c < 0x80)
      out[n++] = (char)c;
    else {
      out[n++] = (char)(0xC0 | (c >> 6));
      out[n++] = (char)(0x80 | (c & 0x3F));
    }
  }
  while(n > 0 && out[n-1] == ' ')
    n--;
  out[n] = '\0';
}

bool nxdn_alias_add(struct nxdn_alias_book *b,struct nxdn_alias_pending *p,struct nxdn_alias_part const *part,
                    uint16_t source,struct nxdn_alias *out){
  if(part->part > 3)
    return false;
  if(source == 0){
    if(p->nparts == NXDN_ALIAS_WAITING){
      memmove(&p->parts[0],&p->parts[1],(NXDN_ALIAS_WAITING - 1) * sizeof p->parts[0]);
      p->nparts--;
    }
    p->parts[p->nparts++] = *part;
    return false;
  }
  struct radio *r = radio_of(b,source);
  if(r->transmission != p->transmission){
    r->transmission = p->transmission;
    r->heard_now = 0;
  }
  uint8_t const bit = (uint8_t)(1u << part->part);
  if((r->have & bit) != 0 && memcmp(r->parts[part->part],part->octets,4) != 0)
    r->have &= r->heard_now; // another alias, or an error in one of the two
  memcpy(r->parts[part->part],part->octets,4);
  r->have |= bit;
  r->heard_now |= bit;
  if(r->have != 0x0F)
    return false;

  uint8_t all[16];
  for(int k=0; k < 16; k++)
    all[k] = r->parts[k / 4][k % 4];
  unsigned const sent = ((unsigned)all[14] << 8) | all[15];
  unsigned sum = 0;
  for(int k=0; k < Text_octets; k++)
    sum += all[k];
  if(sent != 0 && sent != sum)
    return false; // the next copy of the wrong part mends it
  if(sent == 0 && r->heard_now != 0x0F)
    return false;
  struct nxdn_alias a;
  memset(&a,0,sizeof a);
  a.source = source;
  a.verified = sent != 0;
  text_of(a.text,all);
  if(a.text[0] == '\0')
    return false;
  if(r->reported && strcmp(a.text,r->alias.text) == 0 && (r->alias.verified || !a.verified))
    return false;
  r->reported = true;
  r->alias = a;
  if(out != NULL)
    *out = a;
  return true;
}

bool nxdn_alias_source(struct nxdn_alias_book *b,struct nxdn_alias_pending *p,uint16_t source,struct nxdn_alias *out){
  if(source == 0 || p->nparts == 0)
    return false;
  struct nxdn_alias_part parts[NXDN_ALIAS_WAITING];
  int const n = p->nparts;
  memcpy(parts,p->parts,(size_t)n * sizeof parts[0]);
  p->nparts = 0;
  bool found = false;
  for(int i=0; i < n; i++){
    struct nxdn_alias a;
    if(nxdn_alias_add(b,p,&parts[i],source,&a)){
      found = true;
      if(out != NULL)
	*out = a;
    }
  }
  return found;
}

struct nxdn_alias const *nxdn_alias_lookup(struct nxdn_alias_book const *b,uint16_t source){
  struct radio const *r = find(b,source);
  return r != NULL && r->reported ? &r->alias : NULL;
}
