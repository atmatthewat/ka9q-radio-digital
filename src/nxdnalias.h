// NXDN talker alias in Kenwood's form: the parts of a proprietary message, kept for each radio until
// they make a whole alias. The layout is as sdrtrunk has it (GPL-3, Copyright Dennis Sheirer,
// module/decode/nxdn/layer3/proprietary/TalkerAlias.java), and as dsd-neo reads it (GPL-3, Copyright
// arancormonk, src/protocol/nxdn/nxdn_alias_decode.c)
// Copyright 2026, Matthew Kaufman, KA6SQG
#ifndef _NXDNALIAS_H
#define _NXDNALIAS_H 1

#include <stdbool.h>
#include <stdint.h>
#include "nxdnmsg.h"

enum {
  NXDN_ALIAS_TEXT = 32,       // 14 octets of text, each at most two in UTF-8, and the NUL
  NXDN_ALIAS_WAITING = 16,    // parts held for a transmission whose talker is not known yet
  NXDN_ALIAS_RADIOS = 1024,   // radios remembered, the least recently heard replaced
};

// One part: which of the four, and its four octets of the sixteen
struct nxdn_alias_part {
  uint8_t part;               // 0 to 3
  uint8_t octets[4];
};
// True (and *p) when the message is a part of an alias
bool nxdn_alias_part_of(struct nxdn_msg const *m,struct nxdn_alias_part *p);

struct nxdn_alias {
  uint16_t source;
  bool verified;              // it carried its sum, and the sum was right
  char text[NXDN_ALIAS_TEXT]; // UTF-8, safe on one line of a log
};

// One carrier's parts that wait for the transmission's talker. The caller's; zero it, then
// nxdn_alias_transmission() whenever a transmission begins or ends
struct nxdn_alias_pending {
  struct nxdn_alias_part parts[NXDN_ALIAS_WAITING];
  int nparts;
  uint64_t transmission;
};

// The radios of a site and the parts each has sent. Allocates only here
struct nxdn_alias_book;
struct nxdn_alias_book *create_nxdn_alias_book(void);
void delete_nxdn_alias_book(struct nxdn_alias_book *b);

// A transmission began or ended on the carrier: parts still waiting are dropped (whose they were is
// not known), and what each radio sends from now on is of a new transmission
void nxdn_alias_transmission(struct nxdn_alias_book *b,struct nxdn_alias_pending *p);
// A part, and the radio that sent it: 0 while the transmission has not named it, and the part then
// waits for nxdn_alias_source(). True (and *out) when it completes an alias not reported already
// for that radio
bool nxdn_alias_add(struct nxdn_alias_book *b,struct nxdn_alias_pending *p,struct nxdn_alias_part const *part,
                    uint16_t source,struct nxdn_alias *out);
// The transmission's talker became known: the parts that waited are added as its
bool nxdn_alias_source(struct nxdn_alias_book *b,struct nxdn_alias_pending *p,uint16_t source,struct nxdn_alias *out);
// The alias last reported for a radio, or NULL
struct nxdn_alias const *nxdn_alias_lookup(struct nxdn_alias_book const *b,uint16_t source);

#endif
