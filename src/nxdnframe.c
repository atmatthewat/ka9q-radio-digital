// NXDN frames: framer, frame split, SACCH assembly (see nxdnframe.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <assert.h>
#include <math.h>
#include <string.h>

#include "nxdnframe.h"

// std::min and std::clamp's comparisons, NaN included
static inline float minf(float a,float b){ return b < a ? b : a; }
static inline float clampf(float v,float lo,float hi){ return v < lo ? lo : hi < v ? hi : v; }

// ---------------- the link header ----------------

// 1-A table 5.2-1. The control channel's outbound CAC is functional type 0 with any option but 3;
// inbound, type 1 is the long CAC and 3 the short one. Elsewhere the functional type is the USC: 0 the
// non-superframe SACCH (option 0 only: both halves FACCH1), 1 the UDCH (option 3) or FACCH2 (0), 2 the
// superframe SACCH (the option says which halves are voice), 3 the superframe SACCH with idle halves
enum nxdn_kind nxdn_lich_kind(struct nxdn_lich l){
  int const functional = nxdn_lich_functional(l), option = nxdn_lich_option(l);
  if(nxdn_lich_rf(l) == NXDN_RF_CONTROL){
    if(nxdn_lich_outbound(l))
      return functional == 0 && option != 3 ? NXDN_KIND_CAC : NXDN_KIND_RESERVED;
    if(functional == 1)
      return NXDN_KIND_LONG_CAC;
    return functional == 3 ? NXDN_KIND_SHORT_CAC : NXDN_KIND_RESERVED;
  }
  switch(functional){
  case 0:
    return option == 0 ? NXDN_KIND_SACCH_SINGLE : NXDN_KIND_RESERVED;
  case 1:
    return option == 3 ? NXDN_KIND_UDCH : option == 0 ? NXDN_KIND_FACCH2 : NXDN_KIND_RESERVED;
  case 2:
    return NXDN_KIND_SACCH_SUPERFRAME;
  default:
    return option == 0 ? NXDN_KIND_SACCH_IDLE : NXDN_KIND_RESERVED;
  }
}
bool nxdn_lich_idle(struct nxdn_lich l){
  return nxdn_lich_rf(l) == NXDN_RF_CONTROL && nxdn_lich_outbound(l) && nxdn_lich_option(l) == 1;
}
// Steal flag (table 5.2-1): 11 both halves voice, 10 the second half FACCH1, 01 the first, 00 both
bool nxdn_lich_half_is_voice(struct nxdn_lich l,int half){
  return nxdn_lich_kind(l) == NXDN_KIND_SACCH_SUPERFRAME && ((nxdn_lich_option(l) >> (half == 0 ? 1 : 0)) & 1) != 0;
}
bool nxdn_lich_valid(struct nxdn_lich l){
  return l.parity_valid && nxdn_lich_kind(l) != NXDN_KIND_RESERVED;
}
char const *nxdn_kind_name(enum nxdn_kind kind){
  switch(kind){
  case NXDN_KIND_CAC: return "CAC";
  case NXDN_KIND_LONG_CAC: return "long CAC";
  case NXDN_KIND_SHORT_CAC: return "short CAC";
  case NXDN_KIND_SACCH_SINGLE: return "SACCH";
  case NXDN_KIND_SACCH_SUPERFRAME: return "SACCH superframe";
  case NXDN_KIND_SACCH_IDLE: return "SACCH idle";
  case NXDN_KIND_UDCH: return "UDCH";
  case NXDN_KIND_FACCH2: return "FACCH2";
  case NXDN_KIND_RESERVED: break;
  }
  return "reserved";
}
char const *nxdn_rf_name(enum nxdn_rf rf){
  switch(rf){
  case NXDN_RF_CONTROL: return "RCCH";
  case NXDN_RF_TRAFFIC: return "RTCH";
  case NXDN_RF_CONVENTIONAL: return "RDCH";
  case NXDN_RF_COMPOSITE: return "RTCH_C";
  }
  return "?";
}

struct nxdn_sr nxdn_sr_of(struct nxdn_block const *b){
  struct nxdn_sr const s = { (uint8_t)nxdn_block_field(b,0,2), (uint8_t)nxdn_block_field(b,2,6) };
  return s;
}

// ---------------- the frame split ----------------

// The LICH and payload symbols are descrambled here. A symbol's first bit is its sign (0 for +1 and
// +3) and its second says outer (1 for +3 and -3), so the soft values are the level itself, clamped at
// +-2 so one wild symbol cannot outweigh a whole path, and 2 - |level|, clamped at +-1
void nxdn_frame_soft(float soft[NXDN_PAYLOAD_BITS],float const symbols[NXDN_FRAME_SYMBOLS]){
  uint8_t scramble[NXDN_SCRAMBLED_SYMBOLS];
  nxdn_scrambler(scramble);
  for(int i=0; i < NXDN_PAYLOAD_BITS / 2; i++){
    int const k = NXDN_LICH_SYMBOLS + i;
    float const v = scramble[k] ? -symbols[NXDN_SYNC_SYMBOLS + k] : symbols[NXDN_SYNC_SYMBOLS + k];
    soft[2*i] = clampf(v,-2.0f,2.0f);
    soft[2*i+1] = clampf(2.0f - fabsf(v),-1.0f,1.0f);
  }
}

void nxdn_split_frame(struct nxdn_frame *f,float const symbols[NXDN_FRAME_SYMBOLS]){
  assert(f != NULL && symbols != NULL);
  memset(f,0,sizeof *f);
  uint8_t scramble[NXDN_SCRAMBLED_SYMBOLS];
  nxdn_scrambler(scramble);
  // The LICH: one bit a symbol, its sign (1-A figure 4.5-7)
  uint8_t lich = 0;
  for(int i=0; i < NXDN_LICH_SYMBOLS; i++){
    float const v = scramble[i] ? -symbols[NXDN_SYNC_SYMBOLS + i] : symbols[NXDN_SYNC_SYMBOLS + i];
    lich = (uint8_t)((lich << 1) | (v < 0 ? 1 : 0));
  }
  f->lich.value = lich >> 1;
  f->lich.parity_valid = nxdn_lich_parity(f->lich.value) == (lich & 1);
  f->kind = nxdn_lich_kind(f->lich);

  float soft[NXDN_PAYLOAD_BITS];
  nxdn_frame_soft(soft,symbols);
  switch(f->kind){
  case NXDN_KIND_CAC:
    nxdn_decode_block(&f->block,&Nxdn_cac,soft);
    f->has_block = true;
    break;
  case NXDN_KIND_LONG_CAC:
    nxdn_decode_block(&f->block,&Nxdn_long_cac,soft);
    f->has_block = true;
    break;
  case NXDN_KIND_SHORT_CAC:
    nxdn_decode_block(&f->block,&Nxdn_short_cac,soft);
    f->has_block = true;
    break;
  case NXDN_KIND_UDCH:
  case NXDN_KIND_FACCH2:
    nxdn_decode_block(&f->block,&Nxdn_udch,soft);
    f->has_block = true;
    break;
  case NXDN_KIND_SACCH_SINGLE:
  case NXDN_KIND_SACCH_SUPERFRAME:
  case NXDN_KIND_SACCH_IDLE:
    nxdn_decode_block(&f->block,&Nxdn_sacch,soft);
    f->has_block = true;
    if(f->kind == NXDN_KIND_SACCH_IDLE)
      break;
    for(int half=0; half < 2; half++){
      float const *bits = soft + Nxdn_sacch.coded_bits + half * NXDN_VOICE_HALF_BITS;
      if(!nxdn_lich_half_is_voice(f->lich,half)){
	nxdn_decode_block(&f->facch1[half],&Nxdn_facch1,bits);
	f->has_facch1[half] = true;
	continue;
      }
      float confidence = 0;
      for(int i=0; i < NXDN_VOICE_HALF_BITS; i++){
	f->voice[half][i] = bits[i] < 0 ? 1 : 0;
	confidence += minf(fabsf(bits[i]),1.0f);
      }
      f->has_voice[half] = true;
      f->voice_confidence[half] = confidence / NXDN_VOICE_HALF_BITS;
    }
    break;
  case NXDN_KIND_RESERVED:
    break;
  }
}

// ---------------- SACCH superframes ----------------

void nxdn_sacch_reset(struct nxdn_sacch_assembler *a){
  assert(a != NULL);
  memset(a,0,sizeof *a);
  a->next = -1;
}

bool nxdn_sacch_add(struct nxdn_sacch_assembler *a,struct nxdn_block const *sacch,uint64_t number,
                    uint8_t out[NXDN_SACCH_MESSAGE_OCTETS]){
  assert(a != NULL && sacch != NULL);
  if(!sacch->crc_valid){
    a->next = -1;
    return false;
  }
  struct nxdn_sr const sr = nxdn_sr_of(sacch);
  int const quarter = nxdn_sr_quarter(sr);
  if(quarter == 0){
    a->next = 0;
    memset(a->octets,0,sizeof a->octets);
  } else if(quarter != a->next || number != a->frame + 1 || sr.ran != a->ran){
    a->next = -1;
    return false;
  }
  for(int i=0; i < 18; i++){
    if(sacch->bits[8 + i] == 0)
      continue;
    int const bit = 18 * quarter + i;
    a->octets[bit / 8] |= (uint8_t)(0x80 >> (bit % 8));
  }
  a->next = quarter + 1;
  a->frame = number;
  a->ran = sr.ran;
  if(a->next < 4)
    return false;
  a->next = -1;
  if(out != NULL)
    memcpy(out,a->octets,sizeof a->octets);
  return true;
}
