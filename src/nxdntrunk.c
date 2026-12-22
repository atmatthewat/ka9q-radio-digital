// NXDN trunking and conventional channels: calls, following and encryption (see nxdntrunk.h)
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nxdntrunk.h"

// Theory of operation
//
// The model, as p25trunk.c's. One site's calls, from what its control channel broadcasts and what
// the traffic channels being received carry. Every entry point does the same three things: calls
// and transmissions that have timed out end (begin()); the message or frame is taken in; finish()
// decides again whether each call is followed and reports what changed. A call started by a message
// is reported at the end, so its START has everything the message gave.
//
// A call. One call on one traffic channel: NXDN is FDMA and a channel carries one call at a time.
// A granted call is found by the channel the grant named (a channel number or a directly assigned
// frequency, 1-A 6.5.36), a call found on a traffic channel by its frequency. Its identity is the
// call type and destination (group or unit); the source is the talker. Its id is a counter, unique
// while the struct nxdn_trunk lives.
//
// Channels. A grant names its channel in one of two ways, and only SITE_INFO's Channel Access
// Information says which: until it has been read the parser leaves the channel out and the grant is
// only logged (OTHER), never guessed. A channel number becomes a frequency through the
// configuration's table (the sites file) or its own rule (base + step x number); a number in neither
// starts the call unfollowed (NXDN_TRUNK_NOT_CHANNEL), so the log shows the number with its call and
// a table can be completed from it. A frequency number becomes a frequency by 6.5.36's base and step,
// or the configuration's for a system that defines its own.
//
// START. A grant (VCALL_ASSGN, VCALL_ASSGN_DUP; DCALL_ASSGN and its duplicate for a data call) for a
// channel with no call; or a frame on a traffic channel with no call (late entry: the grant was
// missed, or the channel is conventional, or it is a composite control channel carrying a call). A
// call found from its frames has no identity until a VCALL or TX_REL names one, and its voice is
// labelled clear meanwhile.
//
// A grant naming the call already on its channel refreshes it (last_grant). The control channel
// repeats a call's grant through the call, and the repeat keeps naming the unit that began the
// conversation, not the one talking now: so a grant never changes a call's talker once the traffic
// channel has named one (the VCALL beats the grant; sdrtrunk, GPL-3, Copyright Dennis Sheirer, met
// this on the air: NXDNTrafficChannelManager.java). A grant naming another call on the channel ends
// the call there (END_NEW_CALL).
//
// Moves. A site may grant a call on one channel and, a fraction of a second later, on another. The call
// moves: one call, not two (CALL_UPDATE with F_MOVED and the new channel), and a new transmission. Only
// such a change of mind is a move (moves()): the same group or unit and the same source, nothing
// heard on the first channel, its grants there spanning no more than NXDN_TRUNK_MOVE_SPAN and the last
// less than NXDN_TRUNK_MOVE_WINDOW old. Otherwise the two are two calls: one talkgroup may be on two
// channels at once, and a call that went to whichever was granted last would leave voice behind on the
// other. A duplicate assignment, which tells latecomers of a call that is on, moves nothing. The rule
// is sdrtrunk's (GPL-3, Copyright Dennis Sheirer; NXDNTrafficChannelManager.java).
//
// Lone frames. The receiver proves a frame lock by one CRC of 12 bits, which noise passes once in two or three
// hours on an idle channel, and then delivers a frame: a header or voice of nobody's. So on a channel
// with no call, a frame that doesn't name one (no VCALL, nor part of a talker's alias) starts none; the next frame does, if it comes within
// NXDN_TRUNK_TX_GAP and with the lock kept (continues()). Nothing is held back for it: the voice of that first
// frame, 80 ms at most, is not heard. That is lost only on coming into the middle of a transmission, since
// one heard from its beginning is named by its header. (That such frames made calls was found on the
// air by the author's other NXDN receiver, which holds the voice until the second frame.)
//
// Transmissions. A call is a series of transmissions (1-A 4.3.2, 1-B 4.1.3): a header frame (the
// non-superframe SACCH with two FACCH1s, carrying VCALL), superframes of voice whose SACCHs together
// carry a message every four frames, and an end frame carrying TX_REL. A transmission begins at a
// header frame, at a voice frame when none is in progress (late entry), or at a VCALL naming another
// talker; it ends at TX_REL or TX_REL_EX, at a control channel frame on the channel, when the
// receiver loses the frame lock (nxdn_trunk_signal_lost()), after more than NXDN_LOSS_FRAMES frame
// numbers missing, or after NXDN_TRUNK_TX_GAP with no frame. Fewer frames missing do not end it: the
// receiver loses its lock after five bad frames, and a new talker's transmission begins with a
// header. An idle frame (USC type 3) ends nothing: at 9600 bps with half rate speech it stands in
// for a FACCH1 frame that has nothing to send (intermittent operation, 1-B 4.1.2.1), and its SACCH
// is a quarter of the superframe's message like any other.
//
// Encryption: the rule of p25d and dmrd. A transmission starts clear; the last word wins; nothing is
// held back. Only a VCALL says (cipher type 6.5.27: 1 scramble, 2 DES, 3 AES are encrypted, 0 clear;
// a key number says nothing, 0 included), and a VCALL_IV, sent only with DES and AES, says encrypted.
// No grant says (1-A figures 6.4-35 to 6.4-40). So each transmission's voice is labelled by what its
// VCALLs have said so far: clear until one says encrypted, encrypted until one says clear. If the
// header is missed, an encrypted transmission's first voice is labelled clear until a VCALL arrives on
// the SACCH (four frames); the voice decoder then makes noise of it for that long. That is the price
// of losing no clear speech.
//
// Following (decide()). Every wanted call is followed, since no grant says encrypted. When a
// followed call's VCALL says encrypted, the call is no longer followed (unless follow_encrypted):
// CALL_UPDATE without F_FOLLOW. The control channel goes on repeating its grant (every 0.5 s by
// default), so the call is remembered as encrypted by its channel, destination and the source the
// grants name, refreshed by each such grant, for NXDN_TRUNK_ENCRYPTED_MEMORY after the last: a grant
// that would start it again starts it encrypted and unfollowed (F_REMEMBERED). A grant naming
// another source, or another channel, is looked at afresh. The other reasons not to follow are the
// group lists, private calls, data calls, a channel whose frequency is not known and the limit on
// calls at once; a call already followed is not dropped for the limit.
//
// Talker alias. Kenwood's radios send their alias in parts in proprietary messages (nxdnalias.c).
// The parts of a traffic channel's frames are added as the transmission's talker's, once a VCALL
// has named it; the book of radios is the site's, so a radio's parts add up across its
// transmissions and calls. A call's alias is its talker's: on a new talker it is the one known for
// that radio, or none, until that radio's alias is complete. Every call event carries it, and
// CALL_ALIAS says when it became known or changed and no other event of the same frame said so.
//
// END. DISC (on the traffic channel, or on the control channel naming the call); a grant or VCALL
// naming another call on the channel; NXDN_TRUNK_CALL_TIMEOUT with neither a frame nor a grant. An
// ended call is gone: nothing of it carries into the next call on its channel.
//
// Site and control channel. SITE_INFO gives the site's Location ID, and with it the RAN every
// channel of the site sends (its site code mod 64, 6.3), the channel access and the control
// channels; SRV_INFO the services, CCH_INFO the control channels, ADJ_SITE_INFO the neighbours.
// Control is up while control channel messages arrive, and lost after NXDN_TRUNK_CONTROL_LOSS
// without one (nxdn_trunk_tick()).

#define FAR_PAST INT64_MIN

struct entry {
  bool used;
  struct nxdn_trunk_call c;
  bool data;
  bool started_reported;      // START sent
  bool grant_refresh;         // a grant named it since the last report
  bool moved;
  bool heard;                 // a frame has come on its channel
  bool talker_changed;
  uint16_t prev_source;
  bool new_talker;
  uint32_t signature;         // of the last report
  bool have_number;
  uint64_t last_number;
  int64_t last_frame;
  uint64_t tx_serial;         // steps at each transmission's beginning and end
  uint64_t alias_serial;      // the transmission alias_pending is of
  uint16_t alias_source;      // the talker its parts are added as
  bool alias_new;             // CALL_ALIAS to report
  struct nxdn_alias_pending alias_pending;
};

struct memory {
  bool used;
  struct nxdn_chan chan;
  uint16_t destination,source;
  bool data;
  int64_t last;
};

struct nxdn_trunk {
  struct nxdn_trunk_config config;
  uint16_t *allow,*deny;
  struct nxdn_trunk_channel *channels;
  nxdn_trunk_handler handler;
  void *arg;
  struct nxdn_trunk_site site;
  struct entry calls[NXDN_TRUNK_MAX_CALLS];
  struct memory memory[NXDN_TRUNK_MAX_ENCRYPTED];
  struct {
    uint64_t freq_hz;         // 0: free
    int64_t when;
  } lone[NXDN_TRUNK_MAX_CALLS]; // channels with no call whose last frame named none
  uint32_t next_id;
  struct nxdn_trunk_label label;
  uint64_t control_hz;
  float control_offset;
  bool control_offset_known;
  struct nxdn_alias_book *aliases;
};

static char const *Event_names[] = { "CALL_START", "CALL_UPDATE", "CALL_TALKER", "CALL_END", "SITE", "CONTROL", "OTHER",
  "CALL_ALIAS" };
static char const *End_names[] = { "none", "disc", "timeout", "new call", "vcall" };
static char const *Why_names[] = { "followed", "encrypted", "group", "private", "data", "channel", "max calls", "table full" };
char const *nxdn_trunk_event_name(enum nxdn_trunk_event_type type){
  return (unsigned)type < sizeof Event_names / sizeof Event_names[0] ? Event_names[type] : "?";
}
char const *nxdn_trunk_end_name(enum nxdn_trunk_end reason){
  return (unsigned)reason < sizeof End_names / sizeof End_names[0] ? End_names[reason] : "?";
}
char const *nxdn_trunk_why_name(enum nxdn_trunk_why why){
  return (unsigned)why < sizeof Why_names / sizeof Why_names[0] ? Why_names[why] : "?";
}

static uint16_t *copy_list(uint16_t const *list,int n){
  if(list == NULL || n <= 0)
    return NULL;
  uint16_t *out = malloc((size_t)n * sizeof *out);
  if(out != NULL)
    memcpy(out,list,(size_t)n * sizeof *out);
  return out;
}

struct nxdn_trunk *create_nxdn_trunk(struct nxdn_trunk_config const *config,nxdn_trunk_handler handler,void *arg){
  struct nxdn_trunk *t = calloc(1,sizeof *t);
  if(t == NULL)
    return NULL;
  if(config != NULL)
    t->config = *config;
  else
    t->config.ran = -1;
  if(t->config.nchannels > NXDN_TRUNK_MAX_CHANNELS)
    t->config.nchannels = NXDN_TRUNK_MAX_CHANNELS;
  t->allow = copy_list(t->config.allow,t->config.nallow);
  t->deny = copy_list(t->config.deny,t->config.ndeny);
  if(t->config.nchannels > 0 && t->config.channels != NULL){
    t->channels = malloc((size_t)t->config.nchannels * sizeof *t->channels);
    if(t->channels != NULL)
      memcpy(t->channels,t->config.channels,(size_t)t->config.nchannels * sizeof *t->channels);
  }
  t->aliases = create_nxdn_alias_book();
  if((t->config.nallow > 0 && t->allow == NULL) || (t->config.ndeny > 0 && t->deny == NULL)
     || (t->config.nchannels > 0 && t->channels == NULL) || t->aliases == NULL){
    delete_nxdn_trunk(t);
    return NULL;
  }
  t->config.allow = t->allow;
  t->config.deny = t->deny;
  t->config.channels = t->channels;
  t->handler = handler;
  t->arg = arg;
  t->site.ran = -1;
  t->next_id = 1;
  return t;
}
void delete_nxdn_trunk(struct nxdn_trunk *t){
  if(t == NULL)
    return;
  free(t->allow);
  free(t->deny);
  free(t->channels);
  delete_nxdn_alias_book(t->aliases);
  free(t);
}

// ---------------- channels ----------------

uint64_t nxdn_trunk_chan_hz(struct nxdn_trunk const *t,struct nxdn_chan ch){
  if(!ch.valid)
    return 0;
  if(ch.dfa){
    uint64_t const hz = nxdn_access_hz(&t->site.access,ch.number);
    if(hz != 0)
      return hz;
    if(t->config.dfa_step_hz != 0)
      return t->config.dfa_base_hz + t->config.dfa_step_hz * ch.number;
    return 0;
  }
  for(int i=0; i < t->config.nchannels; i++)
    if(t->channels[i].number == ch.number)
      return t->channels[i].freq_hz;
  if(t->config.step_hz != 0)
    return t->config.base_hz + t->config.step_hz * ch.number;
  return 0;
}
static bool same_chan(struct nxdn_chan a,struct nxdn_chan b){
  return a.valid && b.valid && a.dfa == b.dfa && a.number == b.number;
}
struct nxdn_access const *nxdn_trunk_access(struct nxdn_trunk const *t){
  return t->site.access.known ? &t->site.access : NULL;
}
int nxdn_trunk_ran(struct nxdn_trunk const *t){
  return t->config.ran >= 0 ? t->config.ran : t->site.ran;
}
struct nxdn_trunk_site const *nxdn_trunk_site(struct nxdn_trunk const *t){
  return &t->site;
}
struct nxdn_trunk_label const *nxdn_trunk_label(struct nxdn_trunk const *t){
  return &t->label;
}
void nxdn_trunk_set_control(struct nxdn_trunk *t,uint64_t freq_hz,float offset_hz){
  t->control_hz = freq_hz;
  t->control_offset = offset_hz;
  t->control_offset_known = true;
}
int nxdn_trunk_calls(struct nxdn_trunk const *t,struct nxdn_trunk_call *out,int max){
  int n = 0;
  for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++){
    if(!t->calls[i].used)
      continue;
    if(out != NULL && n < max)
      out[n] = t->calls[i].c;
    n++;
  }
  return n;
}

// ---------------- events ----------------

static void emit(struct nxdn_trunk *t,struct nxdn_trunk_event *e){
  if(t->handler != NULL)
    t->handler(t->arg,e);
}
static void appendf(char *buf,size_t size,char const *fmt,...){
  size_t const used = strlen(buf);
  if(used + 1 >= size)
    return;
  va_list ap;
  va_start(ap,fmt);
  vsnprintf(buf + used,size - used,fmt,ap);
  va_end(ap);
}
static char const *type_name(enum nxdn_trunk_call_type type){
  switch(type){
  case NXDN_TRUNK_GROUP: return "group";
  case NXDN_TRUNK_UNIT: return "unit";
  case NXDN_TRUNK_TELEPHONE: return "telephone";
  case NXDN_TRUNK_DATA: return "data";
  }
  return "?";
}
static void describe_chan(char *buf,size_t size,struct nxdn_chan ch,uint64_t hz){
  if(ch.valid)
    appendf(buf,size," %s %u",ch.dfa ? "freq" : "chan",ch.number);
  if(hz != 0)
    appendf(buf,size," %.6f MHz",hz * 1e-6);
  else if(ch.valid)
    appendf(buf,size," (frequency not known)");
}
static void call_event(struct nxdn_trunk *t,struct entry *en,enum nxdn_trunk_event_type type,int64_t now,uint32_t extra,
                       enum nxdn_trunk_end reason){
  struct nxdn_trunk_call const *c = &en->c;
  struct nxdn_trunk_event e;
  memset(&e,0,sizeof e);
  e.type = type;
  e.time = now;
  e.call_id = c->id;
  e.call_type = c->type;
  e.freq_hz = c->freq_hz;
  e.chan = c->chan;
  e.rate = c->rate;
  e.destination = c->destination;
  e.source = c->source;
  e.prev_source = en->prev_source;
  e.why_not = c->why_not;
  e.cipher = c->cipher;
  e.key_id = c->key_id;
  e.end_reason = reason;
  e.flags = extra;
  en->alias_new = false; // this event says it
  memcpy(e.alias,c->alias,sizeof e.alias);
  if(c->alias[0] != '\0' && c->alias_verified)
    e.flags |= NXDN_TRUNK_F_ALIAS_VERIFIED;
  if(c->followed && type != NXDN_TRUNK_CALL_END)
    e.flags |= NXDN_TRUNK_F_FOLLOW;
  if(c->emergency)
    e.flags |= NXDN_TRUNK_F_EMERGENCY;
  if(c->encrypted)
    e.flags |= NXDN_TRUNK_F_ENCRYPTED;
  if(c->enc_known)
    e.flags |= NXDN_TRUNK_F_ENC_KNOWN;
  if(c->remembered)
    e.flags |= NXDN_TRUNK_F_REMEMBERED;
  if(c->full_rate)
    e.flags |= NXDN_TRUNK_F_FULL_RATE;
  if(c->duplex)
    e.flags |= NXDN_TRUNK_F_DUPLEX;
  if(type == NXDN_TRUNK_CALL_START && t->control_offset_known && c->chan.valid){
    e.flags |= NXDN_TRUNK_F_SEED;
    e.seed_offset_hz = t->control_offset;
  }
  snprintf(e.text,sizeof e.text,"call %u %s %s",c->id,nxdn_trunk_event_name(type),type_name(c->type));
  if(c->type == NXDN_TRUNK_GROUP)
    appendf(e.text,sizeof e.text," tg=%u",c->destination);
  else
    appendf(e.text,sizeof e.text," dst=%u",c->destination);
  if(c->source != 0)
    appendf(e.text,sizeof e.text," src=%u",c->source);
  if(c->alias[0] != '\0')
    appendf(e.text,sizeof e.text," alias \"%s\"%s",c->alias,c->alias_verified ? "" : " (no sum)");
  if(type == NXDN_TRUNK_CALL_TALKER && en->prev_source != 0)
    appendf(e.text,sizeof e.text," (was %u)",en->prev_source);
  describe_chan(e.text,sizeof e.text,c->chan,c->freq_hz);
  if(c->rate_known)
    appendf(e.text,sizeof e.text," %d/%s",c->rate,c->full_rate ? "EFR" : "EHR");
  if(c->emergency)
    appendf(e.text,sizeof e.text," emergency");
  if(c->encrypted)
    appendf(e.text,sizeof e.text," encrypted");
  if(c->enc_known)
    appendf(e.text,sizeof e.text," cipher=%s key=%u",nxdn_cipher_name(c->cipher),c->key_id);
  if(c->remembered)
    appendf(e.text,sizeof e.text," (remembered)");
  if(e.flags & NXDN_TRUNK_F_MOVED)
    appendf(e.text,sizeof e.text," moved");
  if(e.flags & NXDN_TRUNK_F_TRAFFIC)
    appendf(e.text,sizeof e.text," (traffic channel)");
  if(type == NXDN_TRUNK_CALL_END)
    appendf(e.text,sizeof e.text," %s",nxdn_trunk_end_name(reason));
  else if(c->followed)
    appendf(e.text,sizeof e.text," follow");
  else
    appendf(e.text,sizeof e.text," not followed (%s)",nxdn_trunk_why_name(c->why_not));
  emit(t,&e);
}
static void other_event(struct nxdn_trunk *t,int64_t now,char const *fmt,...){
  struct nxdn_trunk_event e;
  memset(&e,0,sizeof e);
  e.type = NXDN_TRUNK_OTHER;
  e.time = now;
  va_list ap;
  va_start(ap,fmt);
  vsnprintf(e.text,sizeof e.text,fmt,ap);
  va_end(ap);
  emit(t,&e);
}

// ---------------- calls ----------------

static enum nxdn_trunk_call_type classify(uint8_t call_type,bool data){
  if(data)
    return NXDN_TRUNK_DATA;
  if(nxdn_call_type_group(call_type))
    return NXDN_TRUNK_GROUP;
  if(call_type == NXDN_CALL_INTERCONNECT || call_type == NXDN_CALL_SPEED_DIAL)
    return NXDN_TRUNK_TELEPHONE;
  return NXDN_TRUNK_UNIT;
}
static struct entry *find_chan(struct nxdn_trunk *t,struct nxdn_chan ch){
  for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++)
    if(t->calls[i].used && same_chan(t->calls[i].c.chan,ch))
      return &t->calls[i];
  return NULL;
}
static struct entry *find_freq(struct nxdn_trunk *t,uint64_t hz){
  if(hz == 0)
    return NULL;
  for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++)
    if(t->calls[i].used && t->calls[i].c.freq_hz == hz)
      return &t->calls[i];
  return NULL;
}
static void end_call(struct nxdn_trunk *t,struct entry *en,enum nxdn_trunk_end reason,int64_t now){
  if(en->started_reported)
    call_event(t,en,NXDN_TRUNK_CALL_END,now,0,reason);
  memset(en,0,sizeof *en);
}
static struct entry *new_call(struct nxdn_trunk *t,int64_t now){
  for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++){
    struct entry *en = &t->calls[i];
    if(en->used)
      continue;
    memset(en,0,sizeof *en);
    en->used = true;
    en->c.id = t->next_id++;
    if(t->next_id == 0)
      t->next_id = 1;
    en->c.started = now;
    en->c.last_activity = now;
    en->c.last_grant = FAR_PAST;
    return en;
  }
  return NULL;
}
// A new transmission: clear, as the rule says, until its VCALLs say otherwise
static void begin_transmission(struct entry *en,int64_t now){
  en->tx_serial++;
  en->c.in_transmission = true;
  en->c.encrypted = false;
  en->c.enc_known = false;
  en->c.remembered = false;
  en->c.cipher = 0;
  en->c.key_id = 0;
  en->last_frame = now;
}
static void end_transmission(struct entry *en){
  if(en->c.in_transmission)
    en->tx_serial++;
  en->c.in_transmission = false;
}

static struct memory *find_memory(struct nxdn_trunk *t,struct nxdn_chan ch,uint16_t destination,uint16_t source,bool data){
  for(int i=0; i < NXDN_TRUNK_MAX_ENCRYPTED; i++){
    struct memory *m = &t->memory[i];
    if(m->used && same_chan(m->chan,ch) && m->destination == destination && m->source == source && m->data == data)
      return m;
  }
  return NULL;
}
static void remember_encrypted(struct nxdn_trunk *t,struct entry const *en,int64_t now){
  if(!en->c.chan.valid)
    return;
  struct memory *m = find_memory(t,en->c.chan,en->c.destination,en->c.grant_source,en->data);
  if(m == NULL){
    int oldest = 0;
    for(int i=0; i < NXDN_TRUNK_MAX_ENCRYPTED; i++){
      if(!t->memory[i].used){
	oldest = i;
	break;
      }
      if(t->memory[i].last < t->memory[oldest].last)
	oldest = i;
    }
    m = &t->memory[oldest];
    m->used = true;
    m->chan = en->c.chan;
    m->destination = en->c.destination;
    m->source = en->c.grant_source;
    m->data = en->data;
  }
  m->last = now;
}

// Calls and transmissions that have timed out, and memories that have
static void begin(struct nxdn_trunk *t,int64_t now){
  for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++){
    struct entry *en = &t->calls[i];
    if(!en->used)
      continue;
    int64_t last = en->c.last_activity;
    if(en->c.last_grant != FAR_PAST && en->c.last_grant > last)
      last = en->c.last_grant;
    if(now - last > NXDN_TRUNK_CALL_TIMEOUT){
      end_call(t,en,NXDN_TRUNK_END_TIMEOUT,now);
      continue;
    }
    if(en->c.in_transmission && now - en->last_frame > NXDN_TRUNK_TX_GAP)
      end_transmission(en);
  }
  for(int i=0; i < NXDN_TRUNK_MAX_ENCRYPTED; i++)
    if(t->memory[i].used && now - t->memory[i].last > NXDN_TRUNK_ENCRYPTED_MEMORY)
      t->memory[i].used = false;
}

static bool in_list(uint16_t const *list,int n,uint16_t v){
  for(int i=0; i < n; i++)
    if(list[i] == v)
      return true;
  return false;
}
static int followed_count(struct nxdn_trunk const *t,struct entry const *except){
  int n = 0;
  for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++)
    if(t->calls[i].used && &t->calls[i] != except && t->calls[i].c.followed)
      n++;
  return n;
}
static void decide(struct nxdn_trunk *t,struct entry *en){
  struct nxdn_trunk_call *c = &en->c;
  enum nxdn_trunk_why why = NXDN_TRUNK_FOLLOWED;
  if(c->freq_hz == 0)
    why = NXDN_TRUNK_NOT_CHANNEL;
  else if(en->data && !t->config.follow_data)
    why = NXDN_TRUNK_NOT_DATA;
  else if(c->encrypted && !t->config.follow_encrypted)
    why = NXDN_TRUNK_NOT_ENCRYPTED;
  else if(c->type == NXDN_TRUNK_GROUP && c->destination != 0
	  && ((t->config.nallow > 0 && !in_list(t->allow,t->config.nallow,c->destination))
	      || in_list(t->deny,t->config.ndeny,c->destination)))
    why = NXDN_TRUNK_NOT_GROUP;
  else if((c->type == NXDN_TRUNK_UNIT || c->type == NXDN_TRUNK_TELEPHONE) && t->config.ignore_private)
    why = NXDN_TRUNK_NOT_PRIVATE;
  else if(!c->followed && t->config.max_calls > 0 && followed_count(t,en) >= t->config.max_calls)
    why = NXDN_TRUNK_NOT_MAX_CALLS;
  c->why_not = why;
  c->followed = why == NXDN_TRUNK_FOLLOWED;
}
static uint32_t signature(struct entry const *en){
  struct nxdn_trunk_call const *c = &en->c;
  uint32_t h = 2166136261u;
#define MIX(v) do { h ^= (uint32_t)(v); h *= 16777619u; } while(0)
  MIX(c->followed); MIX(c->why_not); MIX(c->encrypted); MIX(c->enc_known); MIX(c->cipher); MIX(c->key_id);
  MIX(c->emergency); MIX(c->destination); MIX(c->source); MIX(c->rate); MIX(c->full_rate); MIX(c->freq_hz);
  MIX(c->freq_hz >> 32); MIX(c->type);
#undef MIX
  return h;
}
// After every entry point: decisions and reports
static void finish(struct nxdn_trunk *t,int64_t now){
  for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++){
    struct entry *en = &t->calls[i];
    if(!en->used)
      continue;
    bool const was_followed = en->c.followed;
    decide(t,en);
    if(was_followed && !en->c.followed && en->c.why_not == NXDN_TRUNK_NOT_ENCRYPTED)
      remember_encrypted(t,en,now);
    if(!en->started_reported){
      en->started_reported = true;
      call_event(t,en,NXDN_TRUNK_CALL_START,now,en->c.chan.valid ? 0 : NXDN_TRUNK_F_TRAFFIC,NXDN_TRUNK_END_NONE);
      en->signature = signature(en);
      en->grant_refresh = en->moved = en->talker_changed = false;
      continue;
    }
    if(en->talker_changed){
      call_event(t,en,NXDN_TRUNK_CALL_TALKER,now,en->new_talker ? NXDN_TRUNK_F_NEW_TALKER : 0,NXDN_TRUNK_END_NONE);
      en->talker_changed = false;
    }
    uint32_t const sig = signature(en);
    if(sig != en->signature || en->grant_refresh || en->moved){
      uint32_t flags = 0;
      if(en->grant_refresh)
	flags |= NXDN_TRUNK_F_GRANT;
      if(en->moved)
	flags |= NXDN_TRUNK_F_MOVED;
      call_event(t,en,NXDN_TRUNK_CALL_UPDATE,now,flags,NXDN_TRUNK_END_NONE);
      en->signature = sig;
      en->grant_refresh = en->moved = false;
    }
    if(en->alias_new)
      call_event(t,en,NXDN_TRUNK_CALL_ALIAS,now,0,NXDN_TRUNK_END_NONE);
  }
}

static void set_rate(struct entry *en,uint8_t mode){
  int const rate = nxdn_mode_rate(mode);
  if(rate == 0)
    return;
  en->c.rate = rate;
  en->c.full_rate = nxdn_mode_full_rate(mode);
  en->c.rate_known = true;
}
static void set_talker(struct entry *en,uint16_t source,bool new_talker){
  if(source == en->c.source)
    return;
  en->prev_source = en->c.source;
  en->c.source = source;
  en->talker_changed = true;
  en->new_talker = new_talker;
}

// A voice or data grant, from the control channel or repeated on a traffic channel
// Does this grant, for a channel with no call, move the call 'o' there? (See "Moves")
static bool moves(struct entry const *o,struct nxdn_msg const *m,enum nxdn_trunk_call_type type,bool data,int64_t now){
  struct nxdn_call const * const call = &m->call;
  return o->used && o->c.chan.valid && !same_chan(o->c.chan,m->channel)
    && m->type != NXDN_MSG_VCALL_ASSGN_DUP && m->type != NXDN_MSG_DCALL_ASSGN_DUP
    && o->c.type == type && o->data == data && o->c.destination == call->destination
    && call->has_source && o->c.grant_source == call->source
    && !o->heard && o->c.last_grant != FAR_PAST
    && o->c.last_grant - o->c.started <= NXDN_TRUNK_MOVE_SPAN && now - o->c.last_grant <= NXDN_TRUNK_MOVE_WINDOW;
}

static void grant(struct nxdn_trunk *t,struct nxdn_msg const *m,bool data,int64_t now){
  struct nxdn_call const *call = &m->call;
  if(!call->valid)
    return;
  enum nxdn_trunk_call_type const type = classify(call->call_type,data);
  if(!m->channel.valid){
    other_event(t,now,"%s %s %s=%u src=%u: no channel (%s)",nxdn_msg_type_name(m->type),type_name(type),
		type == NXDN_TRUNK_GROUP ? "tg" : "dst",call->destination,call->source,
		t->site.access.known ? "the null channel" : "no SITE_INFO yet, so its channel field cannot be read");
    return;
  }
  struct entry *en = find_chan(t,m->channel);
  if(en != NULL && (en->c.type != type || en->c.destination != call->destination || en->data != data)
     && en->c.destination != 0){
    end_call(t,en,NXDN_TRUNK_END_NEW_CALL,now);
    en = NULL;
  }
  if(en == NULL){
    // a call found on the traffic channel this grant names: the grant is its
    uint64_t const hz = nxdn_trunk_chan_hz(t,m->channel);
    struct entry *o = find_freq(t,hz);
    if(o != NULL && !o->c.chan.valid){
      if(o->c.destination != 0 && (o->c.type != type || o->c.destination != call->destination || o->data != data))
	end_call(t,o,NXDN_TRUNK_END_NEW_CALL,now);
      else {
	en = o;
	en->c.chan = m->channel;
      }
    }
  }
  if(en == NULL){
    // the same call granted on another channel first: moved
    for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++){
      struct entry *o = &t->calls[i];
      if(!moves(o,m,type,data,now))
	continue;
      en = o;
      en->c.chan = m->channel;
      en->c.freq_hz = nxdn_trunk_chan_hz(t,m->channel);
      en->moved = true;
      en->have_number = false;
      begin_transmission(en,now);
      end_transmission(en);
      set_talker(en,call->source,false);
      break;
    }
  }
  if(en == NULL){
    en = new_call(t,now);
    if(en == NULL){
      struct nxdn_trunk_event e;
      memset(&e,0,sizeof e);
      e.type = NXDN_TRUNK_CALL_START;
      e.time = now;
      e.call_type = type;
      e.chan = m->channel;
      e.freq_hz = nxdn_trunk_chan_hz(t,m->channel);
      e.destination = call->destination;
      e.source = call->source;
      e.why_not = NXDN_TRUNK_NOT_TABLE_FULL;
      snprintf(e.text,sizeof e.text,"%s %s dst=%u src=%u not tracked: table full",nxdn_msg_type_name(m->type),type_name(type),
	       call->destination,call->source);
      emit(t,&e);
      return;
    }
    en->data = data;
    en->c.type = type;
    en->c.nxdn_call_type = call->call_type;
    en->c.chan = m->channel;
    en->c.freq_hz = nxdn_trunk_chan_hz(t,m->channel);
    en->c.destination = call->destination;
    if(call->has_source){
      en->c.source = call->source;
      en->c.grant_source = call->source;
    }
    struct memory *mem = find_memory(t,m->channel,call->destination,call->has_source ? call->source : 0,data);
    if(mem != NULL){
      en->c.encrypted = true;
      en->c.remembered = true;
    }
  } else if(en->c.destination == 0){
    // a call found on the traffic channel before its identity: the grant gives it
    en->c.type = type;
    en->c.nxdn_call_type = call->call_type;
    en->c.destination = call->destination;
    en->data = data;
  }
  if(call->has_source){
    struct memory *mem = find_memory(t,m->channel,call->destination,call->source,data);
    if(mem != NULL)
      mem->last = now;
    if(en->c.grant_source != 0 && en->c.grant_source != call->source){
      // another radio granted the call: a new talker. One being received is named by its VCALL; one
      // let go as encrypted is looked at afresh, unless it too is remembered
      en->c.grant_source = call->source;
      if(!en->c.followed && en->c.encrypted){
	begin_transmission(en,now);
	end_transmission(en);
	if(mem != NULL){
	  en->c.encrypted = true;
	  en->c.remembered = true;
	}
	set_talker(en,call->source,true);
      }
    }
    if(en->c.grant_source == 0)
      en->c.grant_source = call->source;
    if(en->c.source == 0)
      set_talker(en,call->source,false);
  }
  if(!en->c.rate_known){
    set_rate(en,call->mode);
    if(m->channel.dfa && m->channel.rate != 0 && !en->c.rate_known)
      en->c.rate = m->channel.rate;
  }
  en->c.emergency = en->c.emergency || call->emergency;
  en->c.duplex = call->duplex;
  en->c.last_grant = now;
  if(en->started_reported)
    en->grant_refresh = true;
}

// ---------------- the site ----------------

static void site_event(struct nxdn_trunk *t,int64_t now,uint32_t flags,uint32_t location,uint64_t hz,char const *text){
  struct nxdn_trunk_event e;
  memset(&e,0,sizeof e);
  e.type = NXDN_TRUNK_SITE;
  e.time = now;
  e.flags = flags;
  e.location = location;
  e.ran = t->site.ran;
  e.freq_hz = hz;
  snprintf(e.text,sizeof e.text,"%s",text);
  emit(t,&e);
}
static void site_info(struct nxdn_trunk *t,struct nxdn_msg const *m,int64_t now){
  struct nxdn_trunk_site *s = &t->site;
  bool changed = !s->known || s->location != m->location || s->access.dfa != m->access.dfa
    || s->access.step != m->access.step || s->access.base != m->access.base || s->services != m->services
    || s->isolated != m->site_isolated || s->control[0].valid != m->control[0].valid || s->control[1].valid != m->control[1].valid // none in the DFA version
    || (m->control[0].valid && !same_chan(s->control[0],m->control[0]))
    || (m->control[1].valid && !same_chan(s->control[1],m->control[1]));
  s->known = true;
  s->location = m->location;
  s->ran = nxdn_location_ran(m->location);
  s->access = m->access;
  s->services = m->services;
  s->isolated = m->site_isolated;
  s->control[0] = m->control[0];
  s->control[1] = m->control[1];
  for(int i=0; i < 2; i++)
    s->control_hz[i] = nxdn_trunk_chan_hz(t,s->control[i]);
  if(!changed)
    return;
  char text[200];
  snprintf(text,sizeof text,"site %s system %u site %u ran %d, %s",nxdn_category_name(nxdn_location_category(m->location)),
	   nxdn_location_system(m->location),nxdn_location_site(m->location),s->ran,m->access.dfa ? "frequencies" : "channel numbers");
  for(int i=0; i < 2; i++)
    if(s->control[i].valid){
      appendf(text,sizeof text,", control");
      describe_chan(text,sizeof text,s->control[i],s->control_hz[i]);
    }
  appendf(text,sizeof text,", services 0x%04X%s",s->services,s->isolated ? ", isolated" : "");
  site_event(t,now,0,m->location,s->control_hz[0],text);
}
static void adjacent(struct nxdn_trunk *t,struct nxdn_msg const *m,int64_t now){
  struct nxdn_trunk_site *s = &t->site;
  for(int i=0; i < m->nadjacent; i++){
    struct nxdn_adjacent const *a = &m->adjacent[i];
    int k;
    for(k=0; k < s->nadjacent; k++)
      if(s->adjacent[k].site_number == a->site_number)
	break;
    uint64_t const hz = nxdn_trunk_chan_hz(t,a->control);
    if(k < s->nadjacent && s->adjacent[k].location == a->location && same_chan(s->adjacent[k].control,a->control))
      continue;
    if(k == s->nadjacent){
      if(s->nadjacent >= NXDN_TRUNK_MAX_ADJACENT)
	continue;
      s->nadjacent++;
    }
    s->adjacent[k].location = a->location;
    s->adjacent[k].site_number = a->site_number;
    s->adjacent[k].control = a->control;
    s->adjacent[k].control_hz = hz;
    char text[200];
    snprintf(text,sizeof text,"adjacent site %u: system %u site %u,",a->site_number,nxdn_location_system(a->location),
	     nxdn_location_site(a->location));
    describe_chan(text,sizeof text,a->control,hz);
    site_event(t,now,NXDN_TRUNK_F_ADJACENT,a->location,hz,text);
  }
}
static void control_activity(struct nxdn_trunk *t,int64_t now){
  t->site.last_control = now;
  if(t->site.control_up)
    return;
  t->site.control_up = true;
  struct nxdn_trunk_event e;
  memset(&e,0,sizeof e);
  e.type = NXDN_TRUNK_CONTROL;
  e.time = now;
  e.freq_hz = t->control_hz;
  snprintf(e.text,sizeof e.text,"control channel acquired");
  emit(t,&e);
}

void nxdn_trunk_control(struct nxdn_trunk *t,struct nxdn_msg const *m,int64_t now){
  begin(t,now);
  control_activity(t,now);
  char text[200];
  switch(m->type){
  case NXDN_MSG_SITE_INFO:
    site_info(t,m,now);
    break;
  case NXDN_MSG_SRV_INFO:
    if(m->services != t->site.services || m->site_isolated != t->site.isolated){
      t->site.services = m->services;
      t->site.isolated = m->site_isolated;
      snprintf(text,sizeof text,"services 0x%04X%s",m->services,m->site_isolated ? ", isolated" : "");
      site_event(t,now,0,t->site.location,0,text);
    }
    break;
  case NXDN_MSG_CCH_INFO:
    for(int i=0; i < 2; i++){
      if(same_chan(t->site.control[i],m->control[i]) || !m->control[i].valid)
	continue;
      t->site.control[i] = m->control[i];
      t->site.control_hz[i] = nxdn_trunk_chan_hz(t,m->control[i]);
      snprintf(text,sizeof text,"%s control channel%s",i ? "second" : "first",m->new_control && i == 0 ? " (moving)" : "");
      describe_chan(text,sizeof text,m->control[i],t->site.control_hz[i]);
      site_event(t,now,0,t->site.location,t->site.control_hz[i],text);
    }
    break;
  case NXDN_MSG_ADJ_SITE_INFO:
    adjacent(t,m,now);
    break;
  case NXDN_MSG_VCALL_ASSGN:
  case NXDN_MSG_VCALL_ASSGN_DUP:
    grant(t,m,false,now);
    break;
  case NXDN_MSG_DCALL_ASSGN:
  case NXDN_MSG_DCALL_ASSGN_DUP:
    grant(t,m,true,now);
    break;
  case NXDN_MSG_DISC:
    if(m->call.valid)
      for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++){
	struct entry *en = &t->calls[i];
	if(en->used && en->c.destination == m->call.destination && en->c.type == classify(m->call.call_type,en->data))
	  end_call(t,en,NXDN_TRUNK_END_DISC,now);
      }
    break;
  case NXDN_MSG_IDLE:
    break;
  default: {
    char buf[200];
    nxdn_msg_describe(buf,sizeof buf,m,nxdn_trunk_access(t));
    other_event(t,now,"%s",buf);
    break;
  }
  }
  finish(t,now);
}

// ---------------- traffic channels ----------------

static void fill_label(struct nxdn_trunk *t,struct entry const *en){
  struct nxdn_trunk_label *l = &t->label;
  memset(l,0,sizeof *l);
  if(en == NULL)
    return;
  struct nxdn_trunk_call const *c = &en->c;
  l->decision = c->encrypted ? NXDN_TRUNK_VOICE_ENCRYPTED : NXDN_TRUNK_VOICE_CLEAR;
  l->call_id = c->id;
  l->call_type = c->type;
  l->destination = c->destination;
  l->source = c->source;
  l->emergency = c->emergency;
  l->encrypted = c->encrypted;
  l->enc_known = c->enc_known;
  l->cipher = c->cipher;
  l->key_id = c->key_id;
  l->full_rate = c->full_rate;
  l->rate_known = c->rate_known;
}

// A traffic channel call with no grant behind it
static struct entry *traffic_call(struct nxdn_trunk *t,uint64_t freq_hz,int64_t now){
  struct entry *en = new_call(t,now);
  if(en == NULL)
    return NULL;
  en->c.freq_hz = freq_hz;
  en->c.type = NXDN_TRUNK_GROUP;
  return en;
}

// A frame that names no call, on a channel that has none: does it follow another? If not it is remembered,
// for the next (see "Lone frames")
static bool continues(struct nxdn_trunk *t,uint64_t freq_hz,int64_t now){
  int slot = 0;
  for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++){
    if(t->lone[i].freq_hz == freq_hz){
      bool const recent = now - t->lone[i].when <= NXDN_TRUNK_TX_GAP;
      t->lone[i].when = now;
      if(recent)
	t->lone[i].freq_hz = 0;
      return recent;
    }
    if(t->lone[slot].freq_hz != 0 && (t->lone[i].freq_hz == 0 || t->lone[i].when < t->lone[slot].when))
      slot = i; // a free one, or the oldest
  }
  t->lone[slot].freq_hz = freq_hz;
  t->lone[slot].when = now;
  return false;
}

// A VCALL heard on the traffic channel: identity and encryption
static struct entry *vcall(struct nxdn_trunk *t,struct entry *en,uint64_t freq_hz,struct nxdn_msg const *m,bool header,int64_t now){
  struct nxdn_call const *call = &m->call;
  enum nxdn_trunk_call_type const type = classify(call->call_type,false);
  if(call->valid && en != NULL && en->c.destination != 0 && (en->c.destination != call->destination || en->c.type != type)){
    // the channel carries another call now
    end_call(t,en,NXDN_TRUNK_END_VCALL,now);
    en = NULL;
  }
  if(en == NULL){
    en = traffic_call(t,freq_hz,now);
    if(en == NULL)
      return NULL;
    begin_transmission(en,now);
  }
  if(call->valid){
    if(en->c.destination == 0){
      en->c.type = type;
      en->c.nxdn_call_type = call->call_type;
      en->c.destination = call->destination;
    }
    if(call->has_source && call->source != en->c.source){
      bool const another = en->c.source != 0;
      // another talker: a transmission of its own, looked at afresh (unless this VCALL is the
      // header's, which began it already)
      if(another && !header)
	begin_transmission(en,now);
      set_talker(en,call->source,another);
    }
    set_rate(en,call->mode);
    en->c.emergency = call->emergency;
    en->c.duplex = call->duplex;
  }
  if(m->has_cipher){
    en->c.encrypted = m->cipher != NXDN_CIPHER_NONE;
    en->c.enc_known = true;
    en->c.cipher = m->cipher;
    en->c.key_id = m->key_id;
    en->c.remembered = false;
  }
  return en;
}

// Talker aliases (nxdnalias.c): the call's alias is its talker's. The parts follow the call's
// transmissions and its talker as they stand after the frame
// The call's alias is now this (NULL: none); CALL_ALIAS when that changes it
static void set_alias(struct entry *en,struct nxdn_alias const *a){
  char const *text = a != NULL ? a->text : "";
  bool const verified = a != NULL && a->verified;
  if(strcmp(en->c.alias,text) == 0 && en->c.alias_verified == verified)
    return;
  snprintf(en->c.alias,sizeof en->c.alias,"%s",text);
  en->c.alias_verified = verified;
  en->alias_new = a != NULL; // a talker with none known: its TALKER event says so
}
static void take_alias(struct entry *en,struct nxdn_alias const *a){
  if(a->source == en->c.source)
    set_alias(en,a);
}
static void alias_frame(struct nxdn_trunk *t,struct entry *en,struct nxdn_trunk_frame const *f){
  struct nxdn_alias a;
  if(en->alias_serial != en->tx_serial || en->alias_pending.transmission == 0){
    nxdn_alias_transmission(t->aliases,&en->alias_pending);
    en->alias_serial = en->tx_serial;
    en->alias_source = 0;
  }
  if(en->c.source != en->alias_source){
    // another talker: the alias already known for it, or none until its parts come
    en->alias_source = en->c.source;
    set_alias(en,nxdn_alias_lookup(t->aliases,en->c.source));
    if(nxdn_alias_source(t->aliases,&en->alias_pending,en->alias_source,&a))
      take_alias(en,&a);
  }
  for(int i=0; i < f->nmsgs; i++){
    struct nxdn_alias_part part;
    if(nxdn_alias_part_of(f->msgs[i],&part) && nxdn_alias_add(t->aliases,&en->alias_pending,&part,en->alias_source,&a))
      take_alias(en,&a);
  }
}

int nxdn_trunk_traffic(struct nxdn_trunk *t,uint64_t freq_hz,struct nxdn_trunk_frame const *f,int64_t now){
  begin(t,now);
  memset(&t->label,0,sizeof t->label);
  struct entry *en = find_freq(t,freq_hz);
  bool const voice = f->voice[0] || f->voice[1];
  bool release = false, disc = false, named = false;
  for(int i=0; i < f->nmsgs; i++){
    enum nxdn_msg_type const type = f->msgs[i]->type;
    struct nxdn_alias_part part;
    named = named || (type == NXDN_MSG_VCALL && f->msgs[i]->call.valid) || nxdn_alias_part_of(f->msgs[i],&part);
    release = release || type == NXDN_MSG_TX_REL || type == NXDN_MSG_TX_REL_EX;
    disc = disc || type == NXDN_MSG_DISC;
  }
  // The frame itself: where transmissions begin and end
  switch(f->kind){
  case NXDN_KIND_CAC:
  case NXDN_KIND_LONG_CAC:
  case NXDN_KIND_SHORT_CAC:
    if(en != NULL)
      end_transmission(en);
    break;
  case NXDN_KIND_SACCH_SINGLE:
    // a header begins a transmission; the same framing carries the end (TX_REL)
    if(!release){
      if(en == NULL && (named || continues(t,freq_hz,now)))
	en = traffic_call(t,freq_hz,now);
      if(en != NULL)
	begin_transmission(en,now);
    }
    break;
  case NXDN_KIND_SACCH_SUPERFRAME:
  case NXDN_KIND_SACCH_IDLE:      // intermittent operation: the transmission goes on
    if(en != NULL && en->c.in_transmission && en->have_number && f->number > en->last_number + NXDN_LOSS_FRAMES)
      end_transmission(en); // too many frames lost: whatever follows is another
    if(voice || f->nmsgs > 0){
      if(en == NULL && (named || continues(t,freq_hz,now)))
	en = traffic_call(t,freq_hz,now);
      if(en != NULL && !en->c.in_transmission)
	begin_transmission(en,now); // late entry
    }
    break;
  default:
    break;
  }
  // Its messages
  for(int i=0; i < f->nmsgs; i++){
    struct nxdn_msg const *m = f->msgs[i];
    switch(m->type){
    case NXDN_MSG_VCALL:
      en = vcall(t,en,freq_hz,m,f->kind == NXDN_KIND_SACCH_SINGLE,now);
      break;
    case NXDN_MSG_VCALL_IV:
      if(en != NULL){
	en->c.encrypted = true;
	en->c.enc_known = true;
      }
      break;
    case NXDN_MSG_TX_REL:
    case NXDN_MSG_TX_REL_EX:
      if(en != NULL && m->call.valid){
	if(en->c.destination == 0){
	  en->c.type = classify(m->call.call_type,false);
	  en->c.destination = m->call.destination;
	}
	if(m->call.has_source && en->c.source == 0)
	  set_talker(en,m->call.source,false);
      }
      break;
    case NXDN_MSG_VCALL_ASSGN:
    case NXDN_MSG_VCALL_ASSGN_DUP:
      grant(t,m,false,now);
      en = find_freq(t,freq_hz);
      break;
    case NXDN_MSG_DCALL_ASSGN:
    case NXDN_MSG_DCALL_ASSGN_DUP:
      grant(t,m,true,now);
      en = find_freq(t,freq_hz);
      break;
    default:
      break;
    }
  }
  if(en != NULL){
    alias_frame(t,en,f);
    en->c.last_activity = now;
    en->last_frame = now;
    en->heard = true;
    en->have_number = true;
    en->last_number = f->number;
    if(voice)
      en->c.had_voice = true;
  }
  fill_label(t,en);
  int const decision = t->label.decision;
  if(en != NULL && release)
    end_transmission(en);
  if(en != NULL && disc)
    end_call(t,en,NXDN_TRUNK_END_DISC,now);
  finish(t,now);
  return decision;
}

void nxdn_trunk_signal_lost(struct nxdn_trunk *t,uint64_t freq_hz,int64_t now){
  begin(t,now);
  for(int i=0; i < NXDN_TRUNK_MAX_CALLS; i++)
    if(t->lone[i].freq_hz == freq_hz)
      t->lone[i].freq_hz = 0;
  struct entry *en = find_freq(t,freq_hz);
  if(en != NULL){
    end_transmission(en);
    en->have_number = false;
  }
  finish(t,now);
}

void nxdn_trunk_tick(struct nxdn_trunk *t,int64_t now){
  begin(t,now);
  if(t->site.control_up && now - t->site.last_control > NXDN_TRUNK_CONTROL_LOSS){
    t->site.control_up = false;
    struct nxdn_trunk_event e;
    memset(&e,0,sizeof e);
    e.type = NXDN_TRUNK_CONTROL;
    e.time = now;
    e.flags = NXDN_TRUNK_F_LOST;
    e.freq_hz = t->control_hz;
    snprintf(e.text,sizeof e.text,"control channel lost");
    emit(t,&e);
  }
  finish(t,now);
}
