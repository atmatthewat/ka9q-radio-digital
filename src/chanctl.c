// Ask radiod to create, keep alive and release receiver channels on behalf of a client program
// Commands go to radiod's command group; its answers come back there, on the status group (they are one)
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <assert.h>
#include <errno.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/socket.h>

#include "misc.h"
#include "multicast.h"
#include "rtp.h"
#include "status.h"
#include "radio.h"
#include "chanctl.h"

// Theory of operation
//
// radiod's terms. radiod has no separate create, keepalive or delete command. Any command packet
// names an SSRC; if no channel has that SSRC, radiod makes one from its [global] template and then
// applies the packet's fields to it, in packet order (radio_status.c). Every command packet,
// a bare poll (tag and SSRC only) included, reloads the channel's lifetime from its last LIFETIME
// setting, and the channel counts its lifetime down one per block, going at 0 (radio.c). A
// lifetime of 0 never runs down: that is a permanent channel, and it is also the template's
// default (defaults.h DEFAULT_LIFETIME). So here:
// - a request is one FULL command: every field of the format, the frequency and LIFETIME;
// - a keepalive is a command carrying only LIFETIME;
// - a release is LIFETIME 1, so the channel goes at its next block. None is sent for a channel
//   whose lifetime has run out since our last command: radiod has let that one go already.
// The lifetime is given in seconds and sent in blocks (frames()), using the block time learned
// from status. A channel asked for with a lifetime goes by itself if the client stops, so a
// client that dies leaves nothing behind for longer than that.
//
// Why a keepalive is never a bare poll. If radiod has lost the channel (it ran out, radiod
// restarted, someone else released it), a poll makes a new channel from the template, with the
// template's frequency, format and lifetime 0: a permanent channel nobody will ever release. A
// keepalive's LIFETIME means such a channel at worst lives one lifetime. Status then shows it in
// the wrong form, and the entry goes back to PENDING and asks for it in full (chanctl_observe()).
// Polls are sent only to someone else's channel (SHARED below), where setting the lifetime would
// override its owner's choice, and only while its status shows it surely still there.
//
// Pacing. radiod queues at most two commands per channel and executes one per block, dropping
// the rest, so commands for one SSRC go at most every Min_gap. Refreshes go every third of the
// lifetime (refresh_interval()), so one can be lost and the next still comes in time.
//
// Whose channel is it? A command to an SSRC that is somebody else's channel changes that channel:
// radiod retunes it, moves it to our group, and lets it go when we release it or stop refreshing it.
// And radiod numbers a configured channel by its frequency in kHz, as chanctl_ssrc() does, so the
// user's own channel on a frequency we want has just the SSRC we would ask for. A channel's regular
// status goes to its own data group, where the caller may well not be listening. So nothing is sent
// that could touch a channel until radiod's channels are known, all of them:
// - The handle listens to radiod's status group on a thread of its own (listener()). radiod answers
//   every command there, whoever sent it, so a channel made or changed by any client is seen.
// - It surveys the channels (survey_tick()): a poll of SSRC 0xffffffff, which every channel answers
//   there and which creates and changes nothing, and one of SSRC 0, which radiod itself answers and
//   so says it is there even with no channels at all. A survey is over when radiod has answered and no channel
//   has been heard from for the first time for Survey_quiet, twice over, in case an answer was lost.
//   Until the first is over chanctl_ssrc() and chanctl_request() say EAGAIN. After that there is
//   one every Survey_every, one when radiod is found to have restarted (its count of input samples
//   went back: note_samples()), and one whenever a channel is not where it should be. A channel that a survey
//   doesn't hear from is gone.
// - A request for an SSRC that is someone else's channel is refused (EEXIST: another frequency or
//   form, which it would change under its owner) or the channel is shared (the same frequency and
//   form: use it as it is). chanctl_ssrc() steps past the ones that would be refused.
// - No command is sent blind to a channel of ours: radiod may have restarted, and quickly, with a
//   configuration that gives its SSRC to a channel of the user's. A keepalive, a release or a change
//   goes out within Just_now of a status that shows the channel to be ours still. Mostly that means
//   on the next status, half a second away at most: the command is armed (send_or_arm()) and
//   observe_entry() sends it. If no status comes (arm_tick()) a survey says what is there now.
//   A request that radiod doesn't confirm is repeated Full_tries times in all, then waits for a survey.
//   A new one waits for a survey too when nothing has been heard from radiod for a while.
// - A status says whose the channel is by the tag of the last command it took, which is one of ours if
//   we sent it (our_tag()), and by its lifetime: ours always has one, a configured channel none.
//   One of ours that turns out to be someone else's is given up (chanctl_observe()).
// Not seen this way: a channel with a TTL of 0 when radiod is on another host. Its status never
// leaves that host.
//
// What else status tells us. The front end's tuning, so a frequency it does not cover can be
// refused (ERANGE) rather than asked for: a radiod whose front end is not locked would retune it
// for the channel, and every channel left outside the new coverage would go quiet. radiod's block
// time. And it confirms a request: the entry is UP once a status shows the SSRC on the frequency
// and in the form asked for (same_form()). The caller passes on the status it reads itself
// (chanctl_observe()), which is how a channel of ours is heard from about twice a second.
//
// The kinds and states of an entry.
// - OWN: made by us. PENDING after a request, resent at First_retry and doubling, until
//   status confirms it; UP once confirmed, kept alive by keepalives; back to PENDING if status
//   shows it changed or recreated from the template, or a survey doesn't find it; RELEASING after a
//   release, the release resent while status still shows it running, forgotten after Release_hold.
//   PENDING and 'unsent': to be asked for (again), once the survey it waits for is over and if
//   its SSRC is then free (claim()).
// - SHARED: someone else's channel with a lifetime, in our form. Polled to keep it, every third of
//   the lifetime its last status showed left (its owner's, not ours), never released; if a survey finds
//   it gone, it becomes OWN and is asked for in full.
// - STATIC: someone else's permanent channel in our form. Nothing is ever sent for it.
// An entry nobody has asked for or refreshed within its lifetime is forgotten (maintain()),
// since radiod has let the channel go by then.
//
// Threads. The caller's threads and the listener share the handle under its mutex; every function in
// chanctl.h takes it.
//
// The template's payload type. radiod skips the payload type update on a command that also
// restarts the demodulator, as a new channel's first command does when its sample rate differs
// from the template's, so the stream keeps the template's payload type. A PENDING entry whose
// status shows the wrong type sends two encoding changes, which make radiod recompute it, at most
// twice (see chanctl_observe()).

// radiod's block time until its status tells us (defaults.h DEFAULT_BLOCKTIME)
static double const Default_blocktime = 0.020;
// At most one command per SSRC this often. radiod queues two commands per channel and executes one
// per block (radio.h CQLEN, radio.c handle_commands()), dropping the rest; tune.c sends at 10 Hz
static int64_t const Min_gap = 100000000LL;
// Unanswered requests are resent after this, then after twice as long, Full_tries in all
static int64_t const First_retry = 250000000LL;
static int const Full_tries = 3;
// Released channels are forgotten after this
static int64_t const Release_hold = 2000000000LL;
// A release still not taken this long after it was sent is sent again, up to Release_tries in all
static int64_t const Last_wait = 1000000000LL; // chanctl_destroy() gives the channels this long to be released
static int64_t const Release_retry = 300000000LL;
static int const Release_tries = 3;
// Someone else's channel is taken to be gone this long after its lifetime should have run out
static int64_t const Expiry_margin = 1000000000LL;
// A channel's next status is due within this, or within three of its regular status intervals if longer
static int64_t const Fresh = 1000000000LL;
static int64_t const Just_now = 50000000LL; // a command may go to a channel seen to be ours this lately
// Surveys. radiod's channels answer four per block, so a new one is heard from every few blocks at most
static int64_t const Survey_quiet = 300000000LL;
static int64_t const Survey_retry = 300000000LL;   // no answer from radiod: ask again, doubling up to
static int64_t const Survey_max_retry = 2000000000LL;
static int64_t const Survey_lost = 1500000000LL;   // no answer for this long: radiod is gone, or restarting
static int64_t const Survey_silent = 5000000000LL; // and this long is worth a line on standard error
static int64_t const Quiet_radio = 2000000000LL; // nothing heard from radiod for this long: a request needs one first
static int64_t const Survey_every = 30000000000LL;
static int const Survey_rounds = 2;
#define NTAGS 6 // our last commands for a channel; the most one status can be behind

enum command { NOTHING, FULL, KEEPALIVE, POLL, RELEASE, OTHER_ENCODING, ENCODING };

enum kind {
  OWN,       // we created it, we refresh it with LIFETIME and release it
  SHARED,    // someone else's dynamic channel in our form: we keep it alive with polls and never kill it
  STATIC,    // someone else's permanent channel (lifetime 0) in our form: used as is, nothing sent
};

struct entry {
  struct entry *next;
  uint32_t ssrc;
  double frequency;
  struct chanctl_format format;
  double lifetime;         // s, 0 = none
  enum chanctl_state state;
  enum kind kind;
  bool kept;               // by chanctl_keep(): the program's own configuration
  uint32_t tag;            // of the last command sent
  uint32_t tags[NTAGS];    // and of those before it, the last one first
  bool unsent;             // PENDING, and to be asked for by claim(), not resent
  int full_tries;          // times asked for since then
  uint64_t wait;           // nothing is sent before this survey is over
  int64_t confirmed;       // last status that showed it to be ours, in our form
  enum command armed;      // to be sent at its next status
  int64_t armed_at;
  int64_t first_request;   // when it went PENDING
  int64_t last_send;       // last command of any kind
  int64_t retry;           // current retry interval while PENDING
  int64_t last_wanted;     // last request() or refresh()
  int64_t released;
  int release_tries;
  int pt_fixes;
};

// Last status seen for each SSRC of our radiod
struct seen {
  struct seen *next;
  uint32_t ssrc;
  double frequency;
  struct chanctl_format format;
  bool have_format;
  double lifetime;         // s remaining, 0 = none
  uint32_t tag;            // of the last command it took
  int64_t when;
  // Released by us, or its status said it was ending: its SSRC is free. Cleared by a later status of
  // a channel there
  bool gone;
};

struct chanctl {
  pthread_mutex_t mutex;   // all of the below
  struct sockaddr_storage radio;
  int fd;                  // commands
  int status_fd;           // radiod's status group: listener() only
  pthread_t listener;
  bool stop;
  // What radiod's channels are
  bool learned;            // 'seen' holds all of them
  bool surveying;
  bool answered;           // radiod has answered this survey
  bool silent;             // it hasn't for so long that we said so
  int round;
  uint64_t survey;         // number of the last survey started
  uint64_t survey_done;    // and of the last one over
  int64_t survey_start;
  int64_t survey_poll;     // its last poll
  int64_t survey_retry;
  int64_t survey_news;     // last channel heard from for the first time in this round
  int64_t survey_end;      // when the last one was over
  int64_t heard;           // last status of any kind
  int64_t samples;         // radiod's count of input samples, the most seen; 0 if not yet known
  // Front end, from status
  bool fe_known;
  double fe_frequency;     // first LO, Hz
  float fe_min_IF,fe_max_IF;
  double blocktime;        // s
  struct entry *entries;
  struct seen *seen;
};

static int64_t now_ns(void);
static void *listener(void *arg);
static void observe(struct chanctl *ctl,struct frontend const *frontend,chan_t const *chan,int64_t now);
static void observe_entry(struct chanctl *ctl,struct entry *e,struct seen *s,chan_t const *chan,int64_t now);
static void note_samples(struct chanctl *ctl,struct frontend const *frontend,chan_t const *chan,int64_t now);
static uint64_t start_survey(struct chanctl *ctl,int64_t now);
static void survey_tick(struct chanctl *ctl,int64_t now);
static int ask(struct chanctl *ctl,uint32_t ssrc,double frequency,struct chanctl_format const *format,double lifetime,bool keep);
static int request(struct chanctl *ctl,uint32_t ssrc,double frequency,struct chanctl_format const *format,double lifetime,bool keep,int64_t now);
static int release(struct chanctl *ctl,uint32_t ssrc,int64_t now);
static struct entry *find_entry(struct chanctl *ctl,uint32_t ssrc);
static struct seen *find_seen(struct chanctl *ctl,uint32_t ssrc);
static bool alive(struct seen const *s,int64_t now);
static bool surely_alive(struct seen const *s,int64_t now);
static bool our_tag(struct entry const *e,uint32_t tag);
static int64_t fresh_limit(struct chanctl const *ctl,struct entry const *e);
static void ask_again(struct entry *e,int64_t now,uint64_t wait);
static int claim(struct chanctl *ctl,struct entry *e,int64_t now);
static void remove_entry(struct chanctl *ctl,struct entry *e);
static void maintain(struct chanctl *ctl,int64_t now);
static bool same_form(double f1,struct chanctl_format const *a,double f2,struct chanctl_format const *b);
static bool covered(struct chanctl const *ctl,double frequency,struct chanctl_format const *format);
static int frames(struct chanctl const *ctl,double seconds);
static int64_t refresh_interval(struct entry const *e);
static int send_command(struct chanctl *ctl,struct entry *e,enum command what,int64_t now);
static int send_or_arm(struct chanctl *ctl,struct entry *e,enum command what,int64_t now);
static void arm_tick(struct chanctl *ctl,int64_t now);
static int send_poll(struct chanctl *ctl,uint32_t ssrc);
static int send_packet(struct chanctl *ctl,uint8_t const *buffer,size_t len);
static int keep_alive(struct chanctl *ctl,struct entry *e,int64_t now);

int chanctl_format(struct chanctl_format *format,struct frontend const *frontend,chan_t const *chan){
  if(format == NULL || chan == NULL)
    return -1;
  (void)frontend; // nothing needed from it yet
  memset(format,0,sizeof *format);
  if(chan->output.samprate <= 0 || (chan->output.channels != 1 && chan->output.channels != 2)
     || (chan->output.dest_socket.ss_family != AF_INET && chan->output.dest_socket.ss_family != AF_INET6))
    return -1;

  // decode_status.c leaves gains as amplitude ratios and squelch levels as power ratios; commands take dB
  format->demod_type = chan->demod_type;
  format->samprate = chan->output.samprate;
  format->channels = chan->output.channels;
  format->encoding = chan->output.encoding;
  format->low = chan->filter.min_IF;
  format->high = chan->filter.max_IF;
  format->kaiser_beta = chan->filter.kaiser_beta;
  format->filter2 = chan->filter2.blocking;
  format->shift = chan->tune.shift;
  format->maxdelay = chan->output.maxdelay;
  format->status_interval = chan->status.output_interval;
  format->agc = chan->linear.agc;
  format->gain = voltage2dB(chan->output.gain);
  format->headroom = voltage2dB(chan->output.headroom);
  format->hangtime = chan->linear.hangtime;
  format->threshold = voltage2dB(chan->linear.threshold);
  format->recovery_rate = voltage2dB(chan->linear.recovery_rate);
  format->pll = chan->pll.enable;
  format->pll_square = chan->pll.square;
  format->pll_bw = chan->pll.loop_bw;
  format->envelope = chan->linear.env;
  format->isb = chan->filter2.out.isb;
  format->snr_squelch = chan->squelch.snr_enable;
  format->squelch_open = power2dB(chan->squelch.open);
  format->squelch_close = power2dB(chan->squelch.close);
  format->threshold_extend = chan->fm.threshold;
  format->data = chan->output.dest_socket;
  format->pt = chan->output.rtp.type;
  return 0;
}

struct chanctl *chanctl_create(struct sockaddr_storage const *radio,char const *iface,int ttl){
  if(radio == NULL || (radio->ss_family != AF_INET && radio->ss_family != AF_INET6)){
    errno = EINVAL;
    return NULL;
  }
  struct chanctl *ctl = calloc(1,sizeof *ctl);
  if(ctl == NULL)
    return NULL;
  ctl->radio = *radio;
#if defined(__APPLE__) || defined(__FreeBSD__)
  // decode_socket() doesn't fill in the BSD length field; joining the group fails without it
  if(ctl->radio.ss_family == AF_INET)
    ((struct sockaddr_in *)&ctl->radio)->sin_len = sizeof(struct sockaddr_in);
  else
    ((struct sockaddr_in6 *)&ctl->radio)->sin6_len = sizeof(struct sockaddr_in6);
#endif
  if(getportnumber(&ctl->radio) <= 0)
    setportnumber(&ctl->radio,DEFAULT_STAT_PORT); // radiod listens for commands on its status group (radio.c, Ctl_fd)
  ctl->blocktime = Default_blocktime;
  ctl->fd = output_mcast(&ctl->radio,iface,ttl,-1);
  ctl->status_fd = ctl->fd != -1 ? listen_mcast(NULL,&ctl->radio,iface) : -1;
  if(ctl->status_fd == -1){
    int const e = errno;
    if(ctl->fd != -1)
      close(ctl->fd);
    FREE(ctl);
    errno = e;
    return NULL;
  }
  int const n = 1 << 20; // a survey of a radiod with hundreds of channels
  (void)setsockopt(ctl->status_fd,SOL_SOCKET,SO_RCVBUF,&n,sizeof n);
  pthread_mutex_init(&ctl->mutex,NULL);
  start_survey(ctl,now_ns());
  int const r = pthread_create(&ctl->listener,NULL,listener,ctl);
  if(r != 0){
    close(ctl->fd);
    close(ctl->status_fd);
    pthread_mutex_destroy(&ctl->mutex);
    FREE(ctl);
    errno = r;
    return NULL;
  }
  return ctl;
}

void chanctl_destroy(struct chanctl *ctl){
  if(ctl == NULL)
    return;
  pthread_mutex_lock(&ctl->mutex);
  int64_t const now = now_ns();
  bool waiting = false;
  struct entry *next;
  for(struct entry *e = ctl->entries; e != NULL; e = next){
    next = e->next;
    if(e->state != CHANCTL_RELEASING)
      release(ctl,e->ssrc,now); // may forget it
  }
  for(struct entry const *e = ctl->entries; e != NULL; e = e->next)
    waiting |= e->armed != NOTHING;
  if(waiting)
    send_poll(ctl,0xffffffffu); // don't wait for their regular status
  while(waiting && now_ns() - now < Last_wait){
    // The listener sends the releases as the answers come
    pthread_mutex_unlock(&ctl->mutex);
    usleep(10000);
    pthread_mutex_lock(&ctl->mutex);
    waiting = false;
    for(struct entry const *e = ctl->entries; e != NULL; e = e->next)
      waiting |= e->armed != NOTHING;
  }
  while(ctl->entries != NULL)
    remove_entry(ctl,ctl->entries);
  ctl->stop = true;
  pthread_mutex_unlock(&ctl->mutex);
  pthread_join(ctl->listener,NULL);
  while(ctl->seen != NULL){
    struct seen *s = ctl->seen;
    ctl->seen = s->next;
    FREE(s);
  }
  close(ctl->fd);
  close(ctl->status_fd);
  pthread_mutex_destroy(&ctl->mutex);
  FREE(ctl);
}

bool chanctl_ready(struct chanctl *ctl){
  if(ctl == NULL)
    return false;
  pthread_mutex_lock(&ctl->mutex);
  bool const r = ctl->learned;
  pthread_mutex_unlock(&ctl->mutex);
  return r;
}

void chanctl_observe(struct chanctl *ctl,struct frontend const *frontend,chan_t const *chan){
  if(ctl == NULL || frontend == NULL || chan == NULL)
    return;
  pthread_mutex_lock(&ctl->mutex);
  observe(ctl,frontend,chan,now_ns());
  pthread_mutex_unlock(&ctl->mutex);
}

int chanctl_request(struct chanctl *ctl,uint32_t ssrc,double frequency,struct chanctl_format const *format,double lifetime){
  return ask(ctl,ssrc,frequency,format,lifetime,false);
}

int chanctl_keep(struct chanctl *ctl,uint32_t ssrc,double frequency,struct chanctl_format const *format,double lifetime){
  return ask(ctl,ssrc,frequency,format,lifetime,true);
}

static int ask(struct chanctl *ctl,uint32_t ssrc,double frequency,struct chanctl_format const *format,double lifetime,bool keep){
  if(ctl == NULL || format == NULL || ssrc == 0 || ssrc == 0xffffffffu
     || !isfinite(frequency) || frequency <= 0 || !isfinite(lifetime) || lifetime <= 0
     || format->samprate <= 0 || (format->channels != 1 && format->channels != 2)
     || (format->data.ss_family != AF_INET && format->data.ss_family != AF_INET6)){
    errno = EINVAL;
    return -1;
  }
  pthread_mutex_lock(&ctl->mutex);
  int const r = request(ctl,ssrc,frequency,format,lifetime,keep,now_ns());
  int const e = errno;
  pthread_mutex_unlock(&ctl->mutex);
  errno = e;
  return r;
}

int chanctl_refresh(struct chanctl *ctl,uint32_t ssrc){
  if(ctl == NULL){
    errno = EINVAL;
    return -1;
  }
  int r = -1;
  int err = ENOENT;
  pthread_mutex_lock(&ctl->mutex);
  int64_t const now = now_ns();
  maintain(ctl,now);
  struct entry * const e = find_entry(ctl,ssrc);
  if(e != NULL && e->state != CHANCTL_RELEASING){
    e->last_wanted = now;
    r = keep_alive(ctl,e,now);
    err = errno == EEXIST ? ENOENT : errno; // someone else has the SSRC now: ours is gone
  }
  pthread_mutex_unlock(&ctl->mutex);
  errno = err;
  return r;
}

int chanctl_release(struct chanctl *ctl,uint32_t ssrc){
  if(ctl == NULL){
    errno = EINVAL;
    return -1;
  }
  pthread_mutex_lock(&ctl->mutex);
  int64_t const now = now_ns();
  maintain(ctl,now);
  struct entry const * const kept = find_entry(ctl,ssrc);
  int const r = kept != NULL && kept->kept ? 0 : release(ctl,ssrc,now);
  int const e = errno;
  pthread_mutex_unlock(&ctl->mutex);
  errno = e;
  return r;
}

bool chanctl_ours(struct chanctl *ctl,uint32_t ssrc){
  if(ctl == NULL)
    return false;
  pthread_mutex_lock(&ctl->mutex);
  struct entry const * const e = find_entry(ctl,ssrc);
  bool const r = e != NULL && e->kind == OWN && !e->kept;
  pthread_mutex_unlock(&ctl->mutex);
  return r;
}

enum chanctl_state chanctl_state(struct chanctl *ctl,uint32_t ssrc,uint32_t *tag,double *pending){
  if(tag != NULL)
    *tag = 0;
  if(pending != NULL)
    *pending = 0;
  if(ctl == NULL)
    return CHANCTL_NONE;
  enum chanctl_state r = CHANCTL_NONE;
  pthread_mutex_lock(&ctl->mutex);
  int64_t const now = now_ns();
  maintain(ctl,now);
  struct entry const * const e = find_entry(ctl,ssrc);
  if(e != NULL){
    if(tag != NULL)
      *tag = e->tag;
    if(pending != NULL && e->state == CHANCTL_PENDING)
      *pending = (now - e->first_request) * 1e-9;
    r = e->state;
  }
  pthread_mutex_unlock(&ctl->mutex);
  return r;
}

uint32_t chanctl_ssrc(struct chanctl *ctl,double frequency,struct chanctl_format const *format){
  if(ctl == NULL || !isfinite(frequency) || frequency <= 0){
    errno = EINVAL;
    return 0;
  }
  uint32_t r = 0;
  int err = EAGAIN; // radiod's channels aren't known yet
  pthread_mutex_lock(&ctl->mutex);
  int64_t const now = now_ns();
  // One already asked for, whatever its form (a request may change it), or shared or kept in this one
  for(struct entry const *e = ctl->entries; e != NULL && r == 0; e = e->next)
    if(fabs(e->frequency - frequency) < 0.5
       && (format == NULL || (e->kind == OWN && !e->kept && address_match(&e->format.data,&format->data) == 1)
	   || same_form(frequency,format,e->frequency,&e->format)))
      r = e->ssrc;
  if(r == 0 && ctl->learned){
    err = EEXIST;
    // radio.c: ssrc = frequency in kHz, rounded, incremented past collisions up to 100 times
    uint32_t ssrc = (uint32_t)lrint(frequency / 1000.0);
    // The channel wanted may be there under another number: radiod steps past collisions too
    for(int i=0; i < 100 && r == 0 && format != NULL; i++){
      struct seen const * const s = find_seen(ctl,ssrc + i);
      if(s != NULL && alive(s,now) && s->have_format && same_form(frequency,format,s->frequency,&s->format)
	 && find_entry(ctl,ssrc + i) == NULL)
	r = ssrc + i;
    }
    for(int i=0; i < 100 && r == 0; i++,ssrc++){
      if(ssrc == 0 || ssrc == 0xffffffffu || find_entry(ctl,ssrc) != NULL)
	continue;
      struct seen const * const s = find_seen(ctl,ssrc);
      if(s == NULL || !alive(s,now))
	r = ssrc; // free
      else if(format == NULL && fabs(s->frequency - frequency) < 0.5)
	r = ssrc; // already there
    }
  }
  pthread_mutex_unlock(&ctl->mutex);
  if(r == 0)
    errno = err;
  return r;
}

uint32_t chanctl_carried(struct chanctl *ctl,double frequency,struct sockaddr_storage const *data){
  if(ctl == NULL || data == NULL)
    return 0;
  uint32_t r = 0;
  pthread_mutex_lock(&ctl->mutex);
  int64_t const now = now_ns();
  for(struct seen const *s = ctl->learned ? ctl->seen : NULL; s != NULL; s = s->next){
    if(fabs(s->frequency - frequency) >= 0.5 || !alive(s,now) || !s->have_format || s->format.demod_type != LINEAR_DEMOD
       || s->format.channels != 2 || address_match(&s->format.data,data) != 1 || getportnumber(&s->format.data) != getportnumber(data))
      continue;
    struct entry const * const e = find_entry(ctl,s->ssrc);
    if((e == NULL || e->kind != OWN) && (r == 0 || s->ssrc < r))
      r = s->ssrc;
  }
  pthread_mutex_unlock(&ctl->mutex);
  return r;
}

// Under the handle's mutex from here on

static int request(struct chanctl *ctl,uint32_t ssrc,double frequency,struct chanctl_format const *format,double lifetime,bool keep,int64_t now){
  maintain(ctl,now);
  if(!covered(ctl,frequency,format)){
    errno = ERANGE;
    return -1;
  }
  struct entry *e = find_entry(ctl,ssrc);
  if(e == NULL){
    if(!ctl->learned){
      errno = EAGAIN; // it may be someone else's
      return -1;
    }
    struct seen const *s = find_seen(ctl,ssrc);
    if(s != NULL && !alive(s,now))
      s = NULL;
    if(s != NULL && !(s->have_format && same_form(frequency,format,s->frequency,&s->format))){
      errno = EEXIST;
      return -1;
    }
    if(s != NULL && !surely_alive(s,now)){
      // Someone else's in our form, perhaps about to go
      if(!ctl->surveying)
	start_survey(ctl,now);
      errno = EAGAIN;
      return -1;
    }
    e = calloc(1,sizeof *e);
    if(e == NULL)
      return -1;
    e->ssrc = ssrc;
    e->frequency = frequency;
    e->format = *format;
    e->lifetime = lifetime;
    e->kept = keep;
    e->last_wanted = now;
    e->next = ctl->entries;
    ctl->entries = e;
    if(s != NULL){
      // Already there in the form we want: use it rather than fight over it
      e->kind = (s->lifetime == 0) ? STATIC : SHARED;
      e->state = CHANCTL_UP;
      e->last_send = now; // nothing sent, but don't poll it right away
      return 0;
    }
    ask_again(e,now,0);
    return claim(ctl,e,now);
  }
  e->last_wanted = now;
  bool const changed = !same_form(frequency,format,e->frequency,&e->format);
  if(e->kind != OWN || (e->kept && !keep)){
    if(changed){
      // Wants something else now; it isn't ours to change
      errno = EEXIST;
      return -1;
    }
    e->kept |= keep;
    return keep_alive(ctl,e,now);
  }
  e->kept |= keep;
  e->lifetime = lifetime;
  if(changed || e->state == CHANCTL_RELEASING){
    e->frequency = frequency;
    e->format = *format;
    e->pt_fixes = 0;
    if(e->state == CHANCTL_RELEASING && e->armed == RELEASE && !changed){
      e->armed = NOTHING; // not released yet: go on with it
      e->state = CHANCTL_UP;
      return keep_alive(ctl,e,now);
    }
    if(e->state == CHANCTL_RELEASING && e->armed == NOTHING)
      ask_again(e,now,0); // gone, or as good as: a new one
    else if(!e->unsent){
      // There, in the form it had
      int64_t const confirmed = e->confirmed;
      ask_again(e,now,0);
      e->unsent = false;
      e->confirmed = confirmed;
      return send_or_arm(ctl,e,FULL,now);
    }
  }
  return keep_alive(ctl,e,now);
}

static int release(struct chanctl *ctl,uint32_t ssrc,int64_t now){
  struct entry * const e = find_entry(ctl,ssrc);
  if(e == NULL){
    errno = ENOENT;
    return -1;
  }
  if(e->state == CHANCTL_RELEASING)
    return 0;
  // Not ours to kill: it lives or expires as its owner decides. Or ours, but not there as far as we know:
  // a release would hit whatever is there now, or if nothing is, make radiod create a channel from
  // its template to delete it again. If it is there after all it runs out by itself
  if(e->kind != OWN || e->unsent){
    remove_entry(ctl,e);
    return 0;
  }
  e->state = CHANCTL_RELEASING;
  e->released = now;
  e->release_tries = 0;
  return send_or_arm(ctl,e,RELEASE,now);
}

// Send a command to a channel of ours if it has just been seen to be there, or when it is next
static int send_or_arm(struct chanctl *ctl,struct entry *e,enum command what,int64_t now){
  if(e->confirmed != 0 && now - e->confirmed <= Just_now){
    if(what == RELEASE)
      e->release_tries++;
    // A release is sent even inside Min_gap: radiod queues two commands per channel
    return send_command(ctl,e,what,now);
  }
  if(e->armed == NOTHING)
    e->armed_at = now;
  e->armed = what;
  return 0;
}

// Armed commands whose channel isn't heard from
static void arm_tick(struct chanctl *ctl,int64_t now){
  bool poll = false;
  for(struct entry *e = ctl->entries; e != NULL; e = e->next){
    if(e->armed == NOTHING || now - e->armed_at < fresh_limit(ctl,e))
      continue;
    if(e->armed == RELEASE){
      // Ask once. If it doesn't answer it isn't there, or runs out by itself
      poll |= e->release_tries++ == 0;
      continue;
    }
    // Find it, or make it one to ask for
    uint64_t const wait = ctl->surveying ? ctl->survey : start_survey(ctl,now);
    if(e->armed == FULL)
      ask_again(e,now,wait);
    else
      e->armed_at = now; // its answer to the survey will do
  }
  if(poll)
    send_poll(ctl,0xffffffffu);
}

// The handle's own thread: radiod's status group, and the surveys
static void *listener(void *arg){
  struct chanctl * const ctl = arg;
  pthread_setname("chanctl");
  struct frontend *frontend = calloc(1,sizeof *frontend);
  chan_t *chan = calloc(1,sizeof *chan);
  uint8_t *buffer = malloc(PKTSIZE);
  if(frontend == NULL || chan == NULL || buffer == NULL)
    abort();
  struct pollfd pfd = { .fd = ctl->status_fd, .events = POLLIN };
  for(;;){
    int const n = poll(&pfd,1,50);
    ssize_t const length = n > 0 ? recv(ctl->status_fd,buffer,PKTSIZE,MSG_DONTWAIT) : 0;
    bool const status = length >= 3 && buffer[0] == STATUS; // the commands go there too
    if(status){
      // Nothing carried over from the channel before: a status leaves out what doesn't apply
      memset(frontend,0,sizeof *frontend);
      memset(chan,0,sizeof *chan);
      decode_radio_status(frontend,chan,buffer + 1,(int)length - 1);
    }
    pthread_mutex_lock(&ctl->mutex);
    bool const stop = ctl->stop;
    if(!stop){
      int64_t const now = now_ns();
      if(status)
	observe(ctl,frontend,chan,now);
      survey_tick(ctl,now);
      arm_tick(ctl,now);
    }
    pthread_mutex_unlock(&ctl->mutex);
    if(stop)
      break;
  }
  FREE(buffer);
  FREE(chan);
  FREE(frontend);
  return NULL;
}

// Find out what channels radiod has now. Starts over if that is being done: what is heard from now on counts
// Returns the survey's number, for an entry to wait for
static uint64_t start_survey(struct chanctl *ctl,int64_t now){
  ctl->surveying = true;
  ctl->answered = false;
  ctl->round = 1;
  ctl->survey_start = ctl->survey_news = ctl->survey_poll = now;
  ctl->survey_retry = Survey_retry;
  send_poll(ctl,0xffffffffu);
  send_poll(ctl,0);
  return ++ctl->survey;
}

static void survey_tick(struct chanctl *ctl,int64_t now){
  if(!ctl->surveying){
    if(now - ctl->survey_end >= Survey_every)
      start_survey(ctl,now);
    return;
  }
  if(!ctl->answered){
    if(!ctl->silent && now - ctl->survey_start >= Survey_silent){
      ctl->silent = true;
      fprintf(stderr,"radiod does not answer on its status group %s: asking it for no channels until it does\n",
	      formatsock(&ctl->radio,false));
    }
    if(ctl->learned && now - ctl->survey_start >= Survey_lost)
      ctl->learned = false; // what comes back may have other channels
    if(now - ctl->survey_poll >= ctl->survey_retry){
      ctl->survey_poll = ctl->survey_news = now;
      ctl->survey_retry = 2 * ctl->survey_retry > Survey_max_retry ? Survey_max_retry : 2 * ctl->survey_retry;
      send_poll(ctl,0xffffffffu);
      send_poll(ctl,0);
    }
    return;
  }
  int64_t const quiet = 15e9 * ctl->blocktime > Survey_quiet ? (int64_t)(15e9 * ctl->blocktime) : Survey_quiet;
  if(now - ctl->survey_news < quiet || now - ctl->survey_poll < quiet)
    return;
  if(ctl->round < Survey_rounds){
    ctl->round++;
    ctl->survey_poll = ctl->survey_news = now;
    send_poll(ctl,0xffffffffu);
    send_poll(ctl,0);
    return;
  }
  // Over: what has not been heard from is gone
  for(struct seen **pp = &ctl->seen; *pp != NULL;){
    struct seen *s = *pp;
    if(s->when < ctl->survey_start){
      *pp = s->next;
      FREE(s);
    } else
      pp = &s->next;
  }
  if(ctl->silent)
    fprintf(stderr,"radiod answers on its status group %s\n",formatsock(&ctl->radio,false));
  ctl->silent = false;
  ctl->surveying = false;
  ctl->learned = true;
  ctl->survey_done = ctl->survey;
  ctl->survey_end = now;
  for(struct entry *e = ctl->entries; e != NULL; e = e->next){
    if(e->state == CHANCTL_RELEASING || e->unsent)
      continue;
    if(e->kind == OWN){
      if(e->confirmed < ctl->survey_start && e->last_send < ctl->survey_start)
	ask_again(e,now,0); // not there, or not in our form
    } else if(find_seen(ctl,e->ssrc) == NULL){
      e->kind = OWN; // its owner has let it go
      ask_again(e,now,0);
    }
  }
}

// radiod counts its input samples from its start, and every channel's status has the count: one that has
// gone back is a radiod started again. None of the channels we knew are there, or if they
// are, they are not the ones we knew
static void note_samples(struct chanctl *ctl,struct frontend const *frontend,chan_t const *chan,int64_t now){
  if(frontend->samples <= 0 || frontend->samprate <= 0 || chan->demod_type == SPECT_DEMOD || chan->demod_type == SPECT2_DEMOD)
    return; // a channel that hasn't run yet, or a spectrum, whose count is that of the start of a long FFT
  if((int64_t)frontend->samples < ctl->samples - (int64_t)frontend->samprate){
    while(ctl->seen != NULL){
      struct seen *s = ctl->seen;
      ctl->seen = s->next;
      FREE(s);
    }
    ctl->learned = false;
    ctl->samples = 0;
    uint64_t const wait = start_survey(ctl,now);
    struct entry *next;
    for(struct entry *e = ctl->entries; e != NULL; e = next){
      next = e->next;
      if(e->state == CHANCTL_RELEASING)
	remove_entry(ctl,e);
      else {
	e->kind = OWN; // to be asked for, if the SSRC is free then
	ask_again(e,now,wait);
      }
    }
  }
  if((int64_t)frontend->samples > ctl->samples)
    ctl->samples = (int64_t)frontend->samples;
}

static void observe(struct chanctl *ctl,struct frontend const *frontend,chan_t const *chan,int64_t now){
  // Every status packet carries its radiod's command group (radio_status.c, STATUS_DEST_SOCKET);
  // ignore other radiods sharing the data group
  if(address_match(&frontend->metadata_dest_socket,&ctl->radio) != 1
     || getportnumber(&frontend->metadata_dest_socket) != getportnumber(&ctl->radio))
    return;
  ctl->heard = now;
  if(frontend->samprate > 0 && frontend->L > 0)
    ctl->blocktime = (double)frontend->L / frontend->samprate; // as radio.c sets Blocktime
  if(frontend->max_IF > frontend->min_IF && frontend->frequency > 0){
    ctl->fe_known = true;
    ctl->fe_frequency = frontend->frequency;
    ctl->fe_min_IF = frontend->min_IF;
    ctl->fe_max_IF = frontend->max_IF;
  }
  uint32_t const ssrc = chan->output.rtp.ssrc;
  if(ssrc == 0 || ssrc == 0xffffffffu){
    if(ctl->surveying)
      ctl->answered = true;
    return; // front end only
  }
  note_samples(ctl,frontend,chan,now);

  struct seen *s = find_seen(ctl,ssrc);
  if(s == NULL){
    s = calloc(1,sizeof *s);
    if(s == NULL)
      return;
    s->ssrc = ssrc;
    s->next = ctl->seen;
    ctl->seen = s;
  }
  if(ctl->surveying && s->when < ctl->survey_poll)
    ctl->survey_news = now;
  s->frequency = chan->tune.freq;
  s->have_format = (chanctl_format(&s->format,frontend,chan) == 0);
  s->lifetime = chan->lifetime * ctl->blocktime;
  s->tag = (uint32_t)chan->status.tag;
  s->when = now;
  // A channel on its way out has no demodulator any more
  bool const ending = (int)chan->demod_type < 0 || chan->demod_type >= N_DEMOD;
  s->gone = ending;
  struct entry * const e = find_entry(ctl,ssrc);
  if(e != NULL)
    observe_entry(ctl,e,s,chan,now);
}

// What a status of an entry's SSRC says of the entry
static void observe_entry(struct chanctl *ctl,struct entry *e,struct seen *s,chan_t const *chan,int64_t now){
  bool const same = s->have_format && same_form(e->frequency,&e->format,s->frequency,&s->format);
  bool const ending = (int)chan->demod_type < 0 || chan->demod_type >= N_DEMOD;
  bool const permanent = !ending && chan->lifetime <= 0;
  bool const our_command = our_tag(e,s->tag);
  // Not as we made it, nor by our doing: on another frequency or group
  bool const theirs = !our_command && (!s->have_format || fabs(e->frequency - s->frequency) >= 0.5
				       || address_match(&e->format.data,&s->format.data) != 1);

  // A new channel may send a status before it has taken the command that made it: the template's,
  // with no frequency and no tag. It says nothing of whose it is
  if(s->tag == 0 && s->frequency == 0)
    return;
  if(e->state == CHANCTL_RELEASING){
    if(!ending && (theirs || permanent)){
      remove_entry(ctl,e); // ours has gone, and someone else has its SSRC
      return;
    }
    // Still running, and not yet told, or the last command it took was ours but not the release
    if(!ending && chan->lifetime > 1
       && (e->armed == RELEASE || (our_command && s->tag != e->tag && e->release_tries < Release_tries && now - e->last_send >= Release_retry))){
      e->release_tries++;
      send_command(ctl,e,RELEASE,now);
    } else if(ending)
      e->armed = NOTHING;
    s->gone = e->armed == NOTHING; // or as good as
    return;
  }
  if(ending){
    if(!e->unsent){
      e->kind = OWN;
      ask_again(e,now,0);
    }
    return;
  }
  if(e->unsent)
    return; // not one we asked for: claim() decides
  if(e->kind != OWN){
    if(!same)
      remove_entry(ctl,e); // its owner has changed it: no use to us now
    else
      e->kind = permanent ? STATIC : SHARED;
    return;
  }
  if(!permanent && !theirs && e->armed != NOTHING){
    e->confirmed = now;
    send_command(ctl,e,e->armed,now);
    return;
  }
  if(permanent){
    // We always give ours a lifetime. Someone's configured channel, or one of ours that somebody has made
    // permanent: theirs either way
    if(same){
      e->kind = STATIC;
      e->state = CHANCTL_UP;
    } else
      remove_entry(ctl,e);
    return;
  }
  if(!same){
    // Changed, by whom? One of our own keepalives makes a channel from the template if ours has gone;
    // that is ours to put right. On another frequency or group by another's command, it's theirs now
    if(theirs){
      remove_entry(ctl,e);
      return;
    }
    // (Not while a later command of ours is still on its way to it, as between the two encoding changes below)
    if(e->state == CHANCTL_UP && !(our_command && s->tag != e->tag && now - e->last_send < First_retry)){
      ask_again(e,now,0);
      e->unsent = false; // the channel there is ours: asked for by keep_alive()
      e->last_send = 0;
    }
    return;
  }
  e->confirmed = now;
  if(e->state != CHANCTL_PENDING)
    return;
  if(e->format.pt > 0 && chan->output.rtp.type != e->format.pt && e->pt_fixes < 2){
    // radiod skips the payload type update when a command also restarts the demodulator, as a new
    // channel's first command does when its sample rate differs from radiod's template
    // (radio_status.c decode_radio_commands() returns before it), so the stream keeps the template's type.
    // Two encoding changes, one per command, make it recompute it
    // Our last command has been executed if its tag is echoed, so the queue has room for two
    if(s->tag == e->tag || now - e->last_send >= Min_gap){
      send_command(ctl,e,OTHER_ENCODING,now);
      send_command(ctl,e,ENCODING,now);
      e->pt_fixes++;
    }
    return;
  }
  e->state = CHANCTL_UP;
  e->first_request = 0;
}

static int64_t now_ns(void){
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC,&ts);
  return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static struct entry *find_entry(struct chanctl *ctl,uint32_t ssrc){
  for(struct entry *e = ctl->entries; e != NULL; e = e->next)
    if(e->ssrc == ssrc)
      return e;
  return NULL;
}

static struct seen *find_seen(struct chanctl *ctl,uint32_t ssrc){
  for(struct seen *s = ctl->seen; s != NULL; s = s->next)
    if(s->ssrc == ssrc)
      return s;
  return NULL;
}

// There, as far as we know: a permanent channel until a survey misses it, another until its lifetime has
// surely run out. Every refresh of it is seen
static bool alive(struct seen const *s,int64_t now){
  if(s->gone)
    return false;
  return s->lifetime <= 0 || now - s->when < (int64_t)(s->lifetime * 1e9) + Expiry_margin;
}

// And sure to be for a while yet: not half its lifetime ago
static bool surely_alive(struct seen const *s,int64_t now){
  return !s->gone && (s->lifetime <= 0 || now - s->when < (int64_t)(0.5 * s->lifetime * 1e9));
}

static bool our_tag(struct entry const *e,uint32_t tag){
  for(int i=0; i < NTAGS; i++)
    if(e->tags[i] != 0 && e->tags[i] == tag)
      return true;
  return false;
}

// A channel of ours not heard from for this long may be gone
static int64_t fresh_limit(struct chanctl const *ctl,struct entry const *e){
  int64_t limit = (int64_t)(3e9 * e->format.status_interval * ctl->blocktime);
  if(limit < Fresh)
    limit = Fresh;
  int64_t const most = (int64_t)(e->lifetime * 1e9 / 4); // a keepalive has to be in time
  return limit < most ? limit : most;
}

static void remove_entry(struct chanctl *ctl,struct entry *e){
  for(struct entry **pp = &ctl->entries; *pp != NULL; pp = &(*pp)->next){
    if(*pp == e){
      *pp = e->next;
      FREE(e);
      return;
    }
  }
}

// Forget released channels, and ones nobody has asked for since radiod would have let them go
static void maintain(struct chanctl *ctl,int64_t now){
  struct entry *next;
  for(struct entry *e = ctl->entries; e != NULL; e = next){
    next = e->next;
    if(e->state == CHANCTL_RELEASING){
      if(now - e->released > Release_hold)
	remove_entry(ctl,e);
      continue;
    }
    if(e->kind == STATIC)
      continue;
    if(e->lifetime > 0 && now - e->last_wanted > (int64_t)(e->lifetime * 1e9) && now - e->last_send > (int64_t)(e->lifetime * 1e9))
      remove_entry(ctl,e);
  }
}

static bool same_form(double f1,struct chanctl_format const *a,double f2,struct chanctl_format const *b){
  if(fabs(f1 - f2) >= 0.5)
    return false;
  if(a->demod_type != b->demod_type || a->samprate != b->samprate || a->channels != b->channels || a->encoding != b->encoding)
    return false;
  if(fabsf(a->low - b->low) >= 1 || fabsf(a->high - b->high) >= 1)
    return false;
  // The whole destination: address_match() compares addresses only, and a channel sending to
  // another port of the same group is not one the caller would hear
  if(address_match(&a->data,&b->data) != 1 || getportnumber(&a->data) != getportnumber(&b->data))
    return false;
  if(a->demod_type == LINEAR_DEMOD){
    if(a->agc != b->agc || a->pll != b->pll || a->envelope != b->envelope || a->isb != b->isb)
      return false;
    if(!a->agc && fabsf(a->gain - b->gain) >= 0.1f)
      return false;
  }
  return true;
}

// Would radiod have to retune the front end for this? (radio.c set_freq())
static bool covered(struct chanctl const *ctl,double frequency,struct chanctl_format const *format){
  if(!ctl->fe_known)
    return true;
  double const new_if = frequency - ctl->fe_frequency;
  return !(new_if > ctl->fe_max_IF - format->high || new_if < ctl->fe_min_IF - format->low);
}

// Seconds to radiod's LIFETIME, which counts blocks (radio.c downconvert())
static int frames(struct chanctl const *ctl,double seconds){
  if(seconds <= 0)
    return 0;
  long const n = lrint(seconds / ctl->blocktime);
  return n < 2 ? 2 : (n > INT32_MAX ? INT32_MAX : (int)n); // 1 would release it
}

static int64_t refresh_interval(struct entry const *e){
  // A third of the lifetime, spread +/-10% by the last tag so clients don't fall into step (docs/ka9q-api.md)
  int64_t r = (int64_t)(e->lifetime * 1e9 / 3 * (0.9 + 0.2 * (e->tag & 0xffff) / 65535.0));
  if(r < 2 * Min_gap)
    r = 2 * Min_gap;
  return r;
}

// To be asked for in full, by claim(), when the survey 'wait' is over
static void ask_again(struct entry *e,int64_t now,uint64_t wait){
  e->state = CHANCTL_PENDING;
  e->unsent = true;
  e->wait = wait;
  e->first_request = now;
  e->retry = First_retry;
  e->full_tries = 0;
  e->confirmed = 0;
  e->armed = NOTHING;
}

// Ask for a channel, if its SSRC is free. Someone else's channel there is used if it is as we want ours
static int claim(struct chanctl *ctl,struct entry *e,int64_t now){
  if(!ctl->learned || ctl->survey_done < e->wait)
    return 0; // not known yet: a later call does it
  struct seen const * const s = find_seen(ctl,e->ssrc);
  // One that took its last command from us is ours, whatever form it is in: a request whose answer was
  // lost, or a keepalive that found nothing and made a channel from the template
  if(s != NULL && alive(s,now) && !(our_tag(e,s->tag) && s->lifetime > 0)){
    if(!s->have_format || !same_form(e->frequency,&e->format,s->frequency,&s->format)){
      remove_entry(ctl,e);
      errno = EEXIST;
      return -1;
    }
    if(!surely_alive(s,now)){
      e->wait = start_survey(ctl,now);
      return 0;
    }
    e->kind = s->lifetime <= 0 ? STATIC : SHARED;
    e->state = CHANCTL_UP;
    e->unsent = false;
    e->first_request = 0;
    e->last_send = now;
    return 0;
  }
  if(now - ctl->heard > Quiet_radio){
    e->wait = start_survey(ctl,now); // is it still the radiod we knew?
    return 0;
  }
  e->unsent = false;
  e->full_tries = 1;
  e->pt_fixes = 0;
  return send_command(ctl,e,FULL,now);
}

// Rate-limited: resend an unanswered request, or refresh a live channel when due
static int keep_alive(struct chanctl *ctl,struct entry *e,int64_t now){
  if(e->kind == STATIC)
    return 0;
  if(now - e->last_send < Min_gap)
    return 0;
  if(e->state == CHANCTL_PENDING){
    if(e->unsent)
      return claim(ctl,e,now);
    if(e->armed != NOTHING)
      return 0; // at its next status
    if(now - e->last_send < e->retry)
      return 0;
    if(e->full_tries >= Full_tries){
      // Not taken, or not answered: see what is there now before asking again
      ask_again(e,now,start_survey(ctl,now));
      return 0;
    }
    e->full_tries++;
    e->retry *= 2;
    return send_command(ctl,e,FULL,now);
  }
  if(ctl->survey_done < e->wait)
    return 0; // being looked for (below)
  if(e->kind == SHARED){
    // Someone else's channel lives by its own lifetime, as its status shows it, not by the one the
    // caller asked for: polled every third of what was left at its last status, and checked against
    // that before anything else. Poll only while it's surely still there: a command to a missing SSRC
    // creates a channel from radiod's template (radio_status.c). If it may be gone a survey says so, and
    // makes it ours to ask for (survey_tick())
    struct seen const * const s = find_seen(ctl,e->ssrc);
    if(s == NULL || !surely_alive(s,now)){
      e->wait = start_survey(ctl,now);
      return 0;
    }
    int64_t interval = (int64_t)(s->lifetime * 1e9 / 3);
    if(interval < 2 * Min_gap)
      interval = 2 * Min_gap;
    if(now - e->last_send < interval)
      return 0;
    return send_command(ctl,e,POLL,now);
  }
  if(now - e->last_send < refresh_interval(e))
    return 0;
  return send_or_arm(ctl,e,KEEPALIVE,now);
}

// The order matters: radiod applies fields in packet order (radio_status.c decode_radio_commands())
static int send_command(struct chanctl *ctl,struct entry *e,enum command what,int64_t now){
  uint8_t buffer[PKTSIZE];
  uint8_t *bp = buffer;
  *bp++ = CMD;
  uint32_t tag;
  do {
    tag = arc4random();
  } while(tag == 0);
  encode_int32(&bp,COMMAND_TAG,tag);
  encode_int32(&bp,OUTPUT_SSRC,e->ssrc);
  struct chanctl_format const * const f = &e->format;
  switch(what){
  case FULL:
    encode_int(&bp,DEMOD_TYPE,f->demod_type);
    encode_int(&bp,OUTPUT_SAMPRATE,f->samprate); // before the edges, which are clipped to it
    encode_int(&bp,OUTPUT_CHANNELS,f->channels);
    encode_int(&bp,OUTPUT_ENCODING,f->encoding); // after the sample rate, which opus checks
    if(f->kaiser_beta > 0)
      encode_float(&bp,KAISER_BETA,f->kaiser_beta);
    // An edge beyond the other current edge is ignored, so low, high, low reaches any pair from any start
    encode_float(&bp,LOW_EDGE,f->low);
    encode_float(&bp,HIGH_EDGE,f->high);
    encode_float(&bp,LOW_EDGE,f->low);
    encode_int(&bp,FILTER2,f->filter2);
    encode_double(&bp,SHIFT_FREQUENCY,f->shift); // before the frequency: a shift change retunes relative to it
    encode_double(&bp,RADIO_FREQUENCY,e->frequency);
    if(f->demod_type == LINEAR_DEMOD){
      encode_bool(&bp,PLL_ENABLE,f->pll);
      if(f->pll){
	encode_bool(&bp,PLL_SQUARE,f->pll_square);
	encode_float(&bp,PLL_BW,f->pll_bw);
      }
      encode_bool(&bp,ENVELOPE,f->envelope);
      encode_bool(&bp,INDEPENDENT_SIDEBAND,f->isb);
      if(f->agc){
	encode_bool(&bp,AGC_ENABLE,true);
	encode_float(&bp,HEADROOM,f->headroom);
	encode_float(&bp,AGC_HANGTIME,f->hangtime);
	encode_float(&bp,AGC_THRESHOLD,f->threshold);
	encode_float(&bp,AGC_RECOVERY_RATE,f->recovery_rate);
      } else {
	encode_float(&bp,GAIN,f->gain); // also turns AGC off
	encode_bool(&bp,AGC_ENABLE,false);
      }
    } else if(f->demod_type == FM_DEMOD){
      encode_bool(&bp,THRESH_EXTEND,f->threshold_extend);
    }
    if(f->demod_type != SPECT_DEMOD && f->demod_type != SPECT2_DEMOD){
      encode_bool(&bp,SNR_SQUELCH,f->snr_squelch);
      if(isfinite(f->squelch_open) && isfinite(f->squelch_close)){
	encode_float(&bp,SQUELCH_OPEN,f->squelch_open);
	encode_float(&bp,SQUELCH_CLOSE,f->squelch_close);
      }
    }
    encode_int(&bp,MAXDELAY,f->maxdelay);
    encode_int(&bp,STATUS_INTERVAL,f->status_interval);
    encode_socket(&bp,OUTPUT_DATA_DEST_SOCKET,&f->data);
    encode_int(&bp,LIFETIME,frames(ctl,e->lifetime));
    break;
  case KEEPALIVE:
    // Any command reloads the lifetime; this one also sets it, so a channel that was lost and is recreated
    // from radiod's template by it doesn't live forever
    encode_int(&bp,LIFETIME,frames(ctl,e->lifetime));
    break;
  case POLL:
    break; // SSRC and tag only: reloads the owner's lifetime without changing it
  case RELEASE:
    encode_int(&bp,LIFETIME,1); // gone at the next block
    break;
  case OTHER_ENCODING:
    encode_int(&bp,OUTPUT_ENCODING,f->encoding == S16BE ? S16LE : S16BE);
    break;
  case ENCODING:
    encode_int(&bp,OUTPUT_ENCODING,f->encoding);
    break;
  case NOTHING:
    return 0;
  }
  e->armed = NOTHING;
  encode_eol(&bp);
  e->last_send = now; // even if it fails, so a dead network isn't hammered
  memmove(&e->tags[1],&e->tags[0],(NTAGS - 1) * sizeof e->tags[0]);
  e->tag = e->tags[0] = tag;
  return send_packet(ctl,buffer,bp - buffer) == 0 ? 1 : -1;
}

// SSRC 0xffffffff: every channel answers. 0: radiod does, with its front end's status. Neither makes or changes one
static int send_poll(struct chanctl *ctl,uint32_t ssrc){
  uint8_t buffer[64];
  uint8_t *bp = buffer;
  *bp++ = CMD;
  encode_int32(&bp,COMMAND_TAG,arc4random());
  encode_int32(&bp,OUTPUT_SSRC,ssrc);
  encode_eol(&bp);
  return send_packet(ctl,buffer,bp - buffer);
}

static int send_packet(struct chanctl *ctl,uint8_t const *buffer,size_t len){
  socklen_t const slen = ctl->radio.ss_family == AF_INET ? sizeof(struct sockaddr_in) : sizeof(struct sockaddr_in6);
  return sendto(ctl->fd,buffer,len,0,(struct sockaddr *)&ctl->radio,slen) == (ssize_t)len ? 0 : -1;
}
