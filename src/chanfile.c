// The channels a decoder's configuration file lists: asked of radiod, kept alive and released
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sysexits.h>
#include <unistd.h>
#include <iniparser/iniparser.h>

#include "misc.h"
#include "multicast.h"
#include "rtp.h"
#include "client_status.h"
#include "config.h"
#include "defaults.h"
#include "iqinput.h"
#include "chanfile.h"

// Theory of operation
//
// The file is optional. Without one, or with one that names no radiod (a sites file), a decoder decodes the
// channels radiod sends to its input groups, those of radiod's own configuration, as always. With one it asks
// radiod for the channels listed, so radiod's configuration needs nothing for the decoder but
// "data =" and "ttl =" in its [global] section, without which radiod can't make a channel at all.
//
// The format is radiod's own: sections of key = value. [global] holds what is common to all the others:
//
//   [global]
//   radio = hf.local           radiod's status group, the "status =" of its own [global]
//   data = p25-iq.local        the group the channels are to go to; default: the one input group on the command line
//
//   [Fire dispatch]            any other section: channels, by the same key as in radiod's configuration
//   freq = "154m250 154m430"
//
// Either may set samprate, low, high, encoding and gain, with radiod's meanings; the defaults are the
// mode's (struct chanfile_form), those of the example radiod sections. A section may also set radio and
// data for itself. "request" says which of its frequencies to ask for: yes (the default), no, or a
// list of some of them, for a trunked site whose voice channels are listed too. The mode's own keys
// (a DMR or NXDN site's, a P25 channel's nac) are read by the daemon.
//
// Names. radiod makes a multicast address from a name nobody has registered by hashing it, and then registers
// it. The decoder may be started first, so it does the same with a name that doesn't resolve
// (group_address()) and gets the same address, rather than wait for ever.
//
// Asking. One thread looks at every channel a few times a second (run()). A frequency radiod carries to the same
// group already, from its own configuration or because another program asked for it, is used as it is,
// whatever its form, and nothing is sent to it (or polls, if it is in our form and would run out).
// Otherwise the channel is asked for through chanctl.c and asked for again as long as the program runs, which
// keeps it alive, asks afresh after radiod has restarted and moves to another SSRC if ours has been
// taken. It is "kept" there (chanctl_keep()): call following, which asks for channels on the
// same frequencies through the same handle, finds it as it would one from radiod's configuration, and
// neither counts nor releases it. A channel whose program dies goes away by itself Lifetime later.

static double const Lifetime = 20;        // s
static useconds_t const Tick = 200000;    // us between looks
static int const Slow = 25;               // ticks a channel may take to appear before that is worth a line
static double const Gain = 60;            // dB
#define MAX_RADIOS 8

char const *Chanfile_keys[] = { "radio", "data", "samprate", "low", "high", "encoding", "gain", "request", "freq", NULL };

struct listed {
  char *section;
  double frequency;
  struct chanctl_format format;
  int radio;
  uint32_t ssrc;          // 0: to be chosen
  bool carried;           // radiod has it without our asking
  bool up;
  int waited;             // ticks since it was asked for
  int said;               // the errno last complained of
};

struct chanfile {
  char const *file;
  struct {
    char *name;
    struct sockaddr_storage address;
    char iface[64];
    struct chanctl *ctl;
    struct chanctl_format format; // for the program's own requests
  } radios[MAX_RADIOS];
  int nradios;
  struct listed *channels;
  int nchannels;
  pthread_t thread;
  bool running;
  atomic_bool stop;
};

extern char const *App_path;
extern int Verbose;

bool chanfile_global(char const *section){
  return section != NULL && strcasecmp(section,"global") == 0;
}

// A group's address as radiod works it out: a literal one, a name that resolves, else a hash of the name
// The name may end in ,interface. 'status': radiod's status group, which it gives a .local if it has no domain
// A name that doesn't resolve can take ten seconds to say so, so the last ones looked up are remembered.
// Before any thread is started
static void group_address(struct sockaddr_storage *address,char const *name,int port,bool status,char *iface,size_t iface_len){
  char host[256];
  strlcpy(host,name,sizeof host);
  char *comma = strrchr(host,',');
  if(comma != NULL)
    *comma++ = '\0';
  strlcpy(iface,comma != NULL ? comma : "",iface_len);
  if(status && strchr(host,'.') == NULL && strchr(host,':') == NULL)
    strlcat(host,".local",sizeof host);
  memset(address,0,sizeof *address);
  struct sockaddr_in * const sin = (struct sockaddr_in *)address;
  struct sockaddr_in6 * const sin6 = (struct sockaddr_in6 *)address;
  if(inet_pton(AF_INET,host,&sin->sin_addr) == 1)
    sin->sin_family = AF_INET;
  else if(inet_pton(AF_INET6,host,&sin6->sin6_addr) == 1)
    sin6->sin6_family = AF_INET6;
  else {
    static struct {
      char host[256];
      struct sockaddr_storage address;
    } known[8];
    static int next;
    int i = 0;
    while(i < 8 && strcmp(known[i].host,host) != 0)
      i++;
    if(i == 8){
      i = next;
      next = (next + 1) % 8;
      if(resolve_mcast(host,address,(uint16_t)port,NULL,0,2) != 0){
	memset(address,0,sizeof *address);
	sin->sin_family = AF_INET;
	sin->sin_addr.s_addr = htonl(make_maddr(host));
      }
      strlcpy(known[i].host,host,sizeof known[i].host);
      known[i].address = *address;
    }
    *address = known[i].address;
  }
  setportnumber(address,(uint16_t)port);
#if defined(__APPLE__) || defined(__FreeBSD__)
  // as in chanctl_create(): joining a group needs it
  if(address->ss_family == AF_INET)
    sin->sin_len = sizeof *sin;
  else
    sin6->sin6_len = sizeof *sin6;
#endif
}

static void __attribute__((noreturn,format(printf,3,4))) bad(struct chanfile const *cf,char const *section,char const *fmt,...){
  va_list ap;
  va_start(ap,fmt);
  fprintf(stderr,"%s [%s]: ",cf->file,section);
  vfprintf(stderr,fmt,ap);
  fputc('\n',stderr);
  va_end(ap);
  exit(EX_CONFIG);
}

// A key of the section, else of [global]
static char const *setting(dictionary const *table,char const *section,char const *key){
  char const * const s = config_getstring(table,section,key,NULL);
  return s != NULL ? s : config_getstring(table,"global",key,NULL);
}

static double number(struct chanfile const *cf,char const *section,char const *key,char const *s){
  char *end = NULL;
  double const x = strtod(s,&end);
  if(end == s || *end != '\0' || !isfinite(x))
    bad(cf,section,"bad %s %s",key,s);
  return x;
}

// Hz, with radiod's k and m
static double hertz(struct chanfile const *cf,char const *section,char const *key,char const *s){
  bool const negative = *s == '-';
  double const x = parse_frequency(*s == '-' || *s == '+' ? s + 1 : s,false);
  if(!isfinite(x) || x < 0)
    bad(cf,section,"bad %s %s",key,s);
  return negative ? -x : x;
}

// The form of a section's channels, all but the destination: as radiod's [iq] preset with the AGC off
static void section_format(struct chanfile const *cf,dictionary const *table,char const *section,struct chanfile_form const *forms,struct chanctl_format *f){
  memset(f,0,sizeof *f);
  f->demod_type = LINEAR_DEMOD;
  f->channels = 2;
  f->status_interval = 25;                          // radiod's default: twice a second
  f->squelch_open = f->squelch_close = (float)NAN;  // not sent
  char const *s = setting(table,section,"samprate");
  double const rate = s != NULL ? hertz(cf,section,"samprate",s) : forms[0].samprate;
  if(rate < 1000 || rate > 1e6 || rate != floor(rate))
    bad(cf,section,"bad samprate %s",s);
  f->samprate = (int)rate;
  float edge = forms[0].edge < 0.47f * f->samprate ? forms[0].edge : 0.47f * f->samprate;
  for(int i=0; forms[i].samprate != 0; i++)
    if(forms[i].samprate == f->samprate)
      edge = forms[i].edge;
  s = setting(table,section,"low");
  f->low = s != NULL ? (float)hertz(cf,section,"low",s) : -edge;
  s = setting(table,section,"high");
  f->high = s != NULL ? (float)hertz(cf,section,"high",s) : edge;
  if(!(f->low < f->high))
    bad(cf,section,"low is not below high");
  s = setting(table,section,"encoding");
  f->encoding = s != NULL ? parse_encoding(s) : F32LE;
  if(iq_sample_size(f->encoding) == 0)
    bad(cf,section,"bad encoding %s: f32le, f32be, s16le or s16be",s);
  s = setting(table,section,"gain");
  f->gain = s != NULL ? (float)number(cf,section,"gain",s) : (float)Gain;
  int const pt = pt_from_info(f->samprate,f->channels,f->encoding);
  f->pt = pt > 0 ? pt : 0; // as radiod chooses it; 0: whatever its status says
}

static int find_radio(struct chanfile *cf,char const *section,char const *name){
  struct sockaddr_storage address;
  char iface[64];
  for(int i=0; i < cf->nradios; i++)
    if(strcasecmp(cf->radios[i].name,name) == 0)
      return i;
  group_address(&address,name,DEFAULT_STAT_PORT,true,iface,sizeof iface);
  for(int i=0; i < cf->nradios; i++)
    if(address_match(&cf->radios[i].address,&address) == 1)
      return i; // under another name
  if(cf->nradios == MAX_RADIOS)
    bad(cf,section,"too many radiods; max %d",MAX_RADIOS);
  int const n = cf->nradios++;
  cf->radios[n].name = strdup(name);
  cf->radios[n].address = address;
  strlcpy(cf->radios[n].iface,iface,sizeof cf->radios[n].iface);
  return n;
}

// Listen to a group. One the command line names too is not listened to twice, and by its address, since nobody
// may have registered its name
static void add_input(char const *name,struct sockaddr_storage const *address,char const *iface){
  char text[INET6_ADDRSTRLEN + 80];
  formataddr(text,INET6_ADDRSTRLEN,address);
  if(iface[0] != '\0'){
    strlcat(text,",",sizeof text);
    strlcat(text,iface,sizeof text);
  }
  for(int i=0; i < Iq_input.ninputs; i++){
    if(strcmp(Iq_input.input[i],text) == 0)
      return;
    if(strcasecmp(Iq_input.input[i],name) == 0){
      Iq_input.input[i] = strdup(text);
      return;
    }
  }
  if(iq_add_input(strdup(text)) != 0)
    exit(EX_CONFIG);
}

// Is this frequency one of a list, or is the list "yes"?
static bool requested(struct chanfile const *cf,char const *section,char const *list,double frequency){
  if(list == NULL || strcasecmp(list,"yes") == 0 || strcasecmp(list,"true") == 0)
    return true;
  if(strcasecmp(list,"no") == 0 || strcasecmp(list,"false") == 0)
    return false;
  bool r = false;
  char *copy = strdup(list),*save = NULL;
  for(char const *f = strtok_r(copy," \t,\"",&save); f != NULL; f = strtok_r(NULL," \t,\"",&save))
    r |= fabs(hertz(cf,section,"request",f) - frequency) < 0.5;
  FREE(copy);
  return r;
}

struct chanfile *chanfile_load(char const *file,dictionary const *table,struct chanfile_form const *forms){
  struct chanfile *cf = calloc(1,sizeof *cf);
  if(cf == NULL)
    exit(EX_OSERR);
  cf->file = file;
  int const nsect = iniparser_getnsec(table);
  bool named = config_getstring(table,"global","radio",NULL) != NULL;
  for(int i=0; i < nsect && !named; i++)
    named = config_getstring(table,iniparser_getsecname(table,i),"radio",NULL) != NULL;
  if(!named){
    // A sites file. The other keys would do nothing
    static char const *mean_it[] = { "data", "request", "samprate", NULL };
    for(int i=0; i < nsect; i++)
      for(int k=0; mean_it[k] != NULL; k++)
	if(config_getstring(table,iniparser_getsecname(table,i),mean_it[k],NULL) != NULL)
	  bad(cf,iniparser_getsecname(table,i),"%s, but no \"radio =\" says which radiod to ask",mean_it[k]);
    FREE(cf);
    return NULL;
  }
  char const *only = Iq_input.ninputs == 1 ? Iq_input.input[0] : NULL; // the default for "data ="
  if(only != NULL)
    only = strdup(only); // add_input() changes the list
  for(int i=0; i < nsect; i++){
    char const * const section = iniparser_getsecname(table,i);
    if(chanfile_global(section)){
      static char const *keys[] = { "radio", "data", "samprate", "low", "high", "encoding", "gain", NULL };
      config_validate_section(stderr,table,section,keys,NULL);
      continue;
    }
    char const * const freqs = config_getstring(table,section,"freq",NULL);
    if(freqs == NULL)
      continue; // the daemon says so, or it isn't channels
    char const * const radio = setting(table,section,"radio");
    if(radio == NULL)
      continue;
    char const *data = setting(table,section,"data");
    if(data == NULL)
      data = only;
    if(data == NULL)
      bad(cf,section,"no \"data =\" says which group its channels go to");
    struct chanctl_format format;
    section_format(cf,table,section,forms,&format);
    char const * const list = config_getstring(table,section,"request",NULL);
    char *copy = strdup(freqs),*save = NULL;
    for(char const *f = strtok_r(copy," \t,\"",&save); f != NULL; f = strtok_r(NULL," \t,\"",&save)){
      double const frequency = hertz(cf,section,"freq",f);
      if(!(frequency >= 1000))
	bad(cf,section,"bad frequency %s: in Hz, or as 453m1 or 137k5",f);
      if(!requested(cf,section,list,frequency))
	continue;
      if(format.data.ss_family == 0){
	char iface[64];
	group_address(&format.data,data,DEFAULT_RTP_PORT,false,iface,sizeof iface);
	add_input(data,&format.data,iface);
      }
      int const r = find_radio(cf,section,radio);
      if(cf->radios[r].format.samprate == 0)
	cf->radios[r].format = format;
      bool twice = false;
      for(int k=0; k < cf->nchannels && !twice; k++)
	twice = cf->channels[k].radio == r && fabs(cf->channels[k].frequency - frequency) < 0.5
	  && address_match(&cf->channels[k].format.data,&format.data) == 1;
      if(twice)
	continue;
      cf->channels = realloc(cf->channels,(size_t)(cf->nchannels + 1) * sizeof *cf->channels);
      if(cf->channels == NULL)
	exit(EX_OSERR);
      struct listed * const ch = &cf->channels[cf->nchannels++];
      memset(ch,0,sizeof *ch);
      ch->section = strdup(section);
      ch->frequency = frequency;
      ch->format = format;
      ch->radio = r;
    }
    FREE(copy);
  }
  if(cf->nchannels == 0){
    fprintf(stderr,"%s names a radiod but no channels to ask it for\n",file);
    exit(EX_CONFIG);
  }
  return cf;
}

static void complain(struct chanfile const *cf,struct listed *ch,int why,char const *text){
  if(ch->said == why)
    return;
  ch->said = why;
  fprintf(stderr,"%s [%s]: %.6lf MHz: %s\n",cf->file,ch->section,ch->frequency * 1e-6,text);
}

static void look_after(struct chanfile const *cf,struct listed *ch){
  struct chanctl * const ctl = cf->radios[ch->radio].ctl;
  char const * const name = cf->radios[ch->radio].name;
  if(ch->ssrc == 0 || ch->carried){
    if(!chanctl_ready(ctl))
      return;
    uint32_t const ssrc = chanctl_carried(ctl,ch->frequency,&ch->format.data);
    if(ssrc != 0){
      // In our form and with a lifetime, it is polled to keep it; otherwise this does nothing
      (void)chanctl_keep(ctl,ssrc,ch->frequency,&ch->format,Lifetime);
      if(!ch->carried && Verbose)
	fprintf(stderr,"%s [%s]: %.6lf MHz: %s has it already, ssrc %u: used as it is\n",cf->file,ch->section,
		ch->frequency * 1e-6,name,ssrc);
      ch->carried = ch->up = true;
      ch->ssrc = ssrc;
      ch->said = 0;
      return;
    }
    ch->carried = ch->up = false;
    ch->waited = 0;
    if((ch->ssrc = chanctl_ssrc(ctl,ch->frequency,&ch->format)) == 0)
      return;
    if(Verbose)
      fprintf(stderr,"%s [%s]: asking %s for %.6lf MHz, ssrc %u\n",cf->file,ch->section,name,ch->frequency * 1e-6,ch->ssrc);
  }
  if(chanctl_keep(ctl,ch->ssrc,ch->frequency,&ch->format,Lifetime) < 0){
    if(errno == ERANGE)
      complain(cf,ch,ERANGE,"outside the front end's coverage, not asked for");
    else if(errno == EEXIST || errno == EAGAIN)
      ch->ssrc = 0; // someone else's now, or radiod has restarted: look again
    else
      complain(cf,ch,errno,strerror(errno));
    ch->up = false;
    return;
  }
  bool const up = chanctl_state(ctl,ch->ssrc,NULL,NULL) == CHANCTL_UP;
  if(up){
    if(!ch->up && Verbose)
      fprintf(stderr,"%s [%s]: %.6lf MHz up, ssrc %u\n",cf->file,ch->section,ch->frequency * 1e-6,ch->ssrc);
    ch->waited = ch->said = 0;
  } else if(chanctl_ready(ctl) && ++ch->waited == Slow) // (chanctl.c says so itself when radiod doesn't answer at all)
    complain(cf,ch,ETIMEDOUT,"radiod does not make the channel. Is \"data =\" set in its [global] section?");
  ch->up = up;
}

static void *run(void *arg){
  struct chanfile * const cf = arg;
  pthread_setname("chanfile");
  while(!atomic_load(&cf->stop)){
    for(int i=0; i < cf->nchannels; i++)
      look_after(cf,&cf->channels[i]);
    usleep(Tick);
  }
  return NULL;
}

void chanfile_start(struct chanfile *cf,int ttl){
  for(int i=0; i < cf->nradios; i++){
    char const * const iface = cf->radios[i].iface[0] != '\0' ? cf->radios[i].iface : Default_mcast_iface;
    cf->radios[i].ctl = chanctl_create(&cf->radios[i].address,iface,ttl);
    if(cf->radios[i].ctl == NULL){
      fprintf(stderr,"%s: can't open radiod command channel %s: %s\n",App_path,cf->radios[i].name,strerror(errno));
      exit(EX_TEMPFAIL); // let systemd restart us
    }
    if(Verbose)
      fprintf(stderr,"%s: radiod commands to %s (%s)\n",App_path,cf->radios[i].name,formatsock(&cf->radios[i].address,false));
  }
  if(pthread_create(&cf->thread,NULL,run,cf) != 0){
    perror("pthread_create");
    exit(EX_TEMPFAIL);
  }
  cf->running = true;
}

void chanfile_stop(struct chanfile *cf){
  if(cf == NULL)
    return;
  atomic_store(&cf->stop,true);
  if(cf->running)
    pthread_join(cf->thread,NULL);
  for(int i=0; i < cf->nchannels; i++)
    FREE(cf->channels[i].section);
  FREE(cf->channels);
  for(int i=0; i < cf->nradios; i++)
    FREE(cf->radios[i].name);
  FREE(cf);
}

bool chanfile_radio(struct chanfile const *cf,int i,struct sockaddr_storage *control,struct chanctl **ctl,struct chanctl_format *format){
  if(cf == NULL || i < 0 || i >= cf->nradios)
    return false;
  *control = cf->radios[i].address;
  *ctl = cf->radios[i].ctl;
  *format = cf->radios[i].format;
  return true;
}
