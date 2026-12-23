// A stand-in radiod for the self-tests: a table of channels run in real time by a thread, which takes
// commands and sends status as radiod does (radio_status.c, radio.c): a command to an SSRC that has no
// channel makes one from the template, then its fields are applied; every command is answered on the
// status group and the channel's own group; a poll of all channels is answered four channels a block; a
// lifetime runs down once a block, and any command reloads it. No signal and no RTP
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <arpa/inet.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "misc.h"
#include "multicast.h"
#include "rtp.h"
#include "status.h"
#include "client_status.h"
#include "timing.h"
#include "fakeradiod.h"

#define MAXCHAN 2000
#define MAXCOUNT 4096
static double const Block = 0.020;
static int const Samprate = 3840000;

struct fchan {
  bool used;
  struct client_status chan; // as decode_client_status() leaves a status, which is also how a command reads
  int lifestart;          // blocks
  int timer;              // blocks to the answer to a poll of all, 0: none
  int interval;           // and to the next regular status
};

struct fakeradiod {
  pthread_t thread;
  pthread_mutex_t mutex;
  bool stop,deaf,down;
  int in,out;
  struct sockaddr_storage status;
  struct client_status template;
  int64_t blocks;
  struct fchan chans[MAXCHAN];
  struct { uint32_t ssrc; int commands,full; } count[MAXCOUNT];
};

static void set_address(struct sockaddr_storage *ss,char const *addr,int port){
  struct sockaddr_in * const sin = (struct sockaddr_in *)ss;
  memset(ss,0,sizeof *ss);
  sin->sin_family = AF_INET;
  inet_pton(AF_INET,addr,&sin->sin_addr);
  sin->sin_port = htons((uint16_t)port);
#if defined(__APPLE__) || defined(__FreeBSD__)
  sin->sin_len = sizeof *sin;
#endif
}

static struct fchan *find(struct fakeradiod *fr,uint32_t ssrc){
  for(int i=0; i < MAXCHAN; i++)
    if(fr->chans[i].used && fr->chans[i].chan.output_ssrc == ssrc)
      return &fr->chans[i];
  return NULL;
}
static struct fchan *create(struct fakeradiod *fr,uint32_t ssrc){
  for(int i=0; i < MAXCHAN; i++){
    struct fchan * const f = &fr->chans[i];
    if(f->used)
      continue;
    memset(f,0,sizeof *f);
    f->used = true;
    f->chan = fr->template;
    f->chan.output_ssrc = ssrc;
    f->interval = 25;
    return f;
  }
  return NULL;
}

// Front end only, if f is NULL. To the status group, or the channel's own
static void send_status(struct fakeradiod *fr,struct fchan *f,bool own){
  uint8_t packet[PKTSIZE];
  uint8_t *bp = packet;
  *bp++ = STATUS;
  encode_int32(&bp,OUTPUT_SSRC,f != NULL ? f->chan.output_ssrc : 0);
  encode_int32(&bp,INPUT_SAMPRATE,Samprate);
  encode_double(&bp,FIRST_LO_FREQUENCY,460e6);
  encode_float(&bp,FE_LOW_EDGE,-400e6f); // everything is covered
  encode_float(&bp,FE_HIGH_EDGE,+500e6f);
  encode_int32(&bp,FILTER_BLOCKSIZE,(int)lrint(Samprate * Block));
  encode_socket(&bp,STATUS_DEST_SOCKET,&fr->status);
  if(f != NULL){
    struct client_status const * const c = &f->chan;
    encode_int64(&bp,COMMAND_TAG,c->command_tag);
    encode_int32(&bp,LIFETIME,c->lifetime);
    encode_int64(&bp,INPUT_SAMPLES,fr->blocks * lrint(Samprate * Block));
    encode_double(&bp,RADIO_FREQUENCY,c->radio_frequency);
    encode_byte(&bp,DEMOD_TYPE,(uint8_t)c->demod_type);
    encode_float(&bp,LOW_EDGE,c->low_edge);
    encode_float(&bp,HIGH_EDGE,c->high_edge);
    encode_int32(&bp,OUTPUT_SAMPRATE,c->output_samprate);
    encode_int32(&bp,OUTPUT_CHANNELS,c->output_channels);
    encode_bool(&bp,AGC_ENABLE,c->agc_enable);
    encode_float(&bp,GAIN,c->gain);
    encode_socket(&bp,OUTPUT_DATA_DEST_SOCKET,&c->output_data_dest_socket);
    encode_byte(&bp,RTP_PT,c->rtp_pt);
    encode_int32(&bp,STATUS_INTERVAL,25);
    encode_int(&bp,OUTPUT_ENCODING,c->output_encoding);
  }
  encode_eol(&bp);
  struct sockaddr_storage to = fr->status;
  if(own){
    to = f->chan.output_data_dest_socket;
    setportnumber(&to,DEFAULT_STAT_PORT);
#if defined(__APPLE__) || defined(__FreeBSD__)
    ((struct sockaddr_in *)&to)->sin_len = sizeof(struct sockaddr_in);
#endif
  }
  (void)sendto(fr->out,packet,bp - packet,0,(struct sockaddr *)&to,sizeof(struct sockaddr_in));
}

static void command(struct fakeradiod *fr,uint8_t const *buffer,int length){
  uint32_t const ssrc = get_ssrc(buffer + 1,length - 1);
  if(ssrc == 0){
    send_status(fr,NULL,false);
    return;
  }
  if(ssrc == 0xffffffffu){
    int n = 0;
    for(int i=0; i < MAXCHAN; i++)
      if(fr->chans[i].used)
	fr->chans[i].timer = (n++ >> 2) + 1;
    return;
  }
  // Read it as a status, into a channel whose fields it can't have, to see what it says
  static struct client_status probe;
  probe.radio_frequency = -1;
  probe.lifetime = -1;
  decode_client_status(&probe,buffer + 1,length - 1);
  for(int i=0; i < MAXCOUNT; i++){
    if(fr->count[i].ssrc != ssrc && fr->count[i].ssrc != 0)
      continue;
    fr->count[i].ssrc = ssrc;
    fr->count[i].commands++;
    fr->count[i].full += probe.radio_frequency >= 0;
    break;
  }
  if(fr->deaf)
    return;
  struct fchan *f = find(fr,ssrc);
  if(f == NULL){
    if((f = create(fr,ssrc)) == NULL)
      return;
    send_status(fr,f,true); // as radiod may, before it takes the command
  }
  decode_client_status(&f->chan,buffer + 1,length - 1);
  if(probe.lifetime >= 0)
    f->lifestart = probe.lifetime;
  f->chan.lifetime = f->lifestart;
  int const pt = pt_from_info(f->chan.output_samprate,f->chan.output_channels,f->chan.output_encoding);
  if(pt > 0)
    f->chan.rtp_pt = pt;
  send_status(fr,f,false);
  send_status(fr,f,true);
}

static void *run(void *arg){
  struct fakeradiod * const fr = arg;
  struct pollfd pfd = { .fd = fr->in, .events = POLLIN };
  int64_t next = gps_time_ns();
  for(;;){
    int64_t const wait = next - gps_time_ns();
    int const n = wait > 0 ? poll(&pfd,1,(int)(wait / 1000000) + 1) : 0;
    uint8_t buffer[PKTSIZE];
    ssize_t const length = n > 0 ? recv(fr->in,buffer,sizeof buffer,MSG_DONTWAIT) : 0;
    pthread_mutex_lock(&fr->mutex);
    bool const stop = fr->stop;
    if(!fr->down && length >= 3 && buffer[0] == CMD)
      command(fr,buffer,(int)length);
    if(gps_time_ns() >= next){
      next += (int64_t)(Block * BILLION);
      if(!fr->down){
	fr->blocks++;
	for(int i=0; i < MAXCHAN; i++){
	  struct fchan * const f = &fr->chans[i];
	  if(!f->used)
	    continue;
	  if(f->chan.lifetime > 0 && --f->chan.lifetime <= 0){
	    f->chan.demod_type = INVALID_DEMOD;
	    send_status(fr,f,false);
	    send_status(fr,f,true);
	    f->used = false;
	    continue;
	  }
	  if(f->timer > 0 && --f->timer == 0)
	    send_status(fr,f,false);
	  if(--f->interval <= 0){
	    send_status(fr,f,true);
	    f->interval = 25;
	  }
	}
      }
    }
    pthread_mutex_unlock(&fr->mutex);
    if(stop)
      break;
  }
  return NULL;
}

struct fakeradiod *fakeradiod_start(char const *status,char const *data,bool deaf){
  struct fakeradiod * const fr = calloc(1,sizeof *fr);
  if(fr == NULL)
    abort();
  fr->deaf = deaf;
  set_address(&fr->status,status,DEFAULT_STAT_PORT);
  struct client_status * const t = &fr->template;
  t->demod_type = LINEAR_DEMOD;
  t->low_edge = -5000;
  t->high_edge = 5000;
  t->output_samprate = 12000;
  t->output_channels = 1;
  t->output_encoding = S16BE;
  t->gain = 0;
  t->agc_enable = true;
  set_address(&t->output_data_dest_socket,data,DEFAULT_RTP_PORT);
  fr->in = listen_mcast(NULL,&fr->status,NULL);
  fr->out = output_mcast(&fr->status,NULL,0,-1);
  if(fr->in == -1 || fr->out == -1){
    fprintf(stderr,"fakeradiod: no multicast on the loopback interface?\n");
    exit(1);
  }
  int const n = 1 << 20;
  (void)setsockopt(fr->in,SOL_SOCKET,SO_RCVBUF,&n,sizeof n);
  pthread_mutex_init(&fr->mutex,NULL);
  pthread_create(&fr->thread,NULL,run,fr);
  return fr;
}

void fakeradiod_stop(struct fakeradiod *fr){
  pthread_mutex_lock(&fr->mutex);
  fr->stop = true;
  pthread_mutex_unlock(&fr->mutex);
  pthread_join(fr->thread,NULL);
  close(fr->in);
  close(fr->out);
  FREE(fr);
}

void fakeradiod_add(struct fakeradiod *fr,uint32_t ssrc,double frequency,struct chanctl_format const *format,char const *group,double lifetime){
  pthread_mutex_lock(&fr->mutex);
  struct fchan *f = find(fr,ssrc);
  if(f == NULL)
    f = create(fr,ssrc);
  if(f != NULL){
    struct client_status * const c = &f->chan;
    c->radio_frequency = frequency;
    c->demod_type = format->demod_type;
    c->output_samprate = format->samprate;
    c->output_channels = format->channels;
    c->output_encoding = format->encoding;
    c->low_edge = format->low;
    c->high_edge = format->high;
    c->agc_enable = format->agc;
    c->gain = format->gain;
    c->output_data_dest_socket = format->data;
    int const pt = pt_from_info(format->samprate,format->channels,format->encoding);
    c->rtp_pt = pt > 0 ? pt : 0;
    if(group != NULL)
      set_address(&c->output_data_dest_socket,group,DEFAULT_RTP_PORT);
    c->lifetime = f->lifestart = (int)lrint(lifetime / Block);
    c->command_tag = 0;
    if(lifetime > 0){ // somebody asked for it: that is answered
      send_status(fr,f,false);
      send_status(fr,f,true);
    }
  }
  pthread_mutex_unlock(&fr->mutex);
}

void fakeradiod_remove(struct fakeradiod *fr,uint32_t ssrc){
  pthread_mutex_lock(&fr->mutex);
  struct fchan * const f = find(fr,ssrc);
  if(f != NULL)
    f->used = false;
  pthread_mutex_unlock(&fr->mutex);
}

void fakeradiod_down(struct fakeradiod *fr){
  pthread_mutex_lock(&fr->mutex);
  fr->down = true;
  fr->blocks = 0;
  for(int i=0; i < MAXCHAN; i++)
    fr->chans[i].used = false;
  pthread_mutex_unlock(&fr->mutex);
}
void fakeradiod_up(struct fakeradiod *fr){
  pthread_mutex_lock(&fr->mutex);
  fr->down = false;
  pthread_mutex_unlock(&fr->mutex);
}

struct fakechannel fakeradiod_get(struct fakeradiod *fr,uint32_t ssrc){
  struct fakechannel r;
  memset(&r,0,sizeof r);
  pthread_mutex_lock(&fr->mutex);
  struct fchan const * const f = find(fr,ssrc);
  if(f != NULL){
    r.there = true;
    r.frequency = f->chan.radio_frequency;
    r.samprate = f->chan.output_samprate;
    r.demod_type = f->chan.demod_type;
    r.lifetime = f->chan.lifetime * Block;
    inet_ntop(AF_INET,&((struct sockaddr_in const *)&f->chan.output_data_dest_socket)->sin_addr,r.group,sizeof r.group);
  }
  for(int i=0; i < MAXCOUNT; i++)
    if(fr->count[i].ssrc == ssrc){
      r.commands = fr->count[i].commands;
      r.full = fr->count[i].full;
      break;
    }
  pthread_mutex_unlock(&fr->mutex);
  return r;
}

int fakeradiod_count(struct fakeradiod *fr){
  int n = 0;
  pthread_mutex_lock(&fr->mutex);
  for(int i=0; i < MAXCHAN; i++)
    n += fr->chans[i].used;
  pthread_mutex_unlock(&fr->mutex);
  return n;
}

struct sockaddr_storage const *fakeradiod_address(struct fakeradiod const *fr){
  return &fr->status;
}

struct chanctl *fakeradiod_handle(struct fakeradiod const *fr){
  struct chanctl * const ctl = chanctl_create(&fr->status,NULL,0);
  for(int i=0; i < 400 && ctl != NULL && !chanctl_ready(ctl); i++)
    usleep(50000);
  if(!chanctl_ready(ctl)){
    fprintf(stderr,"fakeradiod: can't be heard\n");
    exit(1);
  }
  return ctl;
}
