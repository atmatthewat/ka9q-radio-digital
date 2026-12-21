// RTP sequence numbers of one SSRC sent from two threads (a review, P2): p25_datagram_send()
// must take and advance the number in one step, or two decoders' packets for one destination share
// numbers and a receiver drops one as a duplicate. sendto() is captured: each packet's number counted
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <sys/types.h>
#include <sys/socket.h>
static ssize_t capture(int fd,void const *buf,size_t len,int flags,struct sockaddr const *to,socklen_t tolen);
#define sendto capture
#include "p25audio.c"
#undef sendto
#include <stdatomic.h>
enum { THREADS = 2, SENDS = 20000 };
static uint8_t Seen[65536];
static atomic_int Packets;
static pthread_mutex_t Seen_lock = PTHREAD_MUTEX_INITIALIZER;
static ssize_t capture(int fd,void const *buf,size_t len,int flags,struct sockaddr const *to,socklen_t tolen){
  (void)fd; (void)flags; (void)to; (void)tolen;
  uint8_t const *p = buf;
  uint16_t const seq = (uint16_t)(p[2] << 8 | p[3]);
  pthread_mutex_lock(&Seen_lock);
  if(Seen[seq] < 255)
    Seen[seq]++;
  pthread_mutex_unlock(&Seen_lock);
  atomic_fetch_add(&Packets,1);
  return (ssize_t)len;
}
static struct p25_audio_group G;
static void *sender(void *arg){
  (void)arg;
  uint8_t payload[64] = { 0 };
  for(int i=0; i < SENDS; i++)
    p25_datagram_send(&G,4242,(uint32_t)i,false,payload,sizeof payload);
  return NULL;
}
int main(void){
  pthread_mutex_init(&G.lock,NULL);
  G.fd = -1;
  G.pt = 96;
  pthread_t t[THREADS];
  for(int i=0; i < THREADS; i++)
    pthread_create(&t[i],NULL,sender,NULL);
  for(int i=0; i < THREADS; i++)
    pthread_join(t[i],NULL);
  // 40,000 sends of one SSRC: numbers 0-65535 each used at most once
  int dup = 0;
  for(int i=0; i < 65536; i++)
    dup += Seen[i] > 1 ? Seen[i] - 1 : 0;
  bool const ok = dup == 0 && Packets == THREADS * SENDS;
  printf("%s %d threads, %d sends of one SSRC: %d duplicate sequence numbers\n",ok ? "ok  " : "FAIL",THREADS,(int)Packets,dup);
  printf("%s\n",ok ? "ALL PASS" : "FAILED");
  return !ok;
}
