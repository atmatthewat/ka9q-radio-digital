// dstar-framedump: the D-STAR receiver over a recording, one line per header and frame: the header's
// fields, each voice frame's place, sync and AMBE error counts, and its slow data. Not part of make
// test (it needs a recording)
//   bin/dstar-framedump [-a speech.wav] file.wav
// The file: a WAV of complex samples (two channels, I and Q), 32-bit float or 16-bit integer, at
// 19,200 Hz or another rate, which is resampled to it here
// Copyright 2026, Chris Hanson
#include <complex.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dstarrx.h"
#include "dstarslow.h"
#include "p25audio.h"

static FILE *Speech;            // -a: 8 kHz 16-bit mono
static struct p25_vocoder *Vocoder;
static long Speech_samples;
static int Muted,Repeated,Spoken;
static struct dstar_slow Slow;

static void on_lock(void *arg,bool locked){
  (void)arg;
  printf("-- %s\n",locked ? "locked" : "lost");
  if(locked){
    // a new transmission (if joined late, without a header): nothing carried from the last
    if(Vocoder != NULL)
      p25_vocoder_reset(Vocoder);
    dstar_slow_reset(&Slow);
  }
}

static void on_frame(void *arg,struct dstar_received const *r){
  (void)arg;
  if(r->kind == DSTAR_HEADER){
    struct dstar_header const *h = &r->header;
    printf("%8.3f s header flags %02x %02x %02x rpt2 \"%s\" rpt1 \"%s\" ur \"%s\" my \"%s/%s\" metric %.0f%s carrier %+.0f\n",
           r->time,h->flags[0],h->flags[1],h->flags[2],h->rpt2,h->rpt1,h->ur,h->my,h->suffix,h->metric,
           r->inverted ? " inverted" : "",r->carrier);
    if(Vocoder != NULL)
      p25_vocoder_reset(Vocoder);
    dstar_slow_reset(&Slow);
    return;
  }
  if(r->kind == DSTAR_END){
    printf("%8.3f s end\n",r->time);
    return;
  }
  struct dstar_ambe a;
  dstar_ambe_decode(&a,r->bits);
  uint8_t slow[3];
  dstar_slow_octets(slow,r->bits + DSTAR_AMBE_BITS);
  printf("%8.3f s %5llu frame %2d",r->time,(unsigned long long)r->number,r->index);
  if(r->index == 0)
    printf(r->sync_found ? " sync (%d wrong)" : " sync missed",r->sync_errors);
  else
    printf(" slow %02x %02x %02x",slow[0],slow[1],slow[2]);
  int b0 = a.bits[47];
  for(int i=0; i < 6; i++)
    b0 |= a.bits[i] << (6 - i);
  printf(" ambe errors %d %d b0 %3d level %.2f carrier %+.0f\n",a.errors[0],a.errors[1],b0,r->level,r->carrier);
  int const got = dstar_slow_frame(&Slow,r->index,r->bits + DSTAR_AMBE_BITS);
  if(got & DSTAR_SLOW_HEADER)
    printf("         slow data header: rpt2 \"%s\" rpt1 \"%s\" ur \"%s\" my \"%s/%s\"\n",Slow.header.rpt2,
           Slow.header.rpt1,Slow.header.ur,Slow.header.my,Slow.header.suffix);
  if(got & DSTAR_SLOW_MESSAGE)
    printf("         message \"%s\"\n",Slow.message);
  if(got & DSTAR_SLOW_POSITION)
    printf("         position %.5f %.5f%s%s\n",Slow.gps.latitude,Slow.gps.longitude,Slow.gps.source[0] != '\0' ? " from " : "",
           Slow.gps.source);
  if(got & DSTAR_SLOW_GPS_MESSAGE)
    printf("         GPS message \"%s\" from %s\n",Slow.gps.message,Slow.gps.message_source);
  if(Speech != NULL && Vocoder != NULL){
    int16_t pcm[P25_AUDIO_FRAME];
    // as dstaraudio.c: noise, or c0 known wrong, concealed as a lost frame
    enum p25_voice const v = dstar_ambe_erased(&a) ? p25_vocoder_decode(Vocoder,pcm,NULL,0,0)
      : p25_vocoder_decode(Vocoder,pcm,a.bits,a.data_errors[0],a.data_errors[0] + a.data_errors[1]);
    Muted += v == P25_VOICE_MUTED;
    Repeated += v == P25_VOICE_REPEAT;
    Spoken += v == P25_VOICE_SPEECH;
    fwrite(pcm,sizeof pcm[0],P25_AUDIO_FRAME,Speech);
    Speech_samples += P25_AUDIO_FRAME;
  }
}

static float complex *read_wav(char const *path,long *count,double *rate){
  FILE *fp = fopen(path,"rb");
  if(fp == NULL)
    return NULL;
  uint8_t h[12];
  if(fread(h,1,12,fp) != 12 || memcmp(h,"RIFF",4) != 0 || memcmp(h + 8,"WAVE",4) != 0){
    fclose(fp);
    return NULL;
  }
  int channels = 0, bits = 0, format = 0;
  for(;;){
    uint8_t c[8];
    if(fread(c,1,8,fp) != 8){
      fclose(fp);
      return NULL;
    }
    uint32_t const size = c[4] | c[5] << 8 | c[6] << 16 | (uint32_t)c[7] << 24;
    if(memcmp(c,"fmt ",4) == 0){
      uint8_t f[40] = {0};
      if(size > sizeof f || fread(f,1,size,fp) != size){
        fclose(fp);
        return NULL;
      }
      format = f[0] | f[1] << 8;
      channels = f[2] | f[3] << 8;
      *rate = f[4] | f[5] << 8 | f[6] << 16 | (uint32_t)f[7] << 24;
      bits = f[14] | f[15] << 8;
      if(format == 0xfffe)
        format = f[24] | f[25] << 8; // WAVE_FORMAT_EXTENSIBLE: the subformat
    } else if(memcmp(c,"data",4) == 0){
      if(channels != 2 || !((format == 3 && bits == 32) || (format == 1 && bits == 16))){
        fprintf(stderr,"%s: want two channels of 32-bit float or 16-bit integer\n",path);
        fclose(fp);
        return NULL;
      }
      long const n = size / (channels * bits / 8);
      float complex *out = malloc((size_t)(n > 0 ? n : 1) * sizeof *out);
      long i = 0;
      for(; out != NULL && i < n; i++){
        float v[2];
        if(bits == 32){
          if(fread(v,4,2,fp) != 2)
            break;
        } else {
          int16_t s[2];
          if(fread(s,2,2,fp) != 2)
            break;
          v[0] = s[0] / 32768.0f;
          v[1] = s[1] / 32768.0f;
        }
        out[i] = v[0] + I * v[1];
      }
      fclose(fp);
      if(i < n)
        fprintf(stderr,"%s: %ld of its %ld samples there\n",path,i,n);
      *count = i; // what was read: a file cut short has fewer than it says
      return out;
    } else
      fseek(fp,(long)(size + (size & 1)),SEEK_CUR);
  }
}


// To 19,200 Hz: a windowed sinc, cut off at 8 kHz
static float complex *resample(float complex const *in,long n,double rate,long *out_count){
  double const ratio = rate / DSTAR_RX_SAMPRATE;
  double const cutoff = 8000.0 / rate; // cycles per input sample
  int const half = 32;
  long const m = (long)(n / ratio) - 1;
  float complex *out = malloc((size_t)m * sizeof *out);
  if(out == NULL)
    return NULL;
  for(long k=0; k < m; k++){
    double const t = k * ratio;
    long const c = (long)floor(t);
    double complex sum = 0;
    for(long i = c - half + 1; i <= c + half; i++){
      if(i < 0 || i >= n)
        continue;
      double const x = t - i;
      double const w = 0.42 + 0.5 * cos(M_PI * x / half) + 0.08 * cos(2 * M_PI * x / half); // Blackman
      double const s = x == 0 ? 2 * cutoff : sin(2 * M_PI * cutoff * x) / (M_PI * x);
      sum += in[i] * s * w;
    }
    out[k] = (float complex)sum;
  }
  *out_count = m;
  return out;
}

int main(int argc,char *argv[]){
  if(argc == 4 && strcmp(argv[1],"-a") == 0){
    if((Speech = fopen(argv[2],"wb")) == NULL)
      return 1;
    fwrite("RIFF\0\0\0\0WAVEfmt \x10\0\0\0\x01\0\x01\0\x40\x1f\0\0\x80\x3e\0\0\x02\0\x10\0data\0\0\0\0",1,44,Speech);
    Vocoder = p25_vocoder_create(P25_CODEC_AMBE);
    if(Vocoder == NULL)
      fprintf(stderr,"no vocoder: no speech\n");
    argv += 2;
    argc -= 2;
  }
  if(argc != 2){
    fprintf(stderr,"Usage: %s [-a speech.wav] file.wav\n",argv[0]);
    return 2;
  }
  long n = 0;
  double rate = 0;
  float complex *iq = read_wav(argv[1],&n,&rate);
  if(iq == NULL || !(rate > 0)){
    fprintf(stderr,"%s: can't read it\n",argv[1]);
    return 1;
  }
  if(fabs(rate - DSTAR_RX_SAMPRATE) > 0.5){
    long m = 0;
    float complex *r = resample(iq,n,rate,&m);
    free(iq);
    iq = r;
    n = m;
    if(iq == NULL)
      return 1;
  }
  struct dstar_rx_config config;
  dstar_rx_config_defaults(&config);
  struct dstar_rx *rx = create_dstar_rx(&config);
  if(rx == NULL)
    return 1;
  dstar_rx_set_frame_handler(rx,on_frame,NULL);
  dstar_rx_set_lock_handler(rx,on_lock,NULL);
  for(long i=0; i < n; i += 480){
    int const count = (int)(n - i < 480 ? n - i : 480);
    dstar_rx_samples(rx,iq + i,count);
  }
  struct dstar_rx_status st;
  dstar_rx_get_status(rx,&st);
  printf("%.1f s: %llu headers (%llu failed), %llu locks, %llu frames, %llu syncs, %llu missed, %llu ends\n",
         dstar_rx_signal_time(rx),(unsigned long long)st.framer.headers,(unsigned long long)st.framer.header_failures,
         (unsigned long long)st.framer.locks,(unsigned long long)st.framer.frames,(unsigned long long)st.framer.syncs,
         (unsigned long long)st.framer.missed_syncs,(unsigned long long)st.framer.ends);
  delete_dstar_rx(rx);
  free(iq);
  if(Speech != NULL){
    // little-endian sizes, as this host writes the samples
    uint32_t const data = (uint32_t)(Speech_samples * 2), riff = data + 36;
    fseek(Speech,4,SEEK_SET);
    fwrite(&riff,4,1,Speech);
    fseek(Speech,40,SEEK_SET);
    fwrite(&data,4,1,Speech);
    fclose(Speech);
    printf("speech: %d frames spoken, %d repeated, %d muted\n",Spoken,Repeated,Muted);
  }
  return 0;
}
