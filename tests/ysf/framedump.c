// ysf-framedump: the YSF receiver over a recording, one line per frame: what the framer read, the
// FICH, the data channels' text, and the position. Not part of make test (it needs a recording)
//   bin/ysf-framedump [-a speech.wav] file.wav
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

#include "ysfgps.h"
#include "ysfrx.h"
#include "p25audio.h"
#include "p25p1unit.h"

static FILE *Speech;            // -a: 8 kHz 16-bit mono
static struct p25_vocoder *Half,*Full;
static long Speech_samples;
static int Muted,Repeated,Spoken;

static void speak(struct p25_vocoder *v,uint8_t const *bits,int e0,int total){
  if(Speech == NULL || v == NULL)
    return;
  int16_t pcm[P25_AUDIO_FRAME];
  enum p25_voice const r = p25_vocoder_decode(v,pcm,bits,e0,total);
  Muted += r == P25_VOICE_MUTED;
  Repeated += r == P25_VOICE_REPEAT;
  Spoken += r == P25_VOICE_SPEECH;
  fwrite(pcm,sizeof pcm[0],P25_AUDIO_FRAME,Speech);
  Speech_samples += P25_AUDIO_FRAME;
}

static void printable(char *out,uint8_t const *in,int n){
  for(int i=0; i < n; i++)
    out[i] = in[i] >= 0x20 && in[i] < 0x7f ? (char)in[i] : '.';
  out[n] = '\0';
}

static void on_frame(void *arg,struct ysf_received const *r){
  (void)arg;
  uint32_t const f = r->fich.value;
  printf("%5llu %8.3f s %s err %.2f dev %4.0f carrier %+5.0f",(unsigned long long)r->number,r->time,
         r->sync_found ? "sync" : "    ",r->level_error,r->deviation,r->carrier);
  if(!r->fich.valid){
    printf(" FICH bad\n");
    return;
  }
  int const fi = ysf_fich_fi(f), dt = ysf_fich_dt(f);
  printf(" %08x %s %s FN %d/%d CM %d SQL %d/%d",f,ysf_fi_name(fi),ysf_dt_name(dt),ysf_fich_fn(f),ysf_fich_ft(f),
         ysf_fich_cm(f),ysf_fich_sql(f),ysf_fich_sc(f));
  char text[YSF_CSD_OCTETS + 1];
  if(fi == YSF_FI_HEADER || fi == YSF_FI_TERMINATOR){
    for(int which=0; which < 2; which++){
      struct ysf_dch d;
      ysf_csd_decode(&d,r->soft,which);
      if(d.valid){
        printable(text,d.octets,d.noctets);
        printf(" CSD%d \"%s\"",which + 1,text);
      } else
        printf(" CSD%d bad",which + 1);
    }
  } else if(fi == YSF_FI_COMMUNICATION && dt == YSF_DT_VD2){
    struct ysf_dch d;
    ysf_dn_dch_decode(&d,r->soft);
    if(d.valid){
      printable(text,d.octets,d.noctets);
      printf(" DCH \"%s\" ",text);
      for(int i=0; i < d.noctets; i++)
        printf("%02x",d.octets[i]);
      // The position, from frame 6's octets and this frame 7's
      static uint8_t gps[YSF_GPS_OCTETS];
      static uint64_t gps_frame = UINT64_MAX;
      if(ysf_fich_fn(f) == 6){
        memcpy(gps,d.octets,10);
        gps_frame = r->number;
      } else if(ysf_fich_fn(f) == 7 && r->number == gps_frame + 1){
        memcpy(gps + 10,d.octets,10);
        struct ysf_position pos;
        if(ysf_dn_position(&pos,gps))
          printf(" position %.5f %.5f",pos.latitude,pos.longitude);
        else
          printf(" no position");
      }
    } else
      printf(" DCH bad");
    int e = 0;
    for(int b=0; b < YSF_BLOCKS; b++){
      struct ysf_ambe a;
      ysf_dn_voice(&a,r->bits,b);
      e += a.errors;
      speak(Half,a.bits,a.errors_u0,a.errors);
    }
    printf(" voice votes %d",e);
  } else if(fi == YSF_FI_COMMUNICATION && dt == YSF_DT_VOICE_FR){
    int const first = ysf_vw_first_voice(ysf_fich_fn(f),ysf_fich_ft(f));
    if(first > 0)
      printf(" data");
    for(int b=first; b < YSF_BLOCKS; b++){
      uint8_t raw[YSF_VW_VOICE_BITS];
      ysf_vw_voice(raw,r->bits,b);
      struct p25_imbe f;
      p25_imbe_decode(&f,raw);
      printf(" %d",f.total);
      speak(Full,f.u,f.e0,f.total);
    }
  }
  printf("\n");
}
static void on_lock(void *arg,bool locked){
  (void)arg;
  printf("-- %s\n",locked ? "lock" : "lost");
}

// The data chunk of a WAV file: its samples as complex floats, its rate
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
  double const ratio = rate / YSF_RX_SAMPRATE;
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
    Half = p25_vocoder_create(P25_CODEC_AMBE2);
    Full = p25_vocoder_create(P25_CODEC_IMBE);
    if(Half == NULL)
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
  if(fabs(rate - YSF_RX_SAMPRATE) > 0.5){
    long m = 0;
    float complex *r = resample(iq,n,rate,&m);
    free(iq);
    iq = r;
    n = m;
    if(iq == NULL)
      return 1;
  }
  struct ysf_rx_config config;
  ysf_rx_config_defaults(&config);
  struct ysf_rx *rx = create_ysf_rx(&config);
  if(rx == NULL)
    return 1;
  ysf_rx_set_frame_handler(rx,on_frame,NULL);
  ysf_rx_set_lock_handler(rx,on_lock,NULL);
  for(long i=0; i < n; i += 480){
    int const count = (int)(n - i < 480 ? n - i : 480);
    ysf_rx_samples(rx,iq + i,count);
  }
  struct ysf_rx_status st;
  ysf_rx_get_status(rx,&st);
  printf("%.1f s: %llu candidates, %llu locks, %llu frames, %llu bad\n",ysf_rx_signal_time(rx),
         (unsigned long long)st.framer.candidates,(unsigned long long)st.framer.locks,
         (unsigned long long)st.framer.frames,(unsigned long long)st.framer.bad_frames);
  delete_ysf_rx(rx);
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
