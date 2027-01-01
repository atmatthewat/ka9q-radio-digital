// m17-framedump: the M17 receiver over a recording, one line per frame: its kind, sync, level and
// carrier, and what it carries (an LSF's fields, a stream frame's LICH, number and coded bits
// changed, a packet frame's metadata), with the LSF put together again from the LICH. Not part of make
// test (it needs a recording)
//   bin/m17-framedump [-a speech.wav] file.wav
// The file: a WAV of complex samples (two channels, I and Q), 32-bit float or 16-bit integer, at
// 19,200 Hz or another rate, which is resampled to it here. -a writes the speech (Codec 2, if built
// with it) as 8 kHz 16-bit mono
// Copyright 2026, Chris Hanson
#include <complex.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if HAVE_CODEC2
#include <codec2/codec2.h>
#endif
#include "m17rx.h"

static FILE *Speech;            // -a: 8 kHz 16-bit mono
static long Speech_samples;
#if HAVE_CODEC2
static struct CODEC2 *Full,*Half;
#endif
static bool Have_type;          // the transmission's TYPE known (its LSF, or the LICH's)
static struct m17_type Type;
static struct m17_lich_lsf Lich; // the LSF from the LICH, as m17d puts it together
static uint8_t Lich_shown[M17_LSF_BYTES]; // the last one printed

static void print_lsf(char const *what,uint8_t const lsf[M17_LSF_BYTES]){
  char dst[M17_ADDRESS_TEXT],src[M17_ADDRESS_TEXT];
  struct m17_type const t = m17_type_of(lsf);
  printf("         %s: dst %s src %s %s %s can %d type %02x%02x meta",what,m17_address_text(dst,lsf),
         m17_address_text(src,lsf + 6),t.stream ? "stream" : "packet",t.stream ? m17_data_name(t.data) : "",t.can,
         lsf[12],lsf[13]);
  for(int i=0; i < M17_META_BYTES; i++)
    printf(" %02x",lsf[14 + i]);
  printf("\n");
}

static void on_lock(void *arg,bool locked){
  (void)arg;
  printf("-- %s\n",locked ? "locked" : "lost");
  m17_lich_reset(&Lich);
  if(!locked)
    Have_type = false;
}

static void on_frame(void *arg,struct m17_received const *r){
  (void)arg;
  struct m17_frame const *f = &r->frame;
  printf("%8.3f s %5llu %-6s%s level error %.2f deviation %.0f carrier %+.0f",r->time,(unsigned long long)r->number,
         m17_kind_name(f->kind),r->sync_found ? "" : " (no sync)",r->level_error,r->deviation,r->carrier);
  switch(f->kind){
  case M17_KIND_LSF:
    printf(" crc %s errors %d\n",f->lsf_valid ? "ok" : "BAD",f->errors);
    print_lsf("LSF",f->lsf);
    m17_lich_reset(&Lich);
    // A failed LSF is another transmission, of a type unknown until the LICH says (as m17d takes it)
    Have_type = f->lsf_valid;
    if(f->lsf_valid)
      Type = m17_type_of(f->lsf);
    break;
  case M17_KIND_STREAM:
    printf(" fn %04x errors %d lich %d%s (%d corrected)\n",f->fn,f->errors,f->lich.counter,f->lich.valid ? "" : " BAD",
           f->lich.corrected);
    if(f->lich.corrected <= M17_MAX_LICH_CORRECTED && m17_lich_add(&Lich,&f->lich)){
      if(!Have_type || memcmp(Lich.lsf,Lich_shown,M17_LSF_BYTES) != 0)
        print_lsf("LICH",Lich.lsf); // (each one once: six chunks of one LSF pass at every chunk)
      memcpy(Lich_shown,Lich.lsf,M17_LSF_BYTES);
      Type = m17_type_of(Lich.lsf);
      Have_type = true;
    }
    if(Speech != NULL){
      int16_t pcm[320];
      memset(pcm,0,sizeof pcm);
#if HAVE_CODEC2
      // As m17d plays it: voice, in the clear, not a signature; else silence
      bool const voice = Have_type && (Type.data == M17_DATA_VOICE || Type.data == M17_DATA_VOICE_DATA)
        && Type.encryption == M17_ENCRYPTION_NONE && !(Type.signed_stream && (f->fn & 0x7FFF) >= 0x7FFB);
      if(voice && f->errors <= M17_MAX_STREAM_ERRORS){
        if(Type.data == M17_DATA_VOICE_DATA)
          codec2_decode(Half,pcm,f->payload);
        else {
          codec2_decode(Full,pcm,f->payload);
          codec2_decode(Full,pcm + 160,f->payload + 8);
        }
      }
#endif
      fwrite(pcm,sizeof pcm[0],320,Speech);
      Speech_samples += 320;
    }
    break;
  case M17_KIND_PACKET:
    printf(" %s %d errors %d\n",f->packet[M17_PACKET_CHUNK] & 0x80 ? "last, bytes" : "counter",
           (f->packet[M17_PACKET_CHUNK] >> 2) & 0x1F,f->errors);
    break;
  default:
    printf("\n");
    break;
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
  double const ratio = rate / M17_RX_SAMPRATE;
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
#if HAVE_CODEC2
    Full = codec2_create(CODEC2_MODE_3200);
    Half = codec2_create(CODEC2_MODE_1600);
#else
    fprintf(stderr,"built without Codec 2: silence\n");
#endif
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
  if(fabs(rate - M17_RX_SAMPRATE) > 0.5){
    long m = 0;
    float complex *r = resample(iq,n,rate,&m);
    free(iq);
    iq = r;
    n = m;
    if(iq == NULL)
      return 1;
  }
  struct m17_rx_config config;
  m17_rx_config_defaults(&config);
  struct m17_rx *rx = create_m17_rx(&config);
  if(rx == NULL)
    return 1;
  m17_rx_set_frame_handler(rx,on_frame,NULL);
  m17_rx_set_lock_handler(rx,on_lock,NULL);
  for(long i=0; i < n; i += 480){
    int const count = (int)(n - i < 480 ? n - i : 480);
    m17_rx_samples(rx,iq + i,count);
  }
  struct m17_rx_status st;
  m17_rx_get_status(rx,&st);
  printf("%.1f s: %llu candidates, %llu locks, %llu frames, %llu bad, %llu EoTs\n",m17_rx_signal_time(rx),
         (unsigned long long)st.framer.candidates,(unsigned long long)st.framer.locks,
         (unsigned long long)st.framer.frames,(unsigned long long)st.framer.bad_frames,(unsigned long long)st.framer.eots);
  delete_m17_rx(rx);
  free(iq);
  if(Speech != NULL){
    // little-endian sizes, as this host writes the samples
    uint32_t const data = (uint32_t)(Speech_samples * 2), riff = data + 36;
    fseek(Speech,4,SEEK_SET);
    fwrite(&riff,4,1,Speech);
    fseek(Speech,40,SEEK_SET);
    fwrite(&data,4,1,Speech);
    fclose(Speech);
  }
  return 0;
}
