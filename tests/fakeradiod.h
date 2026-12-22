// A stand-in radiod for the self-tests: its channels, and what it does with commands
// See fakeradiod.c
// Copyright 2026, Matthew Kaufman, KA6SQG

#ifndef _FAKERADIOD_H
#define _FAKERADIOD_H 1
#include <stdbool.h>
#include <stdint.h>

#include "chanctl.h"

struct fakeradiod;

// Listening and answering on 'status' (a literal multicast address), its [global] data group 'data'.
// 'deaf': it answers polls but takes no command
struct fakeradiod *fakeradiod_start(char const *status,char const *data,bool deaf);
void fakeradiod_stop(struct fakeradiod *fr);
// A channel from its configuration file (lifetime 0), or one some other program made. In 'format', sent to 'group'
// (NULL: the format's)
void fakeradiod_add(struct fakeradiod *fr,uint32_t ssrc,double frequency,struct chanctl_format const *format,char const *group,double lifetime);
void fakeradiod_remove(struct fakeradiod *fr,uint32_t ssrc);
// Start again, with none of its channels; add the configured ones after. It answers nothing until fakeradiod_up()
void fakeradiod_down(struct fakeradiod *fr);
void fakeradiod_up(struct fakeradiod *fr);

struct fakechannel {
  bool there;
  double frequency;
  int samprate;
  int demod_type;
  double lifetime;        // s left; 0: permanent
  char group[64];
  int commands;           // commands and polls that named it, over all its lives
  int full;               // of those, with a frequency
};
struct fakechannel fakeradiod_get(struct fakeradiod *fr,uint32_t ssrc);
int fakeradiod_count(struct fakeradiod *fr);
// A handle on it, with its channels known; exits if that fails
struct chanctl *fakeradiod_handle(struct fakeradiod const *fr);
// The address of its status group, for chanctl_create()
struct sockaddr_storage const *fakeradiod_address(struct fakeradiod const *fr);

#endif
