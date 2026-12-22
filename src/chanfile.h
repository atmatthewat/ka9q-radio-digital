// The channels a decoder's configuration file lists: asked of radiod, kept alive and released
// The file's format, and how it works: see chanfile.c
// Copyright 2026, Matthew Kaufman, KA6SQG

#ifndef _CHANFILE_H
#define _CHANFILE_H 1
#include <stdbool.h>
#include <sys/socket.h>
#include <iniparser/iniparser.h>

#include "chanctl.h"

// The forms of a mode's channels: the filter, +/- edge Hz, that goes with a sample rate. The first is the
// default; an entry with a rate of 0 ends the list
struct chanfile_form {
  int samprate;
  float edge;
};

// Keys of a section, besides the mode's own: for config_validate_section()
extern char const *Chanfile_keys[];

struct chanfile;

// Take the channels from a file already read, and add the groups they go to to the input groups (iqinput.h);
// call it once the command line's are there. NULL if the file names no radiod: it asks for nothing. Exits
// with a message if the file can't be used
struct chanfile *chanfile_load(char const *file,dictionary const *table,struct chanfile_form const *forms);
// Open a command handle to each radiod named and start asking. Exits if it can't
void chanfile_start(struct chanfile *cf,int ttl);
// Stop asking. The channels are released when their radiod's handle is destroyed, which is the program's to do
void chanfile_stop(struct chanfile *cf);

// The radiods named, from chanfile_start() on: the i'th's command address, its handle, and the form to ask for more of
// its channels in. False if there is no i'th
bool chanfile_radio(struct chanfile const *cf,int i,struct sockaddr_storage *control,struct chanctl **ctl,struct chanctl_format *format);
// True for the section with settings for all the others, [global], which is not a site or a channel
bool chanfile_global(char const *section);

#endif
