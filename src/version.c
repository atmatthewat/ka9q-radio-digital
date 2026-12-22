// What a daemon says for -V. The makefile gives DIGITAL_VERSION: git's description of this source tree,
// or what the VERSION file of an exported tree (a tarball) says
// Copyright 2026, Matthew Kaufman, KA6SQG

#include <stdio.h>

#include "config_paths.h" // GIT_HASH: ka9q-radio's own, empty if it was built from an exported tree
#include "version.h"

#ifndef DIGITAL_VERSION
#define DIGITAL_VERSION "unknown"
#endif
#ifndef GIT_HASH
#define GIT_HASH ""
#endif

void print_version(char const *program){
  char const * const ka9q_radio = GIT_HASH;
  fprintf(stderr,"%s: ka9q-radio-digital, version %s\n",program,DIGITAL_VERSION);
  fprintf(stderr,"Copyright 2026, Matthew Kaufman, KA6SQG. May be used under the terms of the GNU General Public License, version 3 or later\n");
  if(ka9q_radio[0] != '\0')
    fprintf(stderr,"Built with ka9q-radio %s\n",ka9q_radio);
}
