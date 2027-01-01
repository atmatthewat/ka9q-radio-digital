# -*- makefile -*-
# Shared by every makefile in ka9q-radio-digital: where ka9q-radio is, the install directories,
# and the compiler flags (the same as ka9q-radio's own src/Makefile)
# Copyright 2026, Matthew Kaufman, KA6SQG
#
# ka9q-radio is found in one of two ways:
#  - KA9Q_RADIO=/path/to/ka9q-radio on the command line or in the environment: a source checkout.
#    Its headers are used from $(KA9Q_RADIO)/src, and libstatus.a, libdsp.a, libradio.a and avahi.o
#    there, made by ka9q-radio's own makefile if they are missing.
#  - otherwise, `pkg-config ka9q-radio` when ka9q-radio's development files are installed;
#  - otherwise a checkout beside this one, ../ka9q-radio.
# To build for debugging say "make BUILD=debug"; "make SANITIZE=1" adds ASan and UBSan

BUILD ?= release
NATIVE ?= 1
UNAME_S := $(shell uname -s)
CC ?= cc

ifeq ($(origin KA9Q_RADIO),undefined)
  KA9Q_PKGCONFIG := $(shell pkg-config --exists ka9q-radio 2>/dev/null && echo 1)
  ifneq ($(KA9Q_PKGCONFIG),1)
    KA9Q_RADIO := $(TOP)/../ka9q-radio
  endif
endif

ifeq ($(KA9Q_PKGCONFIG),1)
  # Installed: headers in <includedir>/ka9q-radio, the libraries (avahi included in libradio.a) in pkglibdir;
  # the system libraries they need (-lm, -lpthread and the platform's) are in the .pc file's Libs
  KA9Q_CPPFLAGS := $(shell pkg-config --cflags ka9q-radio)
  KA9Q_LIBS := $(shell pkg-config --libs ka9q-radio)
  KA9Q_DEPS :=
  # client_status.h came into ka9q-radio on 2026-12-23; without it, say so here and not as a compiler error
  ifeq ($(wildcard $(shell pkg-config --variable=includedir ka9q-radio)/ka9q-radio/client_status.h),)
    ifneq ($(filter-out clean uninstall,$(or $(MAKECMDGOALS),all)),)
      $(error the installed ka9q-radio has no client_status.h: it is older than 2026-12-23. \
        Install a newer one, or say make KA9Q_RADIO=/path/to/ka9q-radio for a source checkout)
    endif
  endif
  # Install where ka9q-radio did, unless told otherwise
  pcset = $(if $(2),$(eval $(1) := $(2)))
  pcvar = $(if $(filter undefined,$(origin $(1))),$(call pcset,$(1),$(shell pkg-config --variable=$(1) ka9q-radio)))
  $(foreach v,prefix sbindir bindir confdir statedir pkgdatadir pkglibdir,$(call pcvar,$(v)))
else
  # A source checkout
  KA9Q_SRC := $(abspath $(KA9Q_RADIO))/src
  ifeq ($(wildcard $(KA9Q_SRC)/status.h),)
    ifneq ($(filter-out clean uninstall,$(or $(MAKECMDGOALS),all)),)
      $(error ka9q-radio not found: no $(KA9Q_SRC)/status.h and no "pkg-config ka9q-radio". \
        Say make KA9Q_RADIO=/path/to/ka9q-radio, or install ka9q-radio's development files)
    endif
  else ifeq ($(wildcard $(KA9Q_SRC)/client_status.h),)
    ifneq ($(filter-out clean uninstall,$(or $(MAKECMDGOALS),all)),)
      $(error the ka9q-radio in $(abspath $(KA9Q_RADIO)) has no client_status.h: it is older than 2026-12-23. \
        Update it (git pull) and build again)
    endif
  endif
  # -iquote, not -I: its src/ has headers named like system ones (sched.h)
  KA9Q_CPPFLAGS := -iquote $(KA9Q_SRC)
  KA9Q_DEPS := $(KA9Q_SRC)/avahi.o $(KA9Q_SRC)/libstatus.a $(KA9Q_SRC)/libdsp.a $(KA9Q_SRC)/libradio.a
  KA9Q_HEADERS := $(KA9Q_SRC)/config_paths.h
  KA9Q_LIBS := $(KA9Q_DEPS) -lm -lpthread
  ifeq ($(UNAME_S),Darwin)
    KA9Q_LIBS += -lintl -liconv
  else
    KA9Q_LIBS += $(shell pkg-config --libs libbsd-overlay) -lrt
  endif
endif

# The same defaults as ka9q-radio's
prefix        ?= /usr/local
exec_prefix   ?= $(prefix)
bindir        ?= $(exec_prefix)/bin
sbindir       ?= $(exec_prefix)/sbin
libdir        ?= $(exec_prefix)/lib
datadir       ?= $(prefix)/share
confdir       ?= /etc/radio
localstatedir ?= /var
pkgdatadir    ?= $(datadir)/ka9q-radio
pkglibdir     ?= $(libdir)/ka9q-radio
statedir      ?= $(localstatedir)/lib/ka9q-radio
mandir        ?= $(datadir)/man
systemdunitdir ?= /etc/systemd/system

CPPFLAGS ?=
LDFLAGS  ?=
INCLUDES ?=
DOPTS    ?=
LDLIBS   ?=

ifdef SANITIZE
  DOPTS += -fsanitize=address -fsanitize=undefined
  override LDFLAGS += -fsanitize=address -fsanitize=undefined
endif

ifeq ($(UNAME_S),Darwin)
  # Homebrew, else MacPorts: ka9q-radio's headers include iniparser's and opus's
  HOMEBREW_PREFIX := $(shell brew --prefix 2>/dev/null)
  ifneq ($(HOMEBREW_PREFIX),)
    override INCLUDES += -I$(HOMEBREW_PREFIX)/include
    override LDFLAGS += -L$(HOMEBREW_PREFIX)/lib
    GETTEXT_PREFIX := $(shell brew --prefix gettext 2>/dev/null)
    ifneq ($(GETTEXT_PREFIX),)
      override INCLUDES += -I$(GETTEXT_PREFIX)/include
      override LDFLAGS += -L$(GETTEXT_PREFIX)/lib
    endif
  else
    override INCLUDES += -I/opt/local/include
    override LDFLAGS += -L/opt/local/lib
  endif
else
  override CPPFLAGS += $(shell pkg-config --cflags libbsd-overlay)
endif

IS_GCC_NOT_CLANG := $(shell \
	$(CC) -dM -E - < /dev/null 2>/dev/null | \
	awk '/__GNUC__/ { gcc=1 } /__clang__/ { clang=1 } END { if (gcc && !clang) print "yes" }')

# The vocoder for voice output: one back end (src/vocoder.h), chosen with VOCODER=
#   mbelib     src/vocoder_mbelib.c, on mbelib (github.com/szechyjs/mbelib): IMBE and AMBE+2
#   none       src/vocoder_none.c: no speech (everything else works)
#   file.c     another back end: the path of its C file, anywhere (absolute, or from where make runs)
# VOCODER_CPPFLAGS are added when the back end is compiled, VOCODER_LIBS when the daemons and tests
# are linked (default -lmbe for mbelib). Without VOCODER: mbelib if mbelib.h is found, else none
VOCODER ?=
VOCODER_CPPFLAGS ?=
ifeq ($(strip $(VOCODER)),)
  HAS_MBELIB := $(shell printf '\043include <mbelib.h>\n' | $(CC) $(CPPFLAGS) $(INCLUDES) -E - >/dev/null 2>&1 && echo 1)
  override VOCODER := $(if $(HAS_MBELIB),mbelib,none)
endif
ifeq ($(VOCODER),mbelib)
  VOCODER_SRC := $(TOP)/src/vocoder_mbelib.c
  VOCODER_LIBS ?= -lmbe
else ifeq ($(VOCODER),none)
  VOCODER_SRC := $(TOP)/src/vocoder_none.c
else
  VOCODER_SRC := $(abspath $(VOCODER))
endif
VOCODER_LIBS ?=
# What the top makefile hands the others: a path made absolute, since they run in src and tests
VOCODER_ARG := $(if $(filter mbelib none,$(VOCODER)),$(VOCODER),$(VOCODER_SRC))
ifeq ($(wildcard $(VOCODER_SRC)),)
  ifneq ($(filter-out clean uninstall,$(or $(MAKECMDGOALS),all)),)
    $(error VOCODER=$(VOCODER): there is no $(VOCODER_SRC). Say VOCODER=mbelib, VOCODER=none, \
      or VOCODER=/path/to/backend.c)
  endif
endif

# Codec 2 (github.com/drowe67/codec2, LGPL-2.1) for M17's voice: m17d's own, apart from the vocoder above.
# CODEC2=yes or no; without it, yes if codec2/codec2.h is found. CODEC2_LIBS (default -lcodec2) are added
# when m17d and its tests are linked. Without Codec 2 m17d decodes and logs calls and sends no speech
CODEC2 ?=
ifeq ($(strip $(CODEC2)),)
  HAS_CODEC2 := $(shell printf '\043include <codec2/codec2.h>\n' | $(CC) $(CPPFLAGS) $(INCLUDES) -E - >/dev/null 2>&1 && echo 1)
  override CODEC2 := $(if $(HAS_CODEC2),yes,no)
endif
ifeq ($(CODEC2),yes)
  CODEC2_CPPFLAGS := -DHAVE_CODEC2=1
  CODEC2_LIBS ?= -lcodec2
else
  CODEC2_CPPFLAGS :=
  CODEC2_LIBS :=
endif

ifeq ($(BUILD),debug)
  DOPTS += -g
else
  DOPTS += -DNDEBUG=1 -O3
endif

ifeq ($(NATIVE),1)
  ARCHOPTS = -march=native
  override CPPFLAGS += -DNATIVE=1
endif

# do NOT set -ffast-math or -ffinite-math-only; NANs are widely used as 'variable not set' sentinels
COPTS += -std=gnu11 -pthread -Wall -fcx-limited-range -funsafe-math-optimizations -fno-math-errno -ffp-contract=fast -Wextra -MMD -MP -fPIC
ifeq ($(IS_GCC_NOT_CLANG),yes)
  COPTS += -D_GNU_SOURCE=1
endif

override CPPFLAGS += $(KA9Q_CPPFLAGS)
override CFLAGS += $(DOPTS) $(ARCHOPTS) $(COPTS) $(INCLUDES)

# ka9q-radio's libraries and the header its makefile generates, made there by its own makefile when missing
# One recipe makes them all (under -j a rule per file would run ka9q-radio's makefile several times at once)
KA9Q_MISSING := $(filter-out $(wildcard $(KA9Q_DEPS) $(KA9Q_HEADERS)),$(KA9Q_DEPS) $(KA9Q_HEADERS))
ifneq ($(KA9Q_MISSING),)
$(firstword $(KA9Q_MISSING)):
	+$(MAKE) -C $(KA9Q_SRC) config_paths.h libstatus.a libdsp.a libradio.a avahi.o
KA9Q_MISSING_REST := $(wordlist 2,$(words $(KA9Q_MISSING)),$(KA9Q_MISSING))
ifneq ($(KA9Q_MISSING_REST),)
$(KA9Q_MISSING_REST): $(firstword $(KA9Q_MISSING))
endif
endif
