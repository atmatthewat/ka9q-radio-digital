# -*- makefile -*-
# The digital mode decoders: one daemon per mode, each linking only the libraries it uses
# Copyright 2026, Matthew Kaufman, KA6SQG

.DEFAULT_GOAL := all
TOP := $(abspath ..)
include $(TOP)/ka9q.mk

DAEMONS = p25d dmrd nxdnd ysfd dstard m17d

## libraries
# shared by every mode: I/Q input, symbol timing, FEC, Reed-Solomon, radiod channel requests, the channels
# of a configuration file, -V
LIBDIGITAL = iqinput.o dsync.o dfec.o rs63.o chanctl.o chanfile.o version.o
# P25 Phase 1 and Phase 2; p25audio.o (voice output and the vocoder) and the AMBE+2 and IMBE
# channel decoders are used by the other modes too
LIBP25 = p25p1.o p25p1unit.o p25msg.o p25p1msg.o p25trunk.o p25p2.o p25p2unit.o p25p2mac.o p25alias.o p25audio.o \
	vocoder.o
LIBDMR = dmrfec.o dmrtypes.o dmrrx.o dmrsink.o dmrmsg.o dmrcall.o dmrcsbk.o dmrsite.o dmrdata.o dmrdataapp.o \
	dmrpacket.o dmrchan.o dmraudio.o dmrvote.o
LIBNXDN = nxdnfec.o nxdnframe.o nxdnmsg.o nxdnrx.o nxdntrunk.o nxdnalias.o nxdnaudio.o
# YSF; its voice uses p25audio.o and the P25 IMBE decoder
LIBYSF = ysffec.o ysfgps.o ysfframe.o ysfrx.o ysfaudio.o
# D-STAR; its voice uses p25audio.o
LIBDSTAR = dstarfec.o dstarframe.o dstarrx.o dstargps.o dstarslow.o dstaraudio.o
# M17; its voice uses p25audio.o, and Codec 2 when there is one (CODEC2 in ka9q.mk)
LIBM17 = m17fec.o m17frame.o m17rx.o m17audio.o
LIBS = libdigital.a libp25.a libdmr.a libnxdn.a libysf.a libdstar.a libm17.a

OBJS = $(LIBDIGITAL) $(LIBP25) $(LIBDMR) $(LIBNXDN) $(LIBYSF) $(LIBDSTAR) $(LIBM17) p25d.o dmrd.o nxdnd.o ysfd.o dstard.o m17d.o

.PHONY: all clean install uninstall
all: $(DAEMONS) $(LIBS)

p25d: p25d.o libp25.a libdigital.a $(KA9Q_DEPS)
	$(CC) $(LDFLAGS) -o $@ p25d.o libp25.a libdigital.a $(KA9Q_LIBS) $(VOCODER_LIBS) -liniparser $(LDLIBS)

dmrd: dmrd.o libdmr.a libp25.a libdigital.a $(KA9Q_DEPS)
	$(CC) $(LDFLAGS) -o $@ dmrd.o libdmr.a libp25.a libdigital.a $(KA9Q_LIBS) $(VOCODER_LIBS) -liniparser $(LDLIBS)

nxdnd: nxdnd.o libnxdn.a libp25.a libdigital.a $(KA9Q_DEPS)
	$(CC) $(LDFLAGS) -o $@ nxdnd.o libnxdn.a libp25.a libdigital.a $(KA9Q_LIBS) $(VOCODER_LIBS) -liniparser $(LDLIBS)

ysfd: ysfd.o libysf.a libp25.a libdigital.a $(KA9Q_DEPS)
	$(CC) $(LDFLAGS) -o $@ ysfd.o libysf.a libp25.a libdigital.a $(KA9Q_LIBS) $(VOCODER_LIBS) -liniparser $(LDLIBS)

dstard: dstard.o libdstar.a libp25.a libdigital.a $(KA9Q_DEPS)
	$(CC) $(LDFLAGS) -o $@ dstard.o libdstar.a libp25.a libdigital.a $(KA9Q_LIBS) $(VOCODER_LIBS) -liniparser $(LDLIBS)

m17d: m17d.o libm17.a libp25.a libdigital.a $(KA9Q_DEPS)
	$(CC) $(LDFLAGS) -o $@ m17d.o libm17.a libp25.a libdigital.a $(KA9Q_LIBS) $(VOCODER_LIBS) $(CODEC2_LIBS) -liniparser $(LDLIBS)

libdigital.a: $(LIBDIGITAL)
libp25.a: $(LIBP25)
libdmr.a: $(LIBDMR)
libnxdn.a: $(LIBNXDN)
libysf.a: $(LIBYSF)
libdstar.a: $(LIBDSTAR)
libm17.a: $(LIBM17)
$(LIBS):
	rm -f $@
	ar rcs $@ $^

%.o: %.c $(KA9Q_HEADERS)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c -o $@ $<

# The vocoder back end that ka9q.mk chose (VOCODER=), compiled as vocoder.o wherever its file is.
# vocoder.id names it with its flags, and is rewritten when they change, so that a change rebuilds
# vocoder.o and relinks what uses it
VOCODER_ID := $(strip $(VOCODER_SRC) $(VOCODER_CPPFLAGS) $(VOCODER_LIBS))
ifneq ($(shell cat vocoder.id 2>/dev/null),$(VOCODER_ID))
  $(shell echo '$(VOCODER_ID)' > vocoder.id)
endif
vocoder.o: $(VOCODER_SRC) vocoder.id $(KA9Q_HEADERS)
	$(CC) -iquote $(TOP)/src $(CPPFLAGS) $(VOCODER_CPPFLAGS) $(CFLAGS) -c -o $@ $<

# m17audio.o with Codec 2 or without (CODEC2 in ka9q.mk); codec2.id, as vocoder.id, rebuilds it when
# that changes
CODEC2_ID := $(strip $(CODEC2) $(CODEC2_LIBS))
ifneq ($(shell cat codec2.id 2>/dev/null),$(CODEC2_ID))
  $(shell echo '$(CODEC2_ID)' > codec2.id)
endif
m17audio.o: m17audio.c codec2.id $(KA9Q_HEADERS)
	$(CC) $(CPPFLAGS) $(CODEC2_CPPFLAGS) $(CFLAGS) -c -o $@ $<

# What -V says: git's description of this tree and its commit's date, if this directory is a git checkout
# of its own; else the VERSION file, once git archive has filled it in; else "unknown". version.id holds
# it, and is rewritten when it changes, so that version.o is made again
VERSION_ID := $(shell if test -e $(TOP)/.git && git -C $(TOP) rev-parse -q --verify HEAD >/dev/null 2>&1; \
	then git -C $(TOP) describe --always --dirty --tags; git -C $(TOP) log -1 --format='(%cs)'; \
	else grep -v Format $(TOP)/VERSION 2>/dev/null || echo unknown; fi)
ifneq ($(shell cat version.id 2>/dev/null),$(VERSION_ID))
  $(shell echo '$(VERSION_ID)' > version.id)
endif
version.o: version.c version.id $(KA9Q_HEADERS)
	$(CC) $(CPPFLAGS) -DDIGITAL_VERSION='"$(VERSION_ID)"' $(CFLAGS) -c -o $@ $<

install: all
	install -d -m 0755 $(DESTDIR)$(sbindir)
	install -m 0755 $(DAEMONS) $(DESTDIR)$(sbindir)

uninstall:
	rm -f $(addprefix $(DESTDIR)$(sbindir)/,$(DAEMONS))

clean:
	rm -f *.o *.a *.d $(DAEMONS) vocoder.id version.id codec2.id

# keep all .o files
.SECONDARY:

-include $(OBJS:.o=.d)
