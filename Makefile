# -*- makefile -*-
# Top-level makefile for ka9q-radio-digital: digital mode decoders for ka9q-radio
# Copyright 2026, Matthew Kaufman, KA6SQG
#
#   make                      build p25d, dmrd, nxdnd, ysfd, dstard and m17d (ka9q-radio found as ka9q.mk says)
#   make KA9Q_RADIO=dir       against the ka9q-radio source checkout in dir (default ../ka9q-radio
#                             when pkg-config doesn't know ka9q-radio)
#   make test                 the self-tests (no recordings, no radiod)
#   make VOCODER=...          the vocoder back end: mbelib, none, or a back end's .c file
#                             (default mbelib if mbelib.h is found, else none; see ka9q.mk)
#   make CODEC2=yes|no        M17's speech with Codec 2 or without (default yes if codec2/codec2.h
#                             is found; see ka9q.mk)
#   make install [DESTDIR=]   the daemons, man pages, systemd units and config examples, where
#                             ka9q-radio puts its own
#   make uninstall [DESTDIR=]
#   make clean

.DEFAULT_GOAL := all
TOP := $(abspath .)
include $(TOP)/ka9q.mk

PAGES8 = docs/p25d.8 docs/dmrd.8 docs/nxdnd.8 docs/ysfd.8 docs/dstard.8 docs/m17d.8
SERVICES = p25d@.service dmrd@.service nxdnd@.service ysfd@.service dstard@.service m17d@.service
EXAMPLES = p25d.conf dmrd-sites.conf nxdnd-sites.conf ysfd.conf dstard.conf m17d.conf
FRAGMENTS = p25.conf dmr.conf nxdn.conf ysf.conf dstar.conf m17.conf

# Every directory install makes, deepest first, for uninstall to remove again when it is left empty
INSTALL_DIRS = $(pkgdatadir)/examples/fragments $(pkgdatadir)/examples $(pkgdatadir) \
	$(sbindir) $(mandir)/man8 $(systemdunitdir)

.PHONY: all src test install uninstall clean
all: src $(addprefix service/,$(SERVICES))

src:
	$(MAKE) -C src VOCODER=$(VOCODER_ARG)

test: src
	$(MAKE) -C tests VOCODER=$(VOCODER_ARG)

service/%.service: service/%.service.in Makefile
	sed -e 's|@bindir@|$(bindir)|g' -e 's|@sbindir@|$(sbindir)|g' $< > $@

install: all
	$(MAKE) -C src VOCODER=$(VOCODER_ARG) install
	install -d -m 0755 $(DESTDIR)$(mandir)/man8 $(DESTDIR)$(systemdunitdir) \
		$(DESTDIR)$(pkgdatadir)/examples/fragments
	install -m 0644 $(PAGES8) $(DESTDIR)$(mandir)/man8
	install -m 0644 $(addprefix service/,$(SERVICES)) $(DESTDIR)$(systemdunitdir)
	install -m 0644 $(addprefix config/examples/,$(EXAMPLES)) $(DESTDIR)$(pkgdatadir)/examples
	install -m 0644 $(addprefix config/examples/fragments/,$(FRAGMENTS)) $(DESTDIR)$(pkgdatadir)/examples/fragments
	if [ -z "$(DESTDIR)" ] && command -v systemctl >/dev/null; then systemctl daemon-reload; fi

# Directories are removed only when empty: under DESTDIR all the way up to it, otherwise only
# the ones ka9q-radio-digital shares with no other package's files
uninstall:
	$(MAKE) -C src VOCODER=$(VOCODER_ARG) uninstall
	rm -f $(addprefix $(DESTDIR)$(mandir)/man8/,$(notdir $(PAGES8)))
	rm -f $(addprefix $(DESTDIR)$(systemdunitdir)/,$(SERVICES))
	rm -f $(addprefix $(DESTDIR)$(pkgdatadir)/examples/,$(EXAMPLES))
	rm -f $(addprefix $(DESTDIR)$(pkgdatadir)/examples/fragments/,$(FRAGMENTS))
	if [ -n "$(DESTDIR)" ]; then \
		for d in $(INSTALL_DIRS); do (cd "$(DESTDIR)" && rmdir -p "$${d#/}" 2>/dev/null) || true; done; \
	else \
		rmdir $(pkgdatadir)/examples/fragments $(pkgdatadir)/examples $(pkgdatadir) 2>/dev/null || true; \
	fi
	if [ -z "$(DESTDIR)" ] && command -v systemctl >/dev/null; then systemctl daemon-reload; fi

clean:
	$(MAKE) -C src VOCODER=$(VOCODER_ARG) clean
	$(MAKE) -C tests VOCODER=$(VOCODER_ARG) clean
	rm -f $(addprefix service/,$(SERVICES))
