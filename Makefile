# -*- makefile -*-
# Top-level makefile for ka9q-radio-digital: digital mode decoders for ka9q-radio
# Copyright 2026, Matthew Kaufman, KA6SQG
#
#   make                      build p25d, dmrd and nxdnd (ka9q-radio found as ka9q.mk says)
#   make KA9Q_RADIO=dir       against the ka9q-radio source checkout in dir (default ../ka9q-radio
#                             when pkg-config doesn't know ka9q-radio)
#   make test                 the self-tests (no recordings, no radiod)
#   make install [DESTDIR=]   the daemons, man pages, systemd units and config examples, where
#                             ka9q-radio puts its own
#   make uninstall [DESTDIR=]
#   make clean

.DEFAULT_GOAL := all
TOP := $(abspath .)
include $(TOP)/ka9q.mk

PAGES8 = docs/p25d.8 docs/dmrd.8 docs/nxdnd.8
SERVICES = p25d@.service dmrd@.service nxdnd@.service
EXAMPLES = dmrd-sites.conf nxdnd-sites.conf
FRAGMENTS = p25.conf dmr.conf nxdn.conf

# Every directory install makes, deepest first, for uninstall to remove again when it is left empty
INSTALL_DIRS = $(pkgdatadir)/examples/fragments $(pkgdatadir)/examples $(pkgdatadir) \
	$(sbindir) $(mandir)/man8 $(systemdunitdir)

.PHONY: all src test install uninstall clean
all: src $(addprefix service/,$(SERVICES))

src:
	$(MAKE) -C src

test: src
	$(MAKE) -C tests

service/%.service: service/%.service.in Makefile
	sed -e 's|@bindir@|$(bindir)|g' -e 's|@sbindir@|$(sbindir)|g' $< > $@

install: all
	$(MAKE) -C src install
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
	$(MAKE) -C src uninstall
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
	$(MAKE) -C src clean
	$(MAKE) -C tests clean
	rm -f $(addprefix service/,$(SERVICES))
