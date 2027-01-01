# -*- makefile -*-
# make test: the self-tests that need no recording and no radiod, built with the tree's flags
# against the libraries in ../src. Each test program prints its checks and exits non-zero on a failure.
# Copyright 2026, Matthew Kaufman, KA6SQG

.DEFAULT_GOAL := test
TOP := $(abspath ..)
include $(TOP)/ka9q.mk

SRC := $(TOP)/src
# ours ahead of ka9q-radio's: a checkout of it may still hold older copies of these files
override CPPFLAGS := -iquote $(SRC) -iquote $(TOP)/tests $(CPPFLAGS)
BIN := bin
TESTLIBS := $(SRC)/libm17.a $(SRC)/libdstar.a $(SRC)/libysf.a $(SRC)/libnxdn.a $(SRC)/libdmr.a $(SRC)/libp25.a $(SRC)/libdigital.a

# p25/: message decoding, the trunking tracker's encryption rule, the Phase 1 framer, the
# Reed-Solomon margin, symbol timing, channel requests
P25_TESTS := msgfix proptest lcchunit framertest symsynctest fmtfuzz chantest wordtest frameenc hold
ifeq ($(VOCODER),none)
P25_TESTS += nombetest
endif
ARGS_p25-proptest := 20000
# the fixed framer's expectations (the test also knew the framer before its fixes)
$(BIN)/p25-framertest: override CPPFLAGS += -DAFTER=1
ARGS_p25-framertest := 20000000 100000

# dmr/: messages, CSBKs, the call tracker's rules, sites, packet data, the voter, dmrd's following
# policy (dmrd.c included), and the receiver on carriers from a generator (dmrgen.c)
DMR_TESTS := rule burstf_form capmax_alias lc_privacy mbc_opcode xpt_grant mnis_crc follows csbk_pf \
	options_init pktencode residual_age readacross readacross_call ta_fid skew seqtable seqthreads \
	policy timeslots probe_purpose hold ownstream csbkfix mbcsource attach learn carrier unit

# nxdn/: the tracker, talker aliases, and the receiver on signals from a generator written from
# the NXDN specification (nxdngen.c)
NXDN_TESTS := trunk alias rx hold
# ysf/: the channel coding, the receiver and ysfd's call log on signals from a generator written apart
# from the decoder (ysfgen.c). ysf-framedump (not run here) reads a recording
YSF_TESTS := fec rx calls

# chanctl/: asking radiod for channels without touching anyone else's, against a stand-in radiod
# (fakeradiod.c), and the channels of a configuration file. The dmr tests that follow calls use it too
CHANCTL_TESTS := takeover file
FAKERADIOD := $(BIN)/fakeradiod.o

# vocoder/: the vocoder seam, with a stand-in back end (vocoder_pattern.c) linked in ahead of the
# tree's, whichever VOCODER built it; make VOCODER=tests/vocoder/vocoder_pattern.c builds the whole
# tree with it
VOCODER_TESTS := seam

# dstar/: the channel coding and slow data, the receiver on signals from a generator written apart
# from the decoder (dstargen.c), positions, and dstard's calls. dstar-framedump (not run here) reads
# a recording
DSTAR_TESTS := fec rx calls gps
# Their voice checks are skipped when the back end has no AMBE. mbelib and the test back end have it,
# so with them it must be there (the build's VOCODER, not the back end's answer, which is what they
# test); another back end may leave D-STAR out (vocoder.h)
$(BIN)/dstar-%: override CPPFLAGS += -DAMBE_EXPECTED=$(if $(filter mbelib %vocoder_pattern.c,$(VOCODER)),1,0)

# m17/: the channel coding and link setup data, the receiver on signals from a generator written apart
# from the decoder (m17gen.c), m17d's calls, and its speech decoded afresh for each transmission.
# m17-framedump (not run here) reads a recording
M17_TESTS := fec rx calls audio

TESTS := $(addprefix p25-,$(P25_TESTS)) $(addprefix dmr-,$(DMR_TESTS)) $(addprefix nxdn-,$(NXDN_TESTS)) $(addprefix ysf-,$(YSF_TESTS)) \
	$(addprefix vocoder-,$(VOCODER_TESTS)) $(addprefix chanctl-,$(CHANCTL_TESTS)) $(addprefix dstar-,$(DSTAR_TESTS)) \
	$(addprefix m17-,$(M17_TESTS))

.PHONY: test clean
# A test that leaves checks out (no Codec 2, no multicast here) says so on a line starting "SKIPPED:";
# the summary lists them, so a pass with checks left out can't pass for a whole one
test: $(addprefix run-,$(TESTS))
	@echo "make test: all $(words $(TESTS)) test programs passed"
	@cd $(BIN) && for t in $(TESTS); do grep -h '^SKIPPED:' $$t.out 2>/dev/null | sed "s/^/  $$t: /"; done

run-%: $(BIN)/%
	@echo "== $*"
	@$(BIN)/$* $(ARGS_$*) > $(BIN)/$*.out 2>&1 || { cat $(BIN)/$*.out; echo "FAILED: $*"; exit 1; }
	@grep '^SKIPPED:' $(BIN)/$*.out || true
	@tail -1 $(BIN)/$*.out

LINK = $(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) -o $@ $< $(filter-out $(KA9Q_DEPS),$(filter %.o,$^)) $(TESTLIBS) $(KA9Q_LIBS) \
	$(VOCODER_LIBS) $(EXTRA_LIBS) -liniparser $(LDLIBS)

$(BIN)/p25-%: p25/%.c $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)

$(BIN)/dmr-%: dmr/%.c $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)

# the packet data unit tests: unit_data.c and its burst builders
$(BIN)/dmr-unit: dmr/unit/unit_data.c $(BIN)/builder.o $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)

$(BIN)/dmr-carrier: dmr/carrier.c $(BIN)/dmrgen.o $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)

$(BIN)/dmrgen.o: dmr/dmrgen.c dmr/dmrgen.h | $(BIN)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c -o $@ $<

$(BIN)/builder.o: dmr/unit/builder.c dmr/unit/builder.h | $(BIN)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c -o $@ $<

$(BIN)/nxdn-rx: nxdn/rx.c $(BIN)/nxdngen.o $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)

$(addprefix $(BIN)/ysf-,$(YSF_TESTS)): $(BIN)/ysf-%: ysf/%.c $(BIN)/ysfgen.o $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)
$(BIN)/ysf-%: ysf/%.c $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)
# The generator is the yardstick: built without the fast math the decoders use
$(BIN)/ysfgen.o: ysf/ysfgen.c ysf/ysfgen.h | $(BIN)
	$(CC) -std=gnu11 -O2 -Wall -Wextra -ffp-contract=off -c -o $@ $<
$(BIN)/nxdn-%: nxdn/%.c $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)

$(BIN)/chanctl-%: chanctl/%.c $(FAKERADIOD) $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)

$(FAKERADIOD): fakeradiod.c fakeradiod.h | $(BIN)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c -o $@ $<

$(addprefix $(BIN)/dmr-,policy probe_purpose timeslots hold) $(BIN)/nxdn-hold: $(FAKERADIOD)

$(BIN)/vocoder-seam: vocoder/seam.c $(BIN)/vocoder_pattern.o $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)

$(addprefix $(BIN)/dstar-,$(DSTAR_TESTS)): $(BIN)/dstar-%: dstar/%.c $(BIN)/dstargen.o $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)

$(BIN)/dstar-%: dstar/%.c $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)

# The generator is the yardstick: built without the fast math the decoders use
$(BIN)/dstargen.o: dstar/dstargen.c dstar/dstargen.h | $(BIN)
	$(CC) -std=gnu11 -O2 -Wall -Wextra -ffp-contract=off -c -o $@ $<

$(BIN)/vocoder_pattern.o: vocoder/vocoder_pattern.c | $(BIN)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c -o $@ $<

# Codec 2 only here: a header without its library can't break the other modes' tests
$(addprefix $(BIN)/m17-,$(M17_TESTS) framedump): override CPPFLAGS += $(CODEC2_CPPFLAGS)
$(addprefix $(BIN)/m17-,$(M17_TESTS) framedump): EXTRA_LIBS := $(CODEC2_LIBS)
$(addprefix $(BIN)/m17-,$(M17_TESTS) framedump): $(BIN)/m17-%: m17/%.c $(BIN)/m17gen.o $(BIN)/globals.o $(TESTLIBS) $(KA9Q_DEPS) | $(BIN)
	$(LINK)

# The generators are the yardstick: built without the fast math the decoders use
$(BIN)/m17gen.o: m17/m17gen.c m17/m17gen.h | $(BIN)
	$(CC) -std=gnu11 -O2 -Wall -Wextra -ffp-contract=off -c -o $@ $<

$(BIN)/nxdngen.o: nxdn/nxdngen.c nxdn/nxdngen.h | $(BIN)
	$(CC) -std=gnu11 -O2 -Wall -Wextra -ffp-contract=off -c -o $@ $<

$(BIN)/globals.o: globals.c | $(BIN)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c -o $@ $<

$(TESTLIBS):
	$(MAKE) -C $(SRC)

$(BIN):
	mkdir -p $@

clean:
	rm -rf $(BIN)

-include $(wildcard $(BIN)/*.d)

# keep the test programs between runs
.SECONDARY:
