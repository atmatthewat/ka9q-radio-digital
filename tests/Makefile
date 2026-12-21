# -*- makefile -*-
# make test: the self-tests that need no recording and no radiod, built with the tree's flags
# against the libraries in ../src. Each test program prints its checks and exits non-zero on a failure.
# Copyright 2026, Matthew Kaufman, KA6SQG

.DEFAULT_GOAL := test
TOP := $(abspath ..)
include $(TOP)/ka9q.mk

SRC := $(TOP)/src
override CPPFLAGS += -iquote $(SRC) -iquote $(abspath .)
BIN := bin

# Each test: its program, the libraries it links from ../src, and its arguments (see the
# sections below)
TESTS :=

.PHONY: test clean
test: $(addprefix run-,$(TESTS))
	@echo "make test: $(words $(TESTS)) test programs passed"

run-%: $(BIN)/%
	@echo "== $*"
	@$(BIN)/$* $(ARGS_$*)

$(BIN):
	mkdir -p $@

clean:
	rm -rf $(BIN)
