# testbench/unit/Makefile - run the block-level tests, each against the C core's own functions.
#
#   make            all of them, side by side
#   make vg_fe      one of them (SEED=n: other random numbers, where the test supports it)
ROOT  := $(abspath ../..)
BUILD ?= $(ROOT)/build
UNITS := vg_rst_sync vg_fe vg_grad unit_ramp unit_color unit_tex unit_tiler

all:
	@$(MAKE) -s -j3 $(UNITS)
$(UNITS):
	@mkdir -p $(BUILD)/rtl; BUILD=$(BUILD) SEED=$(SEED) ./build.sh $@ > $(BUILD)/rtl/unit_$@.log 2>&1; r=$$?; tail -n 2 $(BUILD)/rtl/unit_$@.log | sed 's/^/$@: /'; exit $$r
clean:
	rm -rf $(BUILD)/rtl/unit $(BUILD)/rtl/unit_*.log
.PHONY: all clean $(UNITS)
