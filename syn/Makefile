# syn/Makefile - from RTL to layout in Nangate 45 nm / FreePDK45, everything in Docker.
#
#   make docker      build the image vg-pnr
#   make ram         SRAM macros in lib/.  They are part of the repository: OpenRAM (image
#                    vg-openram) only runs if a file in lib/ is missing
#   make synth       gates: yosys + slang + ABC                         -> build/synth
#   make split       blocks of a size this computer can place, their positions, their share of
#                    the clock period                                   -> build/blocks
#                    Starts anew only if the netlist or these scripts have changed
#   make pnr         floorplan, placement, clock tree, routing: all blocks, then the chip.  Behind the
#                    placement every block gets a new share of the clock period (make budget)
#   make pnr-<b>     one block (names: build/blocks/list.txt), or  make pnr-top
#   make sta         timing of the whole chip                           -> build/sta
#   make drc         design rules of all layouts                        -> build/drc
#   make report      timing, area, gate count, layout image             -> build/report
#   make all         all of these
#
# PERIOD    clock period, ns                       CPUS, MEM   limits of one container
# NAME      name of the container                  LAST        pnr stops behind this stage, without the chip
# MODE      sta: model (timing models of the blocks) or flat (all gates, needs MEM=12g)
# Every step starts where an interrupted run stopped; `make clean` removes build/, not lib/.
ROOT    := $(abspath ..)
BUILD   ?= $(abspath build)
LIB     := $(abspath lib)
PERIOD  ?= 2.0
CPUS    ?= 4
MEM     ?= 4600m
DOCKER  ?= docker
# tia 0.60 -> tia; ras 0.60/2 -> ras1 ras2
BLOCKS  := $(shell awk '/^[a-z]/ && $$1 != "glue" && $$1 != "hub" {n = split($$2, u, "/"); if (n < 2) print $$1; else for (i = 1; i <= u[2]; i++) print $$1 i}' scripts/blocks.txt)
RAMS    := $(shell sed -n 's/^\(vg_ram_[0-9x]*\) .*/\1/p' ram/macros.txt)
ARCH    := linux/$(shell uname -m | sed 's/x86_64/amd64/;s/aarch64/arm64/')
RUN      = $(DOCKER) run --rm $(NAME:%=--name %) --network none --cpus $(CPUS) --memory $(MEM) -v $(ROOT)/rtl:/rtl:ro \
           -v $(CURDIR)/ram:/ram:ro -v $(CURDIR)/scripts:/scripts:ro -v $(BUILD):/build -v $(LIB):/sram \
           -e PERIOD=$(PERIOD) -e THREADS=$(CPUS)
PNR      = $(RUN) vg-pnr
# packages first; the SRAM model of the RTL is replaced by the wrapper for the macros
RTL     := /rtl/vg_rom_pkg.sv /rtl/vg_pkg.sv $(patsubst $(ROOT)/rtl/%,/rtl/%,$(filter-out %_pkg.sv %/vg_sram.sv,$(wildcard $(ROOT)/rtl/*.sv)))

all: docker ram synth split pnr sta drc report

docker:
	$(DOCKER) build --platform $(ARCH) --target pnr -t vg-pnr docker

# files that are not there; the reports of the design rules are written last
RAMLESS := $(strip $(foreach r,$(RAMS),$(foreach e,gds lef lib v sp drc.txt,$(if $(wildcard lib/$(r).$(e)),,$(r).$(e)))))
ram:
ifneq ($(RAMLESS),)
	@echo "missing in lib/: $(RAMLESS)"
	$(DOCKER) build --platform $(ARCH) --target openram -t vg-openram docker
	@mkdir -p $(BUILD)/openram lib
	$(RUN) -e JOBS=3 -e OUT=/build/openram vg-openram sh /ram/gen.sh
	$(PNR) python3 /ram/views.py /build/openram /sram
	cp $(RAMS:%=$(BUILD)/openram/%.v) $(RAMS:%=$(BUILD)/openram/%.sp) lib/
	for r in $(RAMS); do $(PNR) python3 /scripts/drc.py /sram/$$r.gds --out /build/openram/$$r.drc --jobs $(CPUS) || exit 1; done
	cp $(RAMS:%=$(BUILD)/openram/%.drc.txt) lib/
else
	@echo "SRAM macros: lib/ is complete, OpenRAM does not run"
endif

synth: ram
	@mkdir -p $(BUILD)/synth/out
	$(PNR) python3 /scripts/synth.py --rtl $(RTL) /ram/vg_sram_45.sv /ram/vg_ram_bb.sv --top vg_top --period $(PERIOD) \
	  --macros $(RAMS:%=/sram/%.lib) --work /build/synth --out /build/synth/out --jobs $(CPUS) \
	  --recipes r1,s8,k8 --goal 0.45 $(SYNTHFLAGS)

# the timing models of whole units need more memory than a block; MEM=... on the command line wins
split-new budget: MEM = 8500m
# what the blocks depend on: a checksum, because synth writes the same netlist again.  "later" is only for budget.py
SPLITSUM = { echo $(PERIOD); cat $(BUILD)/synth/out/vg_top.v $(BUILD)/synth/out/static.txt $(addprefix scripts/,partition.py model.tcl blocks.txt floorplan.py); \
             grep -v '^later' scripts/chip.txt; } | cksum
split:
	@if [ "$$($(SPLITSUM))" = "$$(cat $(BUILD)/blocks/split.sum 2>/dev/null)" ]; then echo "blocks: nothing has changed, they stay"; else $(MAKE) split-new; fi
split-new:
	rm -rf $(BUILD)/blocks   # layouts of other blocks are of no use
	$(PNR) python3 /scripts/partition.py --netlist /build/synth/out/vg_top.v --static /build/synth/out/static.txt \
	  --macros $(RAMS:%=/sram/%.lef) --out /build/blocks
	$(PNR) python3 /scripts/floorplan.py /build/blocks
	$(PNR) python3 /scripts/budget.py /build/blocks --jobs 3
	$(SPLITSUM) > $(BUILD)/blocks/split.sum

# new shares of the clock period, from the blocks behind placement and repair
budget:
	$(PNR) python3 /scripts/budget.py /build/blocks --jobs 3 --placed

pnr:
ifeq ($(or $(LAST),route),route)
	$(MAKE) $(BLOCKS:%=pnr-%) LAST=opt
	$(MAKE) budget
	$(MAKE) $(BLOCKS:%=pnr-%)
	$(MAKE) pnr-top
else
	$(MAKE) $(BLOCKS:%=pnr-%)
endif
pnr-%:
	$(PNR) sh /scripts/pnr.sh $* $(LAST)

MODE    ?= model
sta:
	@mkdir -p $(BUILD)/sta
	$(RUN) -e MODE=$(MODE) -e BLOCKS="$(BLOCKS)" vg-pnr sh -c 'cd /build/sta; [ ! -e $(MODE).txt ] || mv $(MODE).txt $(MODE).old; \
	  sta -no_splash -exit /scripts/sta.tcl > $(MODE).log 2>&1; r=$$?; \
	  grep -E "^===|^worst|^tns|Error" $(MODE).log; [ $$r = 0 ] || exit $$r; mv $(MODE).log $(MODE).txt'

drc:
	$(PNR) sh /scripts/drc_all.sh $(BLOCKS) top

report:
	$(PNR) python3 /scripts/report.py --build /build --out /build/report --blocks $(BLOCKS)

clean:
	rm -rf $(BUILD)
.PHONY: all docker ram synth split split-new budget pnr sta drc report clean
