# testbench/cosim/Makefile - run the software on the Verilated RTL.
#
#   make              build the RTL model as a library that replaces vg_core.c
#   make test TEST=A10101 [CFG="1 6"]   CTS tests on the C model and on the RTL; the answer files must
#                     be identical.  TEST: IDs or beginnings of IDs.  CFG: configs, or all (default 1)
#   make cts          the same with all CTS tests on all configs (CFG="1 6 11": only these)
#   make examples     the ten example programs (RTL checked against the C core, pictures against the RI)
#   make scenes       random scenes through the OpenVG layer (N per process, SEED)
#   make fuzz         random register settings (N per process, SEED)
#   make perf         clocks per pixel of typical jobs, texture cache on and off, two memory latencies
#   make configs      random register settings on several sizes of caches and FIFOs (configs.sh)
#   VG_PARAMS="-GTC_LINE=32 -GTC_WAYS=2"   other parameters of vg_top, for any target
#   TRACE=1           build with waveform support (see vg_sim.cpp)
#   PROF=1            build that also reports where the clocks go (VG_SIM_STATS)
ROOT   := $(abspath ../..)
BUILD  ?= $(ROOT)/build
OUT    := $(BUILD)/rtl/cosim$(if $(TRACE),_trace)$(if $(PROF),_prof)
CM     := $(ROOT)/sw/cmodel
RTL    := $(ROOT)/rtl/vg_rom_pkg.sv $(ROOT)/rtl/vg_pkg.sv $(filter-out %_pkg.sv,$(wildcard $(ROOT)/rtl/vg_*.sv))
LIB    := $(OUT)/libvgrtl.a
CC     := gcc
CFLAGS := -O2 -std=gnu11 -w -I$(CM) -I$(ROOT)/sw/driver -I$(ROOT)/sw/ri/ri/include -DOPENVG_STATIC_LIBRARY -DEGL_STATIC_LIBRARY
WRAP   := $(patsubst %,$(OUT)/%.o,vg_cmodel vg_image vg_path vg_openvg)
LIBS   := -lm -lc++ -lpthread
VFLAGS := -DVG_SRAM_CHECK -O3 --x-assign fast --x-initial fast --noassert -Wno-fatal -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -Wno-DECLFILENAME $(if $(TRACE),--trace) $(if $(PROF),--public-flat-rw) $(VG_PARAMS)

all: $(LIB) $(WRAP)

# rebuild when the parameters change
$(OUT)/params: FORCE
	@mkdir -p $(OUT); echo '$(VG_PARAMS)' | cmp -s - $@ || echo '$(VG_PARAMS)' > $@
FORCE:
$(OUT)/Vvg_top__ALL.a: $(RTL) $(OUT)/params
	@echo 'building the RTL simulation, up to a minute'
	verilator --cc --build -j 6 $(VFLAGS) -CFLAGS "-O3 -march=native" --Mdir $(OUT) --top-module vg_top $(RTL) > $(OUT)/verilator.log 2>&1 || { tail -40 $(OUT)/verilator.log; exit 1; }

VROOT := $(shell verilator -V 2>/dev/null | awk '$$1=="VERILATOR_ROOT" && $$2=="=" && $$3 {print $$3; exit}')
$(OUT)/vg_sim.o: vg_sim.cpp $(OUT)/Vvg_top__ALL.a $(CM)/vg_core.h
	$(CXX) -O2 -std=gnu++17 $(if $(TRACE),-DVG_TRACE) $(if $(PROF),-DVG_PROF) -I$(OUT) -I$(VROOT)/include -I$(VROOT)/include/vltstd -I$(CM) -I$(ROOT)/sw/driver -c $< -o $@
$(OUT)/ref_core.o: ref_core.c $(wildcard $(CM)/*.h) $(CM)/vg_core.c
	$(CC) $(CFLAGS) -c $< -o $@
$(OUT)/%.o: $(CM)/%.c $(wildcard $(CM)/*.h)
	$(CC) $(CFLAGS) -c $< -o $@
$(LIB): $(OUT)/vg_sim.o $(OUT)/ref_core.o $(OUT)/Vvg_top__ALL.a
	cp $(OUT)/Vvg_top__ALL.a $@ && ar rs $@ $(OUT)/vg_sim.o $(OUT)/ref_core.o $(OUT)/verilated*.o 2>/dev/null

EX    := $(ROOT)/sw/examples
TESTS := $(notdir $(wildcard $(EX)/[0-9]*))
$(OUT)/ex/%: $(EX)/%/test_cmodel.c $(LIB) $(OUT)/vg_cmodel.o
	@mkdir -p $(OUT)/ex
	$(CC) $(CFLAGS) -o $@ $< $(wildcard $(EX)/$*/tiger.c) $(OUT)/vg_cmodel.o $(LIB) $(LIBS)
examples: $(TESTS:%=$(OUT)/ex/%)
	@./run.sh examples $(OUT)/ex $(BUILD)/examples $(EX)/compare.py

# ---- CTS, C model against RTL ------------------------------------------------------------------------
CTS    := $(ROOT)/sw/cts/generation/source
CTSOBJ := $(patsubst $(CTS)/%.c,$(OUT)/gen/%.o,$(wildcard $(CTS)/*.c $(CTS)/util/*.c $(CTS)/functions/*.c) $(CTS)/adopter/native/native_null.c)
JOBS   ?= 0
$(OUT)/gen/%.o: $(CTS)/%.c
	@mkdir -p $(@D)
	$(CC) -w -O1 -DTEST_OPTION_VGU=1 -DEGL_STATIC_LIBRARY -DOPENVG_STATIC_LIBRARY -include sys/stat.h -include sys/types.h \
	    -DANSWER_DEFAULT_DIR=\"answer\" -DINFO_DEFAULT_DIR=\"info\" -I$(CTS) -I$(CTS)/adopter/native -I$(CTS)/adopter/platform \
	    -I$(ROOT)/sw/ri/ri/include -c $< -o $@
$(OUT)/gen_rtl: $(CTSOBJ) $(WRAP) $(LIB)
	$(CC) -o $@ $^ $(LIBS)
$(OUT)/gen_cmodel: $(CTSOBJ) $(WRAP) $(OUT)/vg_core.o
	$(CC) -o $@ $^ -lm
test: $(OUT)/gen_rtl $(OUT)/gen_cmodel
	@[ -n "$(TEST)" ] || { echo 'which test?  make test TEST=A10101 [CFG="1 6" or CFG=all]'; exit 2; }
	@python3 cts.py $(OUT) -t "$(TEST)" -c "$(or $(CFG),1)" -j $(JOBS)
cts: $(OUT)/gen_rtl $(OUT)/gen_cmodel
	@python3 cts.py $(OUT) -t "$(TEST)" -c "$(CFG)" -j $(JOBS)

N    ?= 40
SEED ?= 0
$(OUT)/scenes: $(CM)/cross_check.c $(LIB) $(WRAP)
	$(CC) $(CFLAGS) -o $@ $< $(WRAP) $(LIB) $(LIBS)
$(OUT)/fuzz: fuzz.c $(LIB)
	$(CC) $(CFLAGS) -o $@ $< $(LIB) $(LIBS)
$(OUT)/perf: perf.c $(LIB)
	$(CC) $(CFLAGS) -o $@ $< $(LIB) $(LIBS)
perf: $(OUT)/perf
	@./run.sh perf $(OUT)
scenes fuzz: %: $(OUT)/%
	@./run.sh $@ $(OUT) $(N) $(SEED)

configs:
	@./configs.sh $(BUILD) $(N) $(SEED)

.PHONY: all test cts examples scenes fuzz perf configs clean FORCE
clean:
	rm -rf $(BUILD)/rtl/cosim $(BUILD)/rtl/cosim_trace $(BUILD)/rtl/cosim_prof $(BUILD)/configs
