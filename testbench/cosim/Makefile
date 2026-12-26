# testbench/cosim/Makefile - run the software on the Verilated RTL.
#
#   make              build the RTL model as a library that replaces vg_core.c
#   make test TEST=A10101 [CFG="1 6"]   CTS tests on the C model and on the RTL; the answer files must
#                     be identical.  TEST: IDs or beginnings of IDs.  CFG: configs, or all (default 1)
#   make cts          the same with all CTS tests on all configs (CFG="1 6 11": only these)
#                     BATCH=16, for test and cts: operations overlap, up to 16 in a command list; the
#                     memory is compared with the C core's after every list
#                     TILED=1, for any target: the RTL gets all its buffers in the tiled layout, while the
#                     program goes on with rows; TILED=2: a random choice for each buffer
#   make examples     the ten example programs (RTL checked against the C core, pictures against the RI)
#   make freetype     sw/examples/freetype: text through the FreeType adapter, one operation at a time and as
#                     overlapping lists; the picture must be that of the C model.  Needs FreeType
#   make tiger        the Khronos tiger on the reference implementation, the C model and the RTL,
#                     pictures in build/tiger (SIZE=512: width in pixels)
#   make scenes       random scenes through the OpenVG layer (N per process, SEED)
#   make fuzz         random register settings (N per process, SEED)
#   make shapes       draws with more than 256 shapes
#   make overlap      scenes, random settings and driver calls (cmdlist.c) whose operations overlap, as
#                     command lists and as register writes without waiting (N, SEED)
#   make tiled        random settings, scenes and driver calls with buffers in the tiled layout (N, SEED)
#   make perf         clocks per pixel of typical jobs, texture cache on and off, two memory latencies
#   make ddr5         the DDR5 model (ddr5.h) against its timing rules; then rows against tiles with DDR5 memory
#                     behind the AXI master: clocks per pixel, open pages, activates (ddr5.py)
#   make ddr5_test    only the first part, a few seconds
#   VG_SIM_DDR5=4800  DDR5 memory for any target, see vg_sim.cpp
#   make ramulator RAMULATOR=folder of Ramulator 2 (rtl/README.md)
#                     Ramulator instead of ddr5.h: both check each other's commands, random draws and scenes,
#                     then rows against tiles with both.  RAMULATOR is needed only the first time
#   make tiles        pictures in rows and in tiles of ten shapes, on four DDR5 memories: a matrix of the times
#                     (only the memory sees the other shapes); up to an hour
#   make tiles_ramulator RAMULATOR=folder   the same with Ramulator, and with DDR4 and LPDDR5 as well
#   make configs      random register settings on several sizes of caches and FIFOs (configs.sh)
#   VG_PARAMS="-GTC_LINE=32 -GTC_WAYS=2"   other parameters of vg_top, for any target
#   TRACE=1           build with waveform support (see vg_sim.cpp)
#   CHECKS=0          build without the checks in the RTL; the simulation is faster
#   PROF=1            build that also reports where the clocks go, at the end of the program and for
#                     every operation (VG_SIM_STATS); make tiger PROF=1: profile of the tiger
ROOT   := $(abspath ../..)
BUILD  ?= $(ROOT)/build
OUT    := $(BUILD)/rtl/cosim$(if $(TRACE),_trace)$(if $(PROF),_prof)
CM     := $(ROOT)/sw/cmodel
RTL    := $(ROOT)/rtl/vg_rom_pkg.sv $(ROOT)/rtl/vg_pkg.sv $(filter-out %_pkg.sv,$(wildcard $(ROOT)/rtl/vg_*.sv))
RTLINC := $(ROOT)/rtl/vg_assert.svh
LIB    := $(OUT)/libvgrtl.a
CC     := gcc
CFLAGS := -O2 -std=gnu11 -w -I$(CM) -I$(ROOT)/sw/driver -I$(ROOT)/sw/ri/ri/include -DOPENVG_STATIC_LIBRARY -DEGL_STATIC_LIBRARY
WRAP   := $(patsubst %,$(OUT)/%.o,vg_cmodel vg_image vg_path vg_openvg)
LIBS   := -lm -lc++ -lpthread
# the checks in the RTL (rtl/vg_assert.svh): on, or off with CHECKS=0
CHECKS ?= 1
CHKFL  := $(if $(filter 0,$(CHECKS)),--noassert,--assert -DVG_ASSERT -I$(ROOT)/rtl)
VFLAGS := -DVG_SRAM_CHECK -O3 --x-assign fast --x-initial fast $(CHKFL) -Wno-fatal -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -Wno-DECLFILENAME $(if $(TRACE),--trace) $(if $(PROF),--public-flat-rw) $(VG_PARAMS)

TILED  ?= $(or $(VG_SIM_TILED),0)
export VG_SIM_TILED := $(TILED)

all: $(LIB) $(WRAP)

# rebuild when the parameters or CHECKS change
$(OUT)/params: FORCE
	@mkdir -p $(OUT); echo '$(VG_PARAMS) $(CHKFL)' | cmp -s - $@ || echo '$(VG_PARAMS) $(CHKFL)' > $@
FORCE:
$(OUT)/Vvg_top__ALL.a: $(RTL) $(RTLINC) $(OUT)/params
	@echo 'building the RTL simulation, up to a minute'
	verilator --cc --build -j 6 $(VFLAGS) -CFLAGS "-O3 -march=native" --Mdir $(OUT) --top-module vg_top $(RTL) > $(OUT)/verilator.log 2>&1 || { tail -40 $(OUT)/verilator.log; exit 1; }

VROOT := $(shell verilator -V 2>/dev/null | awk '$$1=="VERILATOR_ROOT" && $$2=="=" && $$3 {print $$3; exit}')
$(OUT)/vg_sim.o: vg_sim.cpp ddr5.h $(OUT)/Vvg_top__ALL.a $(CM)/vg_core.h
	$(CXX) -O2 -std=gnu++17 $(if $(TRACE),-DVG_TRACE) $(if $(PROF),-DVG_PROF) -I$(OUT) -I$(VROOT)/include -I$(VROOT)/include/vltstd -I$(CM) -I$(ROOT)/sw/driver -c $< -o $@
$(OUT)/ref_core.o: ref_core.c $(wildcard $(CM)/*.h) $(CM)/vg_core.c
	@mkdir -p $(OUT)
	$(CC) $(CFLAGS) -c $< -o $@
$(OUT)/%.o: $(CM)/%.c $(wildcard $(CM)/*.h)
	@mkdir -p $(OUT)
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

# ---- FreeType adapter: the same program on the C model and on the RTL ---------------------------------
include $(EX)/freetype/freetype.mk
FT := $(BUILD)/examples/freetype
$(OUT)/freetype: $(EX)/freetype/main.c $(EX)/freetype/freetype.mk $(ROOT)/sw/driver/vg_ft.c $(ROOT)/sw/driver/vg_ft_render.c $(ROOT)/sw/driver/vg_drv.c $(wildcard $(ROOT)/sw/driver/*.h) $(OUT)/vg_cmodel.o $(LIB)
	$(FT_CHECK)
	$(CC) $(CFLAGS) $(FT_CFLAGS) -o $@ $< $(ROOT)/sw/driver/vg_ft.c $(ROOT)/sw/driver/vg_ft_render.c $(ROOT)/sw/driver/vg_drv.c $(OUT)/vg_cmodel.o $(LIB) $(FT_LIBS) $(LIBS)
freetype: $(OUT)/freetype
	@$(MAKE) -C $(EX) BUILD=$(BUILD)/examples freetype
	$(OUT)/freetype "$(FONT)" $(FT)/rtl.ppm
	@cmp $(FT)/cmodel.ppm $(FT)/rtl.ppm
	VG_SIM_BATCH=16 $(OUT)/freetype "$(FONT)" $(FT)/rtl_list.ppm
	@cmp $(FT)/cmodel.ppm $(FT)/rtl_list.ppm
	@echo "RTL and C model draw the same picture: $(FT)/rtl.ppm"

# ---- tiger: one program on the reference implementation, the C model and the RTL ----------------------
TIGER  := $(BUILD)/tiger$(if $(PROF),_prof)
SIZE   ?= 512
RI_LIB := $(BUILD)/ri/libOpenVG.a
TIGOBJ := $(TIGER)/main.o $(TIGER)/tiger.o
$(RI_LIB): $(wildcard $(ROOT)/sw/ri/ri/src/*.cpp $(ROOT)/sw/ri/ri/src/*.h)
	$(MAKE) -C $(ROOT)/sw/ri BUILD=$(BUILD)/ri $@
$(TIGER)/%.o: $(EX)/07_tiger/%.c $(EX)/07_tiger/tiger.h
	@mkdir -p $(TIGER)
	$(CC) $(CFLAGS) -c $< -o $@
$(TIGER)/tiger_ri: $(TIGOBJ) $(RI_LIB)
	$(CC) -o $@ $^ -lm -lc++
$(TIGER)/tiger_cmodel: $(TIGOBJ) $(WRAP) $(OUT)/vg_core.o
	$(CC) -o $@ $^ -lm
$(TIGER)/tiger_rtl: $(TIGOBJ) $(WRAP) $(LIB)
	$(CC) -o $@ $^ $(LIBS)
tiger: $(TIGER)/tiger_ri $(TIGER)/tiger_cmodel $(TIGER)/tiger_rtl
	@python3 tiger.py $(TIGER) $(SIZE)

# ---- CTS, C model against RTL ------------------------------------------------------------------------
CTS    := $(ROOT)/sw/OpenVG-CTS/1.1_CTS/generation/source
CTSOBJ := $(patsubst $(CTS)/%.c,$(OUT)/gen/%.o,$(wildcard $(CTS)/*.c $(CTS)/util/*.c $(CTS)/functions/*.c) $(CTS)/adopter/native/native_null.c)
JOBS   ?= 0
BATCH  ?= 0
$(CTS)/adopter/native/native_null.c:
	@echo "sw/OpenVG-CTS is empty: run 'make cts-setup' first"; exit 2
$(OUT)/gen/%.o: $(CTS)/%.c
	@mkdir -p $(@D)
	$(CC) -std=gnu11 -w -O1 -DTEST_OPTION_VGU=1 -DEGL_STATIC_LIBRARY -DOPENVG_STATIC_LIBRARY -include sys/stat.h -include sys/types.h \
	    -DANSWER_DEFAULT_DIR=\"answer\" -DINFO_DEFAULT_DIR=\"info\" -I$(CTS) -I$(CTS)/adopter/native -I$(CTS)/adopter/platform \
	    -I$(ROOT)/sw/ri/ri/include -c $< -o $@
$(OUT)/gen_rtl: $(CTSOBJ) $(WRAP) $(LIB)
	$(CC) -o $@ $^ $(LIBS)
$(OUT)/gen_cmodel: $(CTSOBJ) $(WRAP) $(OUT)/vg_core.o
	$(CC) -o $@ $^ -lm
test: $(OUT)/gen_rtl $(OUT)/gen_cmodel
	@[ -n "$(TEST)" ] || { echo 'which test?  make test TEST=A10101 [CFG="1 6" or CFG=all]'; exit 2; }
	@python3 cts.py $(OUT) -t "$(TEST)" -c "$(or $(CFG),1)" -j $(JOBS) -b $(BATCH)
cts: $(OUT)/gen_rtl $(OUT)/gen_cmodel
	@python3 cts.py $(OUT) -t "$(TEST)" -c "$(CFG)" -j $(JOBS) -b $(BATCH)

N    ?= 40
SEED ?= 0
$(OUT)/scenes: $(CM)/cross_check.c $(LIB) $(WRAP)
	$(CC) $(CFLAGS) -o $@ $< $(WRAP) $(LIB) $(LIBS)
$(OUT)/fuzz: fuzz.c $(LIB)
	$(CC) $(CFLAGS) -o $@ $< $(LIB) $(LIBS)
$(OUT)/shapes: shapes.c $(LIB)
	$(CC) $(CFLAGS) -o $@ $< $(LIB) $(LIBS)
$(OUT)/cmdlist: cmdlist.c $(ROOT)/sw/driver/vg_drv.c $(wildcard $(ROOT)/sw/driver/*.h) $(OUT)/vg_cmodel.o $(LIB)
	$(CC) $(CFLAGS) -o $@ $< $(ROOT)/sw/driver/vg_drv.c $(OUT)/vg_cmodel.o $(LIB) $(LIBS)
$(OUT)/perf: perf.c $(LIB)
	$(CC) $(CFLAGS) -o $@ $< $(LIB) $(LIBS)
$(OUT)/perf_big: perf.c $(LIB)
	$(CC) $(CFLAGS) -DPERF_BIG -o $@ $< $(LIB) $(LIBS)
$(OUT)/ddr5_test: ddr5_test.cpp ddr5_check.h ddr5.h
	@mkdir -p $(OUT)
	$(CXX) -O2 -std=gnu++17 -Wall -Wextra -o $@ $<
ddr5_test: $(OUT)/ddr5_test
	@$(OUT)/ddr5_test
ddr5: ddr5_test $(OUT)/perf_big $(TIGER)/tiger_rtl
	@python3 ddr5.py $(OUT) $(TIGER)

# ---- Ramulator 2 as the memory (ramulator.cpp) ---------------------------------------------------------
RAM    := $(BUILD)/rtl/ramulator
RAMOBJ := $(RAM)/ramulator.o $(RAM)/lib.o
RAMCXX  = $(CXX) -O2 -std=c++20 -Wall -Wextra -I. -isystem $(RAM)/fix -isystem $(RAM)/src/src -DRAMULATOR_CFG='"$(RAM)"'
$(RAM)/lib.o: ramulator.sh ramulator_cfg.py
	@[ -f "$(RAMULATOR)/src/ramulator/base/base.h" ] || { echo 'make ramulator RAMULATOR=folder of Ramulator 2, see rtl/README.md'; exit 2; }
	@echo 'building Ramulator, half a minute'
	@./ramulator.sh "$(RAMULATOR)" $(RAM)
$(RAM)/ramulator.o: ramulator.cpp ddr5.h $(RAM)/lib.o
	$(RAMCXX) -c $< -o $@
$(OUT)/ramulator_test: ramulator_test.cpp ddr5_check.h ddr5.h $(RAMOBJ)
	@mkdir -p $(OUT)
	$(RAMCXX) -o $@ $< $(RAMOBJ)
$(OUT)/fuzz_ram: fuzz.c $(LIB) $(RAMOBJ)
	$(CC) $(CFLAGS) -o $@ $< $(RAMOBJ) $(LIB) $(LIBS)
$(OUT)/scenes_ram: $(CM)/cross_check.c $(LIB) $(WRAP) $(RAMOBJ)
	$(CC) $(CFLAGS) -o $@ $< $(WRAP) $(RAMOBJ) $(LIB) $(LIBS)
$(OUT)/perf_big_ram: perf.c $(LIB) $(RAMOBJ)
	$(CC) $(CFLAGS) -DPERF_BIG -o $@ $< $(RAMOBJ) $(LIB) $(LIBS)
$(TIGER)/tiger_rtl_ram: $(TIGOBJ) $(WRAP) $(LIB) $(RAMOBJ)
	$(CC) -o $@ $(TIGOBJ) $(WRAP) $(RAMOBJ) $(LIB) $(LIBS)
ramulator_test: $(OUT)/ramulator_test
	@$(OUT)/ramulator_test
ramulator_fuzz: $(OUT)/fuzz_ram $(OUT)/scenes_ram
	@./run.sh ramulator $(OUT) $(N) $(SEED)
ramulator: ramulator_test ramulator_fuzz $(OUT)/perf_big_ram $(TIGER)/tiger_rtl_ram
	@python3 ddr5.py $(OUT) $(TIGER) ramulator
tiles: $(OUT)/perf_big $(TIGER)/tiger_rtl
	@python3 ddr5.py $(OUT) $(TIGER) tiles
tiles_ramulator: $(OUT)/perf_big_ram $(TIGER)/tiger_rtl_ram
	@python3 ddr5.py $(OUT) $(TIGER) tiles_ramulator

perf shapes: %: $(OUT)/%
	@./run.sh $@ $(OUT)
scenes fuzz: %: $(OUT)/%
	@./run.sh $@ $(OUT) $(N) $(SEED)
overlap tiled: $(OUT)/fuzz $(OUT)/scenes $(OUT)/cmdlist
	@./run.sh $@ $(OUT) $(N) $(SEED)

configs:
	@./configs.sh $(BUILD) $(N) $(SEED)

.PHONY: all test cts examples freetype tiger scenes fuzz shapes overlap tiled perf ddr5 ddr5_test ramulator ramulator_test ramulator_fuzz tiles tiles_ramulator configs clean FORCE
clean:
	rm -rf $(BUILD)/rtl/ramulator $(BUILD)/rtl/cosim $(BUILD)/rtl/cosim_trace $(BUILD)/rtl/cosim_prof $(BUILD)/configs $(BUILD)/tiger $(BUILD)/tiger_prof
