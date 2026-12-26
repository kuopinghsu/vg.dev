# Tessara-VG – Top-level Makefile
#
# Targets:
#   make cts-setup       – get the Khronos conformance tests into sw/OpenVG-CTS (once, before the tests below)
#   make cmodel-gen      – generate CTS answer files (RI + cmodel)
#   make cmodel-compare  – compare all RI vs cmodel answers
#   make cmodel-report   – generate summary report
#   make cmodel-all      – full pipeline: gen + compare + report
#   make cts             – alias for cmodel-all
#   make rtl-test TEST=A10101  – run CTS tests on the RTL and the cmodel, answers must be identical
#   make rtl-cts         – the same with the whole CTS
#                          (BATCH=16, both: operations overlap, up to 16 in one command list;
#                          TILED=1, both: the RTL has its buffers in the tiled memory layout)
#                          (CHECKS=0, all RTL tests: without the assertions in the RTL, twice as fast)
#   make rtl-format      – format the RTL with Verible (options in .verible-format.flags)
#   make rtl-check       – lint the RTL, run its unit tests, examples and random tests
#   make rtl-ddr5        – check the DDR5 model, then compare rows and tiles with DDR5 memory on the RTL
#   make rtl-ramulator RAMULATOR=DIR  – the same with Ramulator 2 as the memory (rtl/README.md)
#   make rtl-tiles       – matrix: tiles of ten shapes on several memories; RAMULATOR=DIR adds DDR4 and LPDDR5
#   make freetype        – text from a font file through the FreeType adapter, on the cmodel (needs FreeType)
#   make rtl-freetype    – the same on the RTL; the picture must be that of the cmodel
#   make tiger           – draw the tiger with the RI, the cmodel and the RTL and compare the pictures
#   make rtl-configs     – random tests on other sizes of caches, FIFOs and edge store
#   make datasheet       – build docs/datasheet.pdf with Docker
#   make clean           – remove all build artefacts
#   make help            – show all targets

.PHONY: cts-setup cmodel-gen cmodel-compare cmodel-report cmodel-all cts rtl-test rtl-cts rtl-format rtl-check rtl-configs rtl-ddr5 rtl-ramulator rtl-tiles rtl-freetype freetype tiger datasheet clean help

cts-setup:
	@sh sw/scripts/cts_setup.sh

cmodel-gen:
	$(MAKE) -C sw/cmodel gen

cmodel-compare:
	$(MAKE) -C sw/cmodel compare

cmodel-report:
	$(MAKE) -C sw/cmodel report

cmodel-all cts:
	$(MAKE) -C sw/cmodel cts

# CTS on the SystemVerilog core (Verilator), compared byte for byte with the C model
# BATCH=16: the operations overlap, up to 16 in one command list
BATCH ?= 0
# TILED=1: the RTL has all its buffers in the tiled memory layout, 2: a random choice of them
TILED ?= 0
export TILED
RTLJ := -j$(shell sysctl -n hw.ncpu 2>/dev/null || nproc)
rtl-test:
	@$(MAKE) -s $(RTLJ) -C testbench/cosim test TEST="$(TEST)" CFG="$(CFG)" BATCH=$(BATCH)

rtl-cts:
	@$(MAKE) -s $(RTLJ) -C testbench/cosim cts TEST="$(TEST)" CFG="$(CFG)" BATCH=$(BATCH)

# VERIBLE_FORMAT=/path/to/verible-verilog-format if it isn't in PATH
VERIBLE_FORMAT ?= $(firstword $(shell command -v verible-verilog-format) $(wildcard $(HOME)/opt/verible/bin/verible-verilog-format) verible-verilog-format)
rtl-format:
	$(VERIBLE_FORMAT) --flagfile=.verible-format.flags --failsafe_success=false --inplace $(wildcard rtl/*.sv)

rtl-check:
	rtl/lint.sh
	$(MAKE) -C testbench/unit
	$(MAKE) -s $(RTLJ) -C testbench/cosim ddr5_test
	$(MAKE) -s $(RTLJ) -C testbench/cosim examples
	$(MAKE) -s $(RTLJ) -C testbench/cosim fuzz
	$(MAKE) -s $(RTLJ) -C testbench/cosim shapes
	$(MAKE) -s $(RTLJ) -C testbench/cosim scenes
	$(MAKE) -s $(RTLJ) -C testbench/cosim overlap
	$(MAKE) -s $(RTLJ) -C testbench/cosim tiled

# The same program on all three; pictures in build/tiger
SIZE ?= 512
tiger:
	@$(MAKE) -s $(RTLJ) -C testbench/cosim tiger SIZE="$(SIZE)"

# FreeType adapter (sw/driver/vg_ft.h); FT_CFLAGS, FT_LIBS and FONT: see sw/examples/freetype/freetype.mk
freetype:
	@$(MAKE) -C sw/examples freetype
rtl-freetype:
	@$(MAKE) -s $(RTLJ) -C testbench/cosim freetype

# DDR5 memory behind the AXI master of the RTL (testbench/cosim/ddr5.h)
rtl-ddr5:
	@$(MAKE) -s $(RTLJ) -C testbench/cosim ddr5

# The same with Ramulator 2 in DIR; RAMULATOR=DIR is needed only the first time
rtl-ramulator:
	@$(MAKE) -s $(RTLJ) -C testbench/cosim ramulator $(if $(RAMULATOR),RAMULATOR="$(abspath $(RAMULATOR))")

# Pictures cut into tiles of other shapes than those of the core, as the memory sees them
rtl-tiles:
	@$(MAKE) -s $(RTLJ) -C testbench/cosim $(if $(RAMULATOR),tiles_ramulator RAMULATOR="$(abspath $(RAMULATOR))",tiles)

rtl-configs:
	@$(MAKE) -s -C testbench/cosim configs

# The image contains asciidoctor-pdf (docs/Dockerfile); docs/ is mounted into the container
DOCKER ?= docker
datasheet: docs/datasheet.pdf
docs/datasheet.pdf: docs/datasheet.adoc docs/datasheet-theme.yml docs/Dockerfile $(wildcard docs/images/*.svg)
	$(DOCKER) build -q -t vg-docs docs
	$(DOCKER) run --rm --network none --user $$(id -u):$$(id -g) -v "$(CURDIR)/docs:/docs" vg-docs $(<F)

clean:
	$(MAKE) -C sw/cmodel clean
	$(MAKE) -C testbench/cosim clean
	$(MAKE) -C testbench/unit clean

help:
	@echo "Targets:"
	@echo "  make cts-setup       Get the Khronos conformance tests into sw/OpenVG-CTS, once"
	@echo "  make cmodel-gen      Generate CTS answer files (RI + cmodel)"
	@echo "  make cmodel-compare  Score cmodel answers with the official CTS limits (STRICT=1: identical bytes;"
	@echo "                       OFFICIAL=1: against the pictures of Khronos instead of those of the RI)"
	@echo "  make cmodel-report   Generate summary report"
	@echo "  make cmodel-all      Full pipeline: gen + compare + report"
	@echo "  make cts             Alias for cmodel-all"
	@echo "  make rtl-test TEST=A10101 [CFG=\"1 6\"]"
	@echo "                       Run CTS tests on the RTL (Verilator) and on the cmodel; the answer"
	@echo "                       files must be identical. TEST: IDs or beginnings of IDs (\"A1 G2\")."
	@echo "                       CFG: configs or all (default 1)"
	@echo "  make rtl-cts         The same with all tests on all configs (CFG=\"1 6\": only these)"
	@echo "                       BATCH=16, for both: operations overlap, up to 16 in one command list"
	@echo "                       TILED=1, for both: the RTL has its buffers in the tiled memory layout"
	@echo "                       CHECKS=0, for all RTL tests: without the assertions in the RTL, faster"
	@echo "  make rtl-format      Format the RTL with Verible, options in .verible-format.flags"
	@echo "  make rtl-check       Lint the RTL, run its unit tests, the examples and random tests"
	@echo "  make tiger [SIZE=512]"
	@echo "                       Draw the tiger with the RI, the cmodel and the RTL; the last two must"
	@echo "                       be identical. Pictures in build/tiger, side by side in compare.png"
	@echo "  make freetype [FONT=file.ttf]"
	@echo "                       Text from a font file through the FreeType adapter, on the cmodel;"
	@echo "                       needs FreeType. Pictures in build/examples/freetype"
	@echo "  make rtl-freetype    The same on the RTL; the picture must be identical"
	@echo "  make rtl-configs     Random tests on the RTL with other cache, FIFO and edge store sizes"
	@echo "  make rtl-ddr5        Check the DDR5 model, then compare rows and tiles with DDR5 memory"
	@echo "  make rtl-ramulator RAMULATOR=DIR"
	@echo "                       The same with Ramulator 2 in DIR as the memory, see rtl/README.md"
	@echo "  make rtl-tiles       Matrix of the times: tiles of ten shapes on four DDR5 memories;"
	@echo "                       with RAMULATOR=DIR also on DDR4 and LPDDR5"
	@echo "  make datasheet       Build docs/datasheet.pdf from docs/datasheet.adoc (needs Docker)"
	@echo "  make clean           Remove all build artefacts"
	@echo "  make help            Show this help"
