# vg.dev – Top-level Makefile
#
# Targets:
#   make cmodel-gen      – generate CTS answer files (RI + cmodel)
#   make cmodel-compare  – compare all RI vs cmodel answers
#   make cmodel-report   – generate summary report
#   make cmodel-all      – full pipeline: gen + compare + report
#   make cts             – alias for cmodel-all
#   make rtl-test TEST=A10101  – run CTS tests on the RTL and the cmodel, answers must be identical
#   make rtl-cts         – the same with the whole CTS
#   make rtl-check       – lint the RTL, run its unit tests, examples and random tests
#   make rtl-configs     – random tests on other sizes of caches, FIFOs and edge store
#   make datasheet       – build docs/datasheet.pdf with Docker
#   make clean           – remove all build artefacts
#   make help            – show all targets

.PHONY: cmodel-gen cmodel-compare cmodel-report cmodel-all cts rtl-test rtl-cts rtl-check rtl-configs datasheet clean help

cmodel-gen:
	$(MAKE) -C sw/cmodel gen

cmodel-compare:
	$(MAKE) -C sw/cmodel compare

cmodel-report:
	$(MAKE) -C sw/cmodel report

cmodel-all cts:
	$(MAKE) -C sw/cmodel cts

# CTS on the SystemVerilog core (Verilator), compared byte for byte with the C model
RTLJ := -j$(shell sysctl -n hw.ncpu 2>/dev/null || nproc)
rtl-test:
	@$(MAKE) -s $(RTLJ) -C testbench/cosim test TEST="$(TEST)" CFG="$(CFG)"

rtl-cts:
	@$(MAKE) -s $(RTLJ) -C testbench/cosim cts TEST="$(TEST)" CFG="$(CFG)"

rtl-check:
	rtl/lint.sh
	$(MAKE) -C testbench/unit
	$(MAKE) -s $(RTLJ) -C testbench/cosim examples
	$(MAKE) -s $(RTLJ) -C testbench/cosim fuzz
	$(MAKE) -s $(RTLJ) -C testbench/cosim scenes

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
	@echo "  make cmodel-gen      Generate CTS answer files (RI + cmodel)"
	@echo "  make cmodel-compare  Score cmodel answers with the official CTS limits (STRICT=1: identical bytes)"
	@echo "  make cmodel-report   Generate summary report"
	@echo "  make cmodel-all      Full pipeline: gen + compare + report"
	@echo "  make cts             Alias for cmodel-all"
	@echo "  make rtl-test TEST=A10101 [CFG=\"1 6\"]"
	@echo "                       Run CTS tests on the RTL (Verilator) and on the cmodel; the answer"
	@echo "                       files must be identical. TEST: IDs or beginnings of IDs (\"A1 G2\")."
	@echo "                       CFG: configs or all (default 1)"
	@echo "  make rtl-cts         The same with all tests on all configs (CFG=\"1 6\": only these)"
	@echo "  make rtl-check       Lint the RTL, run its unit tests, the examples and random tests"
	@echo "  make rtl-configs     Random tests on the RTL with other cache, FIFO and edge store sizes"
	@echo "  make datasheet       Build docs/datasheet.pdf from docs/datasheet.adoc (needs Docker)"
	@echo "  make clean           Remove all build artefacts"
	@echo "  make help            Show this help"
