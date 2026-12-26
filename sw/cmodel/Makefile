# sw/cmodel/Makefile – build the C-model library and run CTS compliance tests.
#
# Stage targets (run independently, resume from any stage):
#   make gen         – build generators + run RI and cmodel answer generation
#   make compare     – score the cmodel answers with the Khronos report tool, using the
#                      RI answers as reference (all tests, no exit on mismatch)
#                      STRICT=1: require identical bytes instead of the CTS limits
#                      OFFICIAL=1: against the pictures that Khronos publishes with the CTS; those for
#                      anti-aliasing were made without it, so that the RI fails there, too
#   make report      – generate summary report only (no re-compare)
#   make cts         – full pipeline: gen + compare + report
#
# Filtering (combine with any stage target):
#   TEST=A10101      – only generate/compare test A10101
#   GROUP=G          – only tests in group G (e.g. GROUP=G3)
#   PATTERN=gradient – only tests whose path contains "gradient"
#
# Other targets:
#   make              – build cmodel library only (runs rtl-check first)
#   make rtl-check    – check that vg_core.c is integer-only and self-contained
#   make width-check  – run the CTS and check every declared signal width in vg_core.c
#   make cross-check  – draw random scenes with the RI and the cmodel and compare the pixels
#   make clean      – remove build artefacts
#   make help         – show all targets

ROOT     := $(abspath ../..)
BUILD    ?= $(ROOT)/build

CM_SRCS  := vg_core.c vg_cmodel.c vg_image.c vg_path.c vg_openvg.c
CM_OBJS  := $(patsubst %.c,$(BUILD)/cmodel/%.o,$(CM_SRCS))
CM_LIB   := $(BUILD)/cmodel/libcmodel.a

RI_INC   := $(ROOT)/sw/ri/ri/include
RI_LIB   ?= $(BUILD)/ri/libOpenVG.a
DRIVER   := $(ROOT)/sw/driver

CC       := gcc
CFLAGS   := -O2 -std=c11 -Wall -w \
            -I$(ROOT)/sw/cmodel -I$(DRIVER) -I$(RI_INC) \
            -DOPENVG_STATIC_LIBRARY -DEGL_STATIC_LIBRARY -D_GNU_SOURCE

SCORER   := $(BUILD)/cts/scorer
COMPARE  := python3 $(ROOT)/sw/scripts/compare_all.py --list $(BUILD)/cts/byte_differences.txt \
            $(if $(STRICT),,--report $(SCORER) --info $(BUILD)/cts/ri/info/config.inf --work $(BUILD)/cts $(if $(OFFICIAL),--official))
REPORT   := $(BUILD)/cts/report.txt
RI_ANS   := $(BUILD)/cts/ri/answer
CM_ANS   := $(BUILD)/cts/cmodel/answer
RI_LOG   := $(BUILD)/cts/ri.log
CM_LOG   := $(BUILD)/cts/cmodel.log

.PHONY: all rtl-check width-check cross-check gen compare report cts clean help dirs

# ---------------------------------------------------------------------------
# Default: build the cmodel static library
# ---------------------------------------------------------------------------
all: $(CM_LIB)

# Check that the core still follows the RTL rules (integer only, no malloc/libm)
rtl-check:
	./rtl_check.sh

# Random scenes: one program, linked with the RI and with the cmodel
CROSS_DIR := $(BUILD)/cmodel/cross
CROSS_N   ?= 600
cross-check: $(CM_LIB) $(RI_LIB)
	@mkdir -p $(CROSS_DIR)
	$(CC) $(CFLAGS) -c cross_check.c -o $(CROSS_DIR)/scenes.o
	$(CC) $(CROSS_DIR)/scenes.o $(RI_LIB) -lm -lstdc++ -o $(CROSS_DIR)/ri
	$(CC) $(CROSS_DIR)/scenes.o $(CM_LIB) -lm -o $(CROSS_DIR)/cmodel
	@cd $(CROSS_DIR) && for s in 1 4; do for p in ri cmodel; do ./$$p $$p$$s.bin $(CROSS_N) $$s > $$p$$s.log & done; done; wait
	@for s in 1 4; do echo "samples per pixel: $$s"; \
	    python3 cross_check.py $(CROSS_DIR)/ri$$s.bin $(CROSS_DIR)/cmodel$$s.bin || exit 1; done

# Run the CTS on one config per surface type and measure every SIG() in vg_core.c
WIDTH_CFGS := 1 6 11 21
WIDTH_DIR  := $(BUILD)/cts/width
width-check:
	$(MAKE) -C $(ROOT)/sw/scripts cmodel BUILD=$(WIDTH_DIR) CM_EXTRA="-O2 -DVG_WIDTH_CHECK $(CURDIR)/width_check.c"
	@cd $(WIDTH_DIR)/cts/cmodel && for c in $(WIDTH_CFGS); do \
	    VG_WIDTH_LOG=$(WIDTH_DIR)/widths_$$c.txt ./generator -c $$c > gen_$$c.log 2>&1 & done; wait
	@python3 width_report.py $(WIDTH_CFGS:%=$(WIDTH_DIR)/widths_%.txt)

$(CM_LIB): | rtl-check

$(BUILD)/cmodel/%.o: %.c $(wildcard *.h) $(wildcard $(DRIVER)/*.h) | $(BUILD)/cmodel
	$(CC) $(CFLAGS) -c $< -o $@

$(CM_LIB): $(CM_OBJS)
	ar rcs $@ $^

$(BUILD)/cmodel $(BUILD)/cts $(BUILD)/cts/ri $(BUILD)/cts/cmodel:
	mkdir -p $@

dirs: $(BUILD)/cts/ri $(BUILD)/cts/cmodel

# ---------------------------------------------------------------------------
# Stage 1: Generate answer files (RI + cmodel)
# ---------------------------------------------------------------------------
$(BUILD)/ri/libOpenVG.a:
	$(MAKE) -C $(ROOT)/sw/ri BUILD=$(BUILD)/ri

$(BUILD)/cts/ri/generator $(BUILD)/cts/cmodel/generator: $(BUILD)/ri/libOpenVG.a
	$(MAKE) -C $(ROOT)/sw/scripts BUILD=$(BUILD) RI_LIB=$(RI_LIB)

gen: $(BUILD)/cts/ri/generator $(BUILD)/cts/cmodel/generator
	@echo "=== Running RI generator ==="
	cd $(BUILD)/cts/ri && ./generator 2>&1 | awk '/Config : #|Succeeded|Skipped|does not support|EXIT/{print;fflush()}' | tee $(RI_LOG) &
	@echo "=== Running cmodel generator ==="
	cd $(BUILD)/cts/cmodel && ./generator 2>&1 | awk '/Config : #|Succeeded|Skipped|does not support|overflow|exceed|EXIT/{print;fflush()}' | tee $(CM_LOG) &
	@wait
	@echo "=== Generation complete ==="
	@echo "RI answers:  $$(find $(RI_ANS) -type f 2>/dev/null | wc -l | tr -d ' ') files"
	@echo "CM answers:  $$(find $(CM_ANS) -type f 2>/dev/null | wc -l | tr -d ' ') files"

# ---------------------------------------------------------------------------
# Stage 2: Compare all answer files (never exit on mismatch)
# ---------------------------------------------------------------------------
$(SCORER):
	$(MAKE) -C $(ROOT)/sw/scripts scorer BUILD=$(BUILD)

compare: $(SCORER)
	@echo "=== Comparing RI vs cmodel ==="
	@$(COMPARE) $(RI_ANS) $(CM_ANS) || true
	@echo "=== Compare complete ==="

# ---------------------------------------------------------------------------
# Stage 3: Generate summary report (reads existing comparison output)
# ---------------------------------------------------------------------------
report: $(SCORER)
	@echo "=== Generating report ==="
	@echo "CTS Test Report"                            > $(REPORT)
	@echo "========================================"  >> $(REPORT)
	@echo "Date: $$(date)"                            >> $(REPORT)
	@echo ""                                         >> $(REPORT)
	@$(COMPARE) $(RI_ANS) $(CM_ANS) >> $(REPORT) 2>&1 || true
	@echo ""                                         >> $(REPORT)
	@echo "--- RI generator log ---"                 >> $(REPORT)
	@cat $(RI_LOG) 2>/dev/null >> $(REPORT) || true
	@echo ""                                         >> $(REPORT)
	@echo "--- cmodel generator log ---"             >> $(REPORT)
	@cat $(CM_LOG) 2>/dev/null >> $(REPORT) || true
	@echo ""                                         >> $(REPORT)
	@echo "Report saved to: $(REPORT)"
	@cat $(REPORT)

# ---------------------------------------------------------------------------
# Full pipeline: generate + compare + report
# ---------------------------------------------------------------------------
cts: gen compare report

# ---------------------------------------------------------------------------
# Clean
# ---------------------------------------------------------------------------
clean:
	rm -rf $(BUILD)/cmodel $(BUILD)/cts

# ---------------------------------------------------------------------------
# Help
# ---------------------------------------------------------------------------
help:
	@echo "Targets:"
	@echo "  make              Build cmodel library"
	@echo "  make gen          Generate CTS answer files (RI + cmodel)"
	@echo "  make compare      Score cmodel answers with the official CTS limits (STRICT=1: identical bytes;"
	@echo "                    OFFICIAL=1: against the pictures of Khronos instead of those of the RI)"
	@echo "  make report       Generate summary report"
	@echo "  make cts          Full pipeline: gen + compare + report"
	@echo "  make rtl-check    Check that the core is integer-only and self-contained"
	@echo "  make width-check  Run the CTS and check the signal widths of the core"
	@echo "  make cross-check  Compare random scenes with the RI, pixel by pixel"
	@echo "  make clean        Remove build artefacts"
	@echo ""
	@echo "Filtering (combine with gen/compare/report/cts):"
	@echo "  TEST=A10101       Only test A10101"
	@echo "  GROUP=G           Only group G (e.g. GROUP=G3)"
	@echo "  PATTERN=gradient  Only tests matching 'gradient'"
	@echo ""
	@echo "Examples:"
	@echo "  make gen TEST=A10101    Generate only test A10101"
	@echo "  make compare GROUP=G   Compare only group G tests"
	@echo "  make cts               Full pipeline"
