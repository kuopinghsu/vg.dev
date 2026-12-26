# sw/scripts/Makefile – build the CTS answer-file generators for both RI and cmodel.
# The tests come unchanged from https://github.com/KhronosGroup/OpenVG-CTS, folder 1.1_CTS, linked as sw/OpenVG-CTS.
#
# Usage (invoked by sw/Makefile):
#   make -C scripts BUILD=<root>/build RI_LIB=<root>/build/ri/libOpenVG.a
#
# Produces:
#   $(BUILD)/cts/ri/generator      – runs CTS against the RI OpenVG library
#   $(BUILD)/cts/cmodel/generator  – runs CTS against the cmodel wrapper
#
# After building, run each generator to produce answer files:
#   $(BUILD)/cts/ri/generator
#   $(BUILD)/cts/cmodel/generator
# Answer files land in $(BUILD)/cts/ri/answer/ and $(BUILD)/cts/cmodel/answer/

# ---- Paths -----------------------------------------------------------------

ROOT     := $(abspath ../..)
BUILD    ?= $(ROOT)/build
RI_LIB   ?= $(ROOT)/build/ri/libOpenVG.a

CTS      := $(ROOT)/sw/OpenVG-CTS/1.1_CTS
CTS_SRC  := $(CTS)/generation/source
NATIVE   := $(CTS_SRC)/adopter/native/native_null.c

RI_INC   := $(ROOT)/sw/ri/ri/include
CM_DIR   := $(ROOT)/sw/cmodel
CM_INC   := $(CM_DIR) $(ROOT)/sw/driver $(RI_INC)

RI_BUILD  := $(BUILD)/cts/ri
CM_BUILD  := $(BUILD)/cts/cmodel

# ---- Source lists ----------------------------------------------------------

# All .c files in generation/source root + util/ + functions/ (glob-safe make)
CTS_CORE  := $(wildcard $(CTS_SRC)/*.c) \
             $(wildcard $(CTS_SRC)/util/*.c) \
             $(wildcard $(CTS_SRC)/functions/*.c)

RI_SRCS  := $(NATIVE) $(CTS_CORE)
CM_SRCS  := $(NATIVE) $(CTS_CORE) \
             $(CM_DIR)/vg_core.c \
             $(CM_DIR)/vg_cmodel.c \
             $(CM_DIR)/vg_image.c \
             $(CM_DIR)/vg_path.c \
             $(CM_DIR)/vg_openvg.c

# ---- Compiler flags --------------------------------------------------------

CC       := gcc
# -std: the tests declare functions without their parameters, which C23 no longer allows
CFLAGS_COMMON := \
    -std=gnu11 \
    -DTEST_OPTION_VGU=1 \
    -DEGL_STATIC_LIBRARY \
    -I$(CTS_SRC) \
    -I$(CTS_SRC)/adopter/native \
    -I$(CTS_SRC)/adopter/platform \
    -include sys/stat.h \
    -include sys/types.h \
    -w

RI_CFLAGS := $(CFLAGS_COMMON) \
    -DANSWER_DEFAULT_DIR=\"$(RI_BUILD)/answer\" \
    -DINFO_DEFAULT_DIR=\"$(RI_BUILD)/info\" \
    -I$(RI_INC)

CM_CFLAGS := $(CFLAGS_COMMON) \
    -DANSWER_DEFAULT_DIR=\"$(CM_BUILD)/answer\" \
    -DINFO_DEFAULT_DIR=\"$(CM_BUILD)/info\" \
    $(addprefix -I,$(CM_INC))

# ---- Targets ---------------------------------------------------------------

.PHONY: all ri cmodel clean

all: ri cmodel

# only runs if the file is not there
$(NATIVE):
	@echo "sw/OpenVG-CTS is empty: run 'make cts-setup' first"; exit 2

ri: $(RI_BUILD)/generator

cmodel: $(CM_BUILD)/generator

$(RI_BUILD)/generator: $(RI_SRCS) $(RI_LIB)
	@mkdir -p $(RI_BUILD)/answer $(RI_BUILD)/info
	$(CC) $(RI_CFLAGS) $(RI_SRCS) $(RI_LIB) -lstdc++ -lm -o $@

$(CM_BUILD)/generator: $(CM_SRCS)
	@mkdir -p $(CM_BUILD)/answer $(CM_BUILD)/info
	$(CC) $(CM_CFLAGS) $(CM_EXTRA) $(CM_SRCS) -lm -o $@

# ---- Khronos report tool (scores answers against the rating tables) --------

REP_SRC   := $(CTS)/report/source
REP_SRCS  := $(wildcard $(REP_SRC)/*.c) $(wildcard $(REP_SRC)/util/*.c) $(wildcard $(REP_SRC)/functions/*.c)

.PHONY: scorer

scorer: $(BUILD)/cts/scorer

# The folders are relative: compare_all.py runs the tool in a folder of its own.
$(BUILD)/cts/scorer: $(REP_SRCS)
	@mkdir -p $(@D)
	$(CC) -std=gnu89 -O1 -w -DTEST_OPTION_VGU=1 -DANSWER_DEFAULT_DIR=\"answer\" -DINFO_DEFAULT_DIR=\"info\" \
	    -DREFERENCE_DEFAULT_DIR=\"reference\" -I$(REP_SRC) $(REP_SRCS) -lm -o $@

# ---- Run targets (generate answer files) -----------------------------------

.PHONY: run run-ri run-cmodel

run: run-ri run-cmodel

run-ri: $(RI_BUILD)/generator
	cd $(RI_BUILD) && ./generator

run-cmodel: $(CM_BUILD)/generator
	cd $(CM_BUILD) && ./generator

# ---- Compare results -------------------------------------------------------

.PHONY: compare

compare: run
	@echo "Comparing RI vs cmodel answer files..."
	@python3 $(ROOT)/sw/examples/compare.py $(RI_BUILD)/answer $(CM_BUILD)/answer 2>/dev/null || \
	 python3 $(CURDIR)/compare_cts.py $(RI_BUILD)/answer $(CM_BUILD)/answer

# ---- Clean -----------------------------------------------------------------

clean:
	rm -rf $(BUILD)/cts
