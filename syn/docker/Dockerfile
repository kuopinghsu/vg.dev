# Tools and process kit for syn/: 45 nm, open source only.
#
#   target pnr       Yosys + slang, OpenROAD, OpenSTA, KLayout (LibreLane image) and the
#                    Nangate 45 nm Open Cell Library with the FreePDK45 DRC rules
#   target openram   OpenRAM with its FreePDK45 kit, ngspice
#
# "make -C syn docker" builds both.  All versions are fixed.
ARG LIBRELANE=ghcr.io/librelane/librelane:3.0.4

# ---- sources: only the folders that are needed ---------------------------------------------------
FROM debian:trixie-slim AS fetch
ARG ORFS=6db8d4d4e61e09480e439870b1e083476d0304ad
ARG OPENRAM=2f7b3866418ac1ce17ad959207a1489033d8c577
RUN apt-get update \
 && apt-get install -y --no-install-recommends git ca-certificates \
 && rm -rf /var/lib/apt/lists/*
RUN git init -q /orfs && cd /orfs \
 && git remote add origin https://github.com/The-OpenROAD-Project/OpenROAD-flow-scripts.git \
 && git sparse-checkout set --no-cone /flow/platforms/nangate45/ /flow/util/ /LICENSE \
 && git fetch -q --depth 1 --filter=blob:none origin $ORFS && git checkout -q FETCH_HEAD && rm -rf .git
RUN git init -q /openram && cd /openram \
 && git remote add origin https://github.com/VLSIDA/OpenRAM.git \
 && git sparse-checkout set --no-cone /compiler/ /technology/freepdk45/ '/*' '!/docs/' '!/macros/' '!/images/' '!/technology/s*' \
 && git fetch -q --depth 1 --filter=blob:none origin $OPENRAM && git checkout -q FETCH_HEAD && rm -rf .git

# ---- SRAM compiler ---------------------------------------------------------------------------------
FROM debian:trixie-slim AS openram
RUN apt-get update \
 && apt-get install -y --no-install-recommends python3 python3-numpy python3-scipy python3-sklearn ngspice git \
 && rm -rf /var/lib/apt/lists/*
COPY --from=fetch /openram /openram
ENV OPENRAM_HOME=/openram/compiler OPENRAM_TECH=/openram/technology PYTHONPATH=/openram/compiler:/openram PYTHONDONTWRITEBYTECODE=1
WORKDIR /syn

# ---- synthesis, place and route, DRC ----------------------------------------------------------------
FROM ${LIBRELANE} AS pnr
COPY --from=fetch /orfs/flow/platforms/nangate45 /pdk/nangate45
COPY --from=fetch /orfs/flow/util /pdk/util
ENV PDK=/pdk/nangate45
WORKDIR /syn
