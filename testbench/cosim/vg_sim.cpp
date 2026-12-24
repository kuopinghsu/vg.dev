/*
 * vg_sim.cpp - the Verilated RTL behind the interface of vg_core.c.
 *
 * A program linked with this file instead of vg_core.c draws with the RTL: every
 * vgc_draw(), vgc_clear() and vgc_resolve() writes the changed registers over
 * AXI4-Lite, starts the core, serves its AXI4 master from host memory and waits for
 * the interrupt.  Unless VG_SIM_CHECK=0, the C core draws the same thing into a copy
 * of the surface, and the results must be identical.
 *
 * Environment:
 *   VG_SIM_CHECK=0     no comparison with the C core
 *   VG_SIM_LATENCY=n   clocks from a read request to its first data beat (default 40)
 *   VG_SIM_STALL=n     1..100: every bus channel pauses in n % of the clocks; read data of
 *                      different IDs is interleaved
 *   VG_SIM_NOCACHE=1   switch the texture cache off
 *   VG_SIM_ALIAS=1     write the packed colour, ramp and scissor registers where possible and
 *                      read registers back
 *   VG_SIM_RESET=n     1..100: in n % of the operations rst_n goes low in the middle of the draw, at
 *                      any phase of the clock; the coverage buffer is cleared and the operation done again
 *   VG_SIM_BUSERR=n    1..100: in n % of the operations the memory answers with SLVERR or DECERR; the core
 *                      must stop, finish its transactions and interrupt; then the operation is done again.
 *                      VG_SIM_RQD, VG_SIM_WQD: depth of the FIFOs, if the parameters RQD, WQD are changed
 *   VG_SIM_STATS=file  one line per operation: what it was, clocks, pixels, cache, bus use
 *                      (with PROF=1 at build time also the states and waits of the units)
 *   VG_SIM_TRACE=file  VCD of the operation VG_SIM_TRACE_OP (default 0), needs TRACE=1 at build time
 */
#include "Vvg_top.h"
#include "verilated.h"
#ifdef VG_TRACE
#include "verilated_vcd_c.h"
#endif
#ifdef VG_PROF
#include "Vvg_top___024root.h"
#endif
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <vector>
extern "C" {
#include "vg_core.h"
int ref_draw(vg_core_t *), ref_resume(vg_core_t *), ref_clear(vg_core_t *), ref_resolve(vg_core_t *);
extern unsigned long ref_pixels;
}

namespace {
enum op_e { OP_DRAW, OP_CLEAR, OP_RESOLVE };
const char *const op_name[] = { "draw", "clear", "resolve" };
long env(const char *n, long d) { const char *s = getenv(n); return s && *s ? atol(s) : d; }

struct window_t { uint32_t bus; uint8_t *host; size_t size; bool write; const char *name; };
struct burst_t { uint64_t t; uint32_t id; int beat, beats; uint8_t d[128]; };
struct wreq_t { uint32_t addr, id; int beats; };
struct wdone_t { uint64_t t; uint32_t id, addr; int beats; uint8_t d[64], s[64]; };

struct sim_t {
    VerilatedContext ctx;
    Vvg_top t;
    uint64_t now = 0;
    long check = env("VG_SIM_CHECK", 1), lat = env("VG_SIM_LATENCY", 40), stall = env("VG_SIM_STALL", 0), nocache = env("VG_SIM_NOCACHE", 0), cut = env("VG_SIM_RESET", 0), buserr = env("VG_SIM_BUSERR", 0);
    FILE *stats = getenv("VG_SIM_STATS") ? fopen(getenv("VG_SIM_STATS"), "w") : nullptr;
    std::vector<window_t> win;
    uint32_t next_bus = 0;
    std::vector<uint32_t> shadow = std::vector<uint32_t>(0x4080 / 4, 0), known = std::vector<uint32_t>(0x4080 / 4, 0);
    std::deque<burst_t> rd;
    std::deque<wreq_t> aw;
    std::deque<wdone_t> wr;
    wdone_t cur; int cur_n = 0;
    uint64_t rb[8] = { 0 }, wbeats = 0, rbeats = 0, tbeats = 0, lastr = 0;
    uint8_t *ebuf = nullptr;
    long op = 0, bad = 0;
    uint64_t busy_clocks = 0;
    bool alias = env("VG_SIM_ALIAS", 0);
    long aliases = 0, reads = 0, resets = 0;
    // VG_SIM_BUSERR: each response is an error with a probability of 1 / err_n (0: never)
    long err_n = 0, err_kind = 0, err_seen = 0, errs = 0, err_rd = 0, err_wr = 0, after_ar = 0, after_aw = 0;
    uint64_t err_t = 0, err_max = 0;
    bool fail(int write) {                          // answer this beat or write with an error?
        if (!err_n || (err_kind == 1 && write) || (err_kind == 2 && !write) || rand() % err_n) return false;
        if (!err_seen++) { err_t = now; after_ar = after_aw = 0; (write ? err_wr : err_rd)++; }
        return true;
    }
    uint32_t rs = 1;
#ifdef VG_TRACE
    VerilatedVcdC *vcd = nullptr;
#endif
    vg_core_t ref;                                  // C core that runs next to the RTL
    std::vector<uint8_t> copy_s;
    std::vector<uint32_t> copy_c;

    sim_t() : ctx(), t(&ctx) {
        memset(&ref, 0, sizeof ref);
        ref.cx0 = ref.cy0 = INT32_MAX;
        ref.edge = (vgc_edge_t *)malloc(sizeof(vgc_edge_t) * VG_MAX_EDGES);
        ref.tile_head = (uint32_t *)malloc(4 * ((size_t)(VG_MAX_DIM / VG_TILE_W) * (VG_MAX_DIM / VG_TILE_H) + 2));
        ebuf = (uint8_t *)calloc(VG_MAX_EDGES + 64, 32);
        t.rst_n = 0; t.clk = 0; t.eval(); t.clk = 1; t.eval(); t.clk = 0; t.eval(); t.rst_n = 1;
        t.s_bready = 1; t.s_rready = 1; t.s_wstrb = 15;
        reset_values();
    }
    void reset_values() {
        // Registers that already hold the wanted value are not written, so the reset values are tested too.
        // The ramp table is a RAM without reset.
        const uint32_t one = 0x3F800000u;
        std::fill(shadow.begin(), shadow.end(), 0); std::fill(known.begin(), known.end(), 0);
        for (uint32_t a = 0; a < 0x2000; a += 4) known[a / 4] = 1;
        for (uint32_t a : { VG_REG_MATRIX_SX, VG_REG_MATRIX_SY, VG_REG_PATH_SCALE, VG_REG_FILL_COLOR_A_F }) shadow[a / 4] = one;
        for (int u = 0; u < 2; u++) { for (int i = 0; i < 9; i += 4) shadow[VG_REG_TEX(u, VG_TEX_MATRIX(i)) / 4] = one; shadow[VG_REG_TEX(u, VG_TEX_LEVELS) / 4] = 1; }
        shadow[VG_REG_SURF_PIXBITS / 4] = VG_PIXBITS(8, 8, 8, 8, 0, 5, VG_PIX_SRGB); shadow[VG_REG_SURF_PIXSHIFT / 4] = VG_PIXSHIFT(24, 16, 8, 0);
        shadow[VG_REG_SURF_SAMPLES / 4] = 1; shadow[VG_REG_SCISSOR_COUNT / 4] = 1; shadow[VG_REG_MASK_BITS / 4] = 8;
        shadow[VG_REG_BLEND_MODE / 4] = VG_REG_BLEND_SRC_OVER; shadow[VG_REG_AA_SAMPLES / 4] = VG_AA_8X; shadow[VG_REG_CRAMP_COUNT / 4] = 2;
    }
    ~sim_t() {
        if (stats) fclose(stats);
        fprintf(stderr, "vg_sim: %ld operations on the RTL, %llu clocks\n", op, (unsigned long long)busy_clocks);
        if (cut) fprintf(stderr, "vg_sim: %ld resets during an operation\n", resets);
        if (buserr) fprintf(stderr, "vg_sim: %ld operations stopped by a bus error (%ld read, %ld write), longest stop %llu clocks\n", errs, err_rd, err_wr, (unsigned long long)err_max);
        if (alias) fprintf(stderr, "vg_sim: %ld writes to packed registers, %ld registers read back\n", aliases, reads);
        if (check && op) fprintf(stderr, "vg_sim: %ld operations compared with the C core, %ld different\n", op, bad);
        t.final();
    }
    bool pause() { if (!stall) return false; rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return (long)(rs >> 8) % 100 < stall; }

    // ---- memory ------------------------------------------------------------------------------------
    uint32_t map(const void *lo, size_t size, bool write, const char *name) {
        uint8_t *p = (uint8_t *)lo;
        uint32_t bus = next_bus + (uint32_t)((uintptr_t)p & 63);
        next_bus = (uint32_t)(((uint64_t)bus + size + 191) & ~63ull);
        win.push_back({ bus, p, size, write, name });
        return bus;
    }
    // rows of `bytes` bytes; returns the bus address of row 0
    uint32_t map_rows(const void *row0, int32_t stride, long h, size_t bytes, bool write, const char *name) {
        if (!row0 || h <= 0 || bytes == 0) return 0;
        int64_t first = stride < 0 ? (int64_t)stride * (h - 1) : 0, span = (int64_t)(stride < 0 ? -(int64_t)stride : stride) * (h - 1);
        return (uint32_t)(map((const uint8_t *)row0 + first, (size_t)span + bytes, write, name) - first);
    }
    window_t *find(uint32_t a) {
        static size_t last = 0;
        if (last < win.size() && a - win[last].bus < win[last].size) return &win[last];
        for (size_t i = 0; i < win.size(); i++) if (a - win[i].bus < win[i].size) { last = i; return &win[i]; }
        return nullptr;
    }
    void mem_read(uint32_t a, uint8_t *d, int n) {
        for (int i = 0; i < n;) {
            window_t *w = find(a + i);
            if (!w) { d[i] = (uint8_t)(0xA5 ^ (a + i) ^ op); i++; continue; }      // not allocated: rubbish
            size_t k = w->size - (a + i - w->bus);
            if (k > (size_t)(n - i)) k = n - i;
            memcpy(d + i, w->host + (a + i - w->bus), k);
            i += (int)k;
        }
    }
    void mem_write(uint32_t a, const uint8_t *d, const uint8_t *s, int n) {
        for (int i = 0; i < n; i++) if (s[i]) {
            window_t *w = find(a + i);
            if (!w || !w->write) { fprintf(stderr, "vg_sim: operation %ld writes to %s address %08x\n", op, w ? w->name : "an unmapped", a + i); abort(); }
            w->host[a + i - w->bus] = d[i];
        }
    }

#ifdef VG_PROF
    // ---- where the clocks go: edge store states, and who waits for whom -------------------------------
    uint64_t prof[32];
    void sample() {
        auto *r = t.rootp;
#define SIG(n) r->vg_top__DOT__u_core__DOT__##n
        prof[SIG(u_til__DOT__st) & 15]++;
        prof[16] += SIG(j_v) && !SIG(j_r); prof[17] += SIG(e_v) && !SIG(e_r); prof[18] += SIG(e_v) && SIG(e_r);
        prof[19] += SIG(op_v) && !SIG(op_r); prof[20] += SIG(op_v) && SIG(op_r); prof[21] += SIG(rc_v) && !SIG(rc_r);
        prof[22] += SIG(cs) == 3; prof[23] += t.m_wvalid; prof[24] += t.m_rvalid; prof[25] += SIG(j_v) && SIG(j_r); prof[26] += SIG(u_rop__DOT__l_v);
        // blend unit: why an operation waits
        if (SIG(u_rop__DOT__i_v)) {
            bool hit = SIG(u_rop__DOT__hit);
            prof[27] += !SIG(u_rop__DOT__f_r);
            prof[28] += SIG(u_rop__DOT__f_r) && !hit && SIG(u_rop__DOT__used) == 32;
            prof[29] += SIG(u_rop__DOT__f_r) && SIG(u_rop__DOT__need) && SIG(u_rop__DOT__wbusy);
            prof[30] += SIG(u_rop__DOT__f_r) && hit && !SIG(u_rop__DOT__ok);
        }
        prof[31] += SIG(u_rop__DOT__h_v) && !SIG(u_rop__DOT__h_ok);
    }
    void print_prof() {
        static const char *const st[] = { "fill", "dump", "spill", "flush", "check", "win", "abort", "band", "setup", "sweep", "fb", "next", "done" };
        fprintf(stats, "   edge store:");
        for (int i = 0; i < 13; i++) if (prof[i]) fprintf(stats, " %s %llu", st[i], (unsigned long long)prof[i]);
        fprintf(stats, "\n   front end: %llu edges, waits %llu; raster: %llu jobs, tiler waits %llu, raster waits %llu; blend: %llu ops, %llu jobs, waits %llu (queue full %llu, no line free %llu, line being written %llu, older shape %llu), queue waits for memory %llu; flush %llu; beats read %llu written %llu\n",
            (unsigned long long)prof[18], (unsigned long long)prof[17], (unsigned long long)prof[25], (unsigned long long)prof[16], (unsigned long long)prof[21],
            (unsigned long long)prof[20], (unsigned long long)prof[26], (unsigned long long)prof[19], (unsigned long long)prof[27], (unsigned long long)prof[28], (unsigned long long)prof[29], (unsigned long long)prof[30], (unsigned long long)prof[31], (unsigned long long)prof[22], (unsigned long long)prof[24], (unsigned long long)prof[23]);
    }
#endif

    // ---- one clock --------------------------------------------------------------------------------------
    // Reads see memory as it is when the request is accepted and writes arrive with their
    // response: the least favourable order the bus allows.
    void tick() {
        static size_t pick = 0;
        t.clk = 0;
        t.m_arready = !pause(); t.m_awready = !pause(); t.m_wready = !pause();
        bool rv = !rd.empty() && rd.front().t <= now && !pause();
        pick = 0;
        if (rv && stall) {                           // another ID may overtake
            size_t n = 1; while (n < rd.size() && n < 6 && rd[n].t <= now) n++;
            pick = rs % n;
            for (size_t i = 0; i < pick; i++) if (rd[i].id == rd[pick].id) { pick = i; break; }
        }
        t.m_rvalid = rv;
        if (rv) { burst_t &b = rd[pick]; memcpy(&t.m_rdata, b.d + 16 * b.beat, 16); t.m_rid = b.id; t.m_rlast = b.beat == b.beats - 1; }
        t.m_rresp = rv && fail(0) ? 2 + (rand() & 1) : 0;
        bool bv = !wr.empty() && wr.front().id != 99 && wr.front().t <= now && !pause();
        t.m_bvalid = bv;
        if (bv) t.m_bid = wr.front().id;
        t.m_bresp = bv && fail(1) ? 2 + (rand() & 1) : 0;
        t.eval();
        bool ar = t.m_arvalid && t.m_arready, awo = t.m_awvalid && t.m_awready, wo = t.m_wvalid && t.m_wready;
        after_ar += err_seen && ar; after_aw += err_seen && awo;
        if (rv && !t.m_rready) { fprintf(stderr, "vg_sim: read data refused\n"); abort(); }
        if (rv) { if (++rd[pick].beat == rd[pick].beats) rd.erase(rd.begin() + pick); }
        if (ar) {
            burst_t b; uint64_t e = now + lat; if (e < lastr) e = lastr;             // one beat per clock on the bus
            int n = t.m_arlen + 1;                   // a line of 16 to 128 bytes, aligned
            if (n > 8 || n & (n - 1) || t.m_araddr & (16 * n - 1)) { fprintf(stderr, "vg_sim: bad read burst\n"); abort(); }
            lastr = e + n; b.t = e; b.id = t.m_arid; b.beat = 0; b.beats = n; mem_read(t.m_araddr, b.d, 16 * n); rd.push_back(b); rb[t.m_arid & 7]++; rbeats += n; if (t.m_arid == 4) tbeats += n;
        }
        if (awo) aw.push_back({ t.m_awaddr, t.m_awid, t.m_awlen + 1 });
        if (wo) {
            if (cur_n == 4) { fprintf(stderr, "vg_sim: write burst too long\n"); abort(); }
            memcpy(cur.d + 16 * cur_n, &t.m_wdata, 16);
            for (int i = 0; i < 16; i++) cur.s[16 * cur_n + i] = t.m_wstrb >> i & 1;
            cur_n++; wbeats++;
            if (t.m_wlast) { cur.beats = cur_n; cur.t = 0; cur.id = 99; cur_n = 0; wr.push_back(cur); }
        }
        for (auto &w : wr) {                         // give write data its address
            if (w.id != 99) continue;
            if (aw.empty()) break;
            if (aw.front().beats != w.beats) { fprintf(stderr, "vg_sim: write burst length\n"); abort(); }
            w.id = aw.front().id; w.addr = aw.front().addr; w.t = now + 10 + (stall ? rs % 40 : 0); aw.pop_front();
        }
        if (bv) { wdone_t &w = wr.front(); mem_write(w.addr, w.d, w.s, 16 * w.beats); wr.pop_front(); }
        t.clk = 1; t.eval();
#ifdef VG_TRACE
        if (vcd) vcd->dump(now * 2);
#endif
        now++;
    }

    // Reset, with the memory system behind it, at any phase of the clock.  All outputs must be
    // inactive at once, without a clock edge.
    void reset() {
        t.clk = rand() & 1; t.eval();
        t.rst_n = 0; t.eval();
        for (int n = rand() % 4;; n--) {
            if (t.m_arvalid || t.m_awvalid || t.m_wvalid || t.s_rvalid || t.s_bvalid || t.s_awready || t.s_wready || t.s_arready || t.irq) { fprintf(stderr, "vg_sim: operation %ld: an output is active during reset\n", op); abort(); }
            if (n <= 0) break;
            t.clk = !t.clk; t.eval();
        }
        rd.clear(); aw.clear(); wr.clear(); cur_n = 0; lastr = 0;
        t.rst_n = 1; t.eval();
        reset_values(); resets++;
    }

    // ---- registers -----------------------------------------------------------------------------------------
    void reg_write(uint32_t a, uint32_t v) {
        t.s_awvalid = t.s_wvalid = 1; t.s_awaddr = a; t.s_wdata = v;
        for (;;) { t.clk = 0; t.eval(); bool ok = t.s_awready; tick(); if (ok) break; }
        t.s_awvalid = t.s_wvalid = 0;
    }
    uint32_t reg_read(uint32_t a) {
        t.s_arvalid = 1; t.s_araddr = a;
        for (;;) { t.clk = 0; t.eval(); bool ok = t.s_arready; tick(); if (ok) break; }
        t.s_arvalid = 0;
        while (!t.s_rvalid) tick();
        uint32_t v = t.s_rdata; tick();
        return v;
    }
    void put(uint32_t a, uint32_t v) {
        if (known[a / 4] && shadow[a / 4] == v) return;
        known[a / 4] = 1; shadow[a / 4] = v; reg_write(a, v);
    }

    // VG_SIM_ALIAS=1: use the packed registers (FILL_COLOR, CRAMP_*, SCISSOR_X..H) where the
    // value has a packed form, and read some registers back.
    bool packed(const uint32_t *r, uint32_t first, uint32_t alias) {
        uint32_t p = 0;
        for (uint32_t k = 0; k < 4; k++) {
            float f; memcpy(&f, &r[first / 4 + k], 4);
            uint32_t v = f >= 0 && f <= 1 ? (uint32_t)(f * 255 + 0.5f) : 0;
            if (f != (float)v / 255.0f) return false;
            p = p << 8 | v;
        }
        // the last write wins, so a change of form always counts as a change
        if (!known[alias / 4] || shadow[alias / 4] != p) { put(alias, p); aliases++; }
        for (uint32_t k = 0; k < 4; k++) known[first / 4 + k] = 0;
        return true;
    }
    bool aliased(const uint32_t *r, uint32_t a) {
        if (a >= VG_REG_FILL_COLOR_R_F && a <= VG_REG_FILL_COLOR_A_F) {
            if (packed(r, VG_REG_FILL_COLOR_R_F, VG_REG_FILL_COLOR)) return true;
            known[VG_REG_FILL_COLOR / 4] = 0;
        } else if (a >= VG_REG_RAMP_STOP(0, 0) && a < VG_REG_RAMP_STOP(16, 0)) {
            uint32_t n = (a - VG_REG_RAMP_STOP(0, 0)) / (VG_REG_RAMP_STOP(1, 0) - VG_REG_RAMP_STOP(0, 0)), k = (a - VG_REG_RAMP_STOP(n, 0)) / 4;
            if (k == 0) { put(VG_REG_CRAMP_OFFSET(n), r[a / 4]); aliases++; return true; }
            if (k < 5) {
                if (packed(r, VG_REG_RAMP_STOP(n, 1), VG_REG_CRAMP_COLOR(n))) return true;
                known[VG_REG_CRAMP_COLOR(n) / 4] = 0;
            }
        } else if (a >= VG_REG_SCISSOR_RECT(0, 0) && a <= VG_REG_SCISSOR_RECT(0, 3)) {
            put(VG_REG_SCISSOR_X + a - VG_REG_SCISSOR_RECT(0, 0), r[a / 4]); aliases++; return true;
        }
        return false;
    }
    void read_back() {
        for (int i = 0; i < 40; i++) {
            uint32_t a = 0x50 + 4 * (uint32_t)(rand() % ((0x2000 - 0x50) / 4));
            if (!known[a / 4] || a == VG_REG_COV_RESOLVE || a == VG_REG_PATH_KICK || (a >= 0x300 && a < 0x400)) continue;   // commands, counters
            uint32_t v = reg_read(a);
            if (v != shadow[a / 4]) { fprintf(stderr, "vg_sim: register %04x reads %08x, written %08x\n", a, v, shadow[a / 4]); bad++; }
            reads++;
        }
    }

    // ---- one operation --------------------------------------------------------------------------------------------
    int run(vg_core_t *c, op_e kind) {
        const uint32_t *r = c->rf;
        auto R = [&](uint32_t a) { return r[a / 4]; };
        long w = R(VG_REG_SURF_WIDTH), h = R(VG_REG_SURF_HEIGHT), ns = R(VG_REG_SURF_SAMPLES);
        if (ns != 4 && ns != 32) ns = 1;
        size_t row = ((size_t)w * ns * (1u << (R(VG_REG_SURF_PIXBITS) >> 20 & 7)) + 7) / 8;
        win.clear(); next_bus = 0x10000000u;
        uint32_t surf = map_rows(c->surf, c->surf_stride, h, row, true, "surface");
        size_t first = win.empty() ? 0 : 1;
        uint32_t cov = c->cov ? map(c->cov, (size_t)w * h * 4, true, "coverage") : 0;
        uint32_t eb = map(ebuf, (size_t)VG_MAX_EDGES * 32, true, "edge buffer");
        eb = (eb + 63) & ~63u;
        int mb = R(VG_REG_MASK_BITS) == 1 ? 1 : R(VG_REG_MASK_BITS) == 4 ? 4 : 8;
        uint32_t mask = c->mask ? map_rows(c->mask, c->mask_stride, h, (size_t)(w * (ns > 1 ? ns : mb) + 7) / 8, false, "mask") : 0;
        uint32_t path = c->path && c->path_size && kind == OP_DRAW ? map(c->path, c->path_size, false, "path") : 0;

        auto load = [&] {
        for (uint32_t a = 0x50; a < sizeof c->rf; a += 4) {
            if (a == VG_REG_FILL_COLOR || (a >= VG_REG_CRAMP_OFFSET(0) && a <= VG_REG_CRAMP_COLOR(15))) continue;   // expanded by the wrapper
            if (a == VG_REG_PATH_KICK || a == VG_REG_COV_RESOLVE || (a >= 0x300 && a < 0x400)) continue;
            if (a == VG_REG_PATH_ADDR || a == VG_REG_PATH_SIZE || a == VG_REG_MASK_ADDR || a == VG_REG_MASK_STRIDE || a == VG_REG_MASK_EN || a == VG_REG_COV_ADDR || a == VG_REG_TILE_LIST_ADDR) continue;
            if (a >= 0x1000 && a < 0x2000 && ((a & 0x3FF) >= 0x100 && (a & 0x3FF) < 0x1F0) && (a & 15) == 0) continue;
            if (alias && aliased(r, a)) continue;
            put(a, r[a / 4]);
        }
        if (alias) read_back();
        put(VG_REG_SURF_ADDR, surf); put(VG_REG_SURF_STRIDE, (uint32_t)c->surf_stride); put(VG_REG_SURF_WIDTH, w); put(VG_REG_SURF_HEIGHT, h);
        put(VG_REG_COV_ADDR, cov); put(VG_REG_TILE_LIST_ADDR, eb);
        put(VG_REG_MASK_ADDR, mask); put(VG_REG_MASK_STRIDE, (uint32_t)c->mask_stride); put(VG_REG_MASK_EN, (R(VG_REG_MASK_EN) & 1) && c->mask);
        put(VG_REG_PATH_ADDR, path); put(VG_REG_PATH_SIZE, path ? c->path_size : 0);
        put(0x310, nocache);
        for (int u = 0; u < 2; u++) {
            const uint32_t *q = &r[VG_REG_TEX(u, 0) / 4];
            if (!(u ? R(VG_REG_GRAD_TYPE) == VG_GRAD_PATTERN : R(VG_REG_IMAGE_EN) & 1)) continue;
            int n = (int)q[VG_TEX_LEVELS / 4]; n = n < 1 ? 1 : n > VG_MAX_MIP ? VG_MAX_MIP : n;
            for (int l = 0; l < n; l++) {
                const uint32_t *v = &q[VG_TEX_LV(l, 0) / 4];
                put(VG_REG_TEX(u, VG_TEX_LV(l, 0)), map_rows(c->tex_ptr[u][l], (int32_t)v[1], (int32_t)v[3], (((size_t)q[VG_TEX_ORG_X / 4] + v[2]) * (1u << (q[0] >> 20 & 7)) + 7) / 8, false, "texture"));
            }
        }
        put(VG_REG_IRQ_ENABLE, VG_IRQ_DONE);
        reg_write(VG_REG_PERF_CYCLES, 0); reg_write(VG_REG_PERF_EDGES, 0); reg_write(VG_REG_PERF_CACHE_HIT, 0); reg_write(VG_REG_PERF_CACHE_MISS, 0);
        };
        auto start = [&] { if (kind == OP_RESOLVE) reg_write(VG_REG_COV_RESOLVE, 1); else reg_write(VG_REG_CTRL, kind == OP_CLEAR ? VG_CTRL_CLEAR : VG_CTRL_START); };
        load();

        uint8_t *s0 = first ? win[0].host : nullptr; size_t sn = first ? win[0].size : 0;
        if (cut && rand() % 100 < cut) {
            std::vector<uint8_t> k(s0, s0 + sn);
            start();
            for (long n = rand() % (1l << (4 + rand() % 12)); n > 0 && !t.irq; n--) tick();
            reset();
            memcpy(s0, k.data(), sn);
            // The core has forgotten which part of the coverage buffer is in use: software clears the buffer.
            if (c->cov) memset(c->cov, 0, (size_t)w * h * 4);
            ref.cx0 = ref.cy0 = INT32_MAX; ref.cx1 = ref.cy1 = 0;
            load();
        }

        // VG_SIM_BUSERR=n: n % of the operations get error responses.  The core must stop, finish the open
        // transactions and interrupt; then the operation is done again without loading the registers.
        if (buserr && rand() % 100 < buserr) {
            std::vector<uint8_t> k(s0, s0 + sn);
            err_n = 1l << rand() % 11; err_kind = rand() % 3; err_seen = 0;
            start();
            if (int s = reg_read(VG_REG_STATUS); s & (VG_STATUS_IDLE | VG_STATUS_ERROR | VG_STATUS_BUS_ERROR)) { fprintf(stderr, "vg_sim: operation %ld: status %08x right after the start\n", op, s); abort(); }
            uint64_t g = now;
            while (!t.irq) { tick(); if (now - (err_seen ? err_t : g) > (err_seen ? 20000 : 40000000)) { fprintf(stderr, "vg_sim: operation %ld (%s) hangs after a bus error\n", op, op_name[kind]); _Exit(3); } }
            long seen = err_seen; uint64_t stop = now - err_t; err_n = 0; err_seen = 0;
            uint32_t s = reg_read(VG_REG_STATUS), q = reg_read(VG_REG_IRQ_STATUS), all = VG_IRQ_DONE | VG_IRQ_FE_DONE | VG_IRQ_BE_DONE;
            if (!rd.empty() || !wr.empty() || !aw.empty() || cur_n) { fprintf(stderr, "vg_sim: operation %ld: open transactions after the interrupt\n", op); abort(); }
            if (seen) {
                errs++; err_max = std::max(err_max, stop);
                if (s != (VG_STATUS_IDLE | VG_STATUS_ERROR | VG_STATUS_BUS_ERROR) || q != (all | VG_IRQ_ERROR | VG_IRQ_BUS_ERROR)) { fprintf(stderr, "vg_sim: operation %ld: status %08x irq %08x after a bus error\n", op, s, q); abort(); }
                // only requests that were already in the FIFOs may follow
                if (after_ar > env("VG_SIM_RQD", 4) || after_aw > env("VG_SIM_WQD", 16)) { fprintf(stderr, "vg_sim: operation %ld: %ld reads and %ld writes after a bus error\n", op, after_ar, after_aw); abort(); }
            } else if (s & VG_STATUS_BUS_ERROR || q & VG_IRQ_BUS_ERROR) { fprintf(stderr, "vg_sim: operation %ld: bus error reported without one\n", op); abort(); }
            reg_write(VG_REG_IRQ_STATUS, 0xFFFFFFFFu);
            if (uint32_t z = reg_read(VG_REG_IRQ_STATUS)) { fprintf(stderr, "vg_sim: operation %ld: irq status %08x after clearing it\n", op, z); abort(); }
            for (int i = 0; i < 40; i++) { tick(); if (t.irq || t.m_arvalid || t.m_awvalid || t.m_wvalid) { fprintf(stderr, "vg_sim: operation %ld: not quiet after a bus error\n", op); abort(); } }
            memcpy(s0, k.data(), sn);
            if (c->cov) memset(c->cov, 0, (size_t)w * h * 4);     // software clears the coverage buffer
            ref.cx0 = ref.cy0 = INT32_MAX; ref.cx1 = ref.cy1 = 0;
            for (uint32_t a : { VG_REG_PERF_CYCLES, VG_REG_PERF_EDGES, VG_REG_PERF_CACHE_HIT, VG_REG_PERF_CACHE_MISS }) reg_write(a, 0);
        }

        // the same with the C core, on copies
        int e = 0;
        unsigned long px = ref_pixels;
        if (check) {
            void *ed = ref.edge, *th = ref.tile_head; uint32_t *ti = ref.tile_ids, tc = ref.tile_ids_cap; int b[4] = { ref.cx0, ref.cy0, ref.cx1, ref.cy1 };
            memcpy(&ref, c, sizeof ref);
            ref.edge = (vgc_edge_t *)ed; ref.tile_head = (uint32_t *)th; ref.tile_ids = ti; ref.tile_ids_cap = tc; ref.cx0 = b[0]; ref.cy0 = b[1]; ref.cx1 = b[2]; ref.cy1 = b[3];
            copy_s.assign(s0, s0 + sn);
            if (first) ref.surf = copy_s.data() + (c->surf - s0);
            if (c->cov) { copy_c.assign(c->cov, c->cov + (size_t)w * h); ref.cov = copy_c.data(); }
            e = kind == OP_DRAW ? ref_draw(&ref) : kind == OP_CLEAR ? ref_clear(&ref) : ref_resolve(&ref);
            while (e & VGC_NEED_IDS) {
                ref.tile_ids = (uint32_t *)realloc(ref.tile_ids, 4 * (size_t)ref.tile_ids_need); ref.tile_ids_cap = ref.tile_ids_need;
                e = ref_resume(&ref);
            }
        }
        px = ref_pixels - px;


        uint64_t t0 = now, b0[8], w0 = wbeats, r0 = rbeats; memcpy(b0, rb, sizeof rb);
#ifdef VG_TRACE
        if (getenv("VG_SIM_TRACE") && op == env("VG_SIM_TRACE_OP", 0)) { ctx.traceEverOn(true); vcd = new VerilatedVcdC; t.trace(vcd, 99); vcd->open(getenv("VG_SIM_TRACE")); }
#endif
        start();
        // STATUS must show the operation in the first read after the start
        if (check && !stats && !t.irq && op % 4 == 0) if (uint32_t s = reg_read(VG_REG_STATUS); s & (VG_STATUS_IDLE | VG_STATUS_ERROR)) { fprintf(stderr, "vg_sim: operation %ld: status %08x right after the start\n", op, s); abort(); }
        uint64_t seen = now, act = 0;
#ifdef VG_PROF
        memset(prof, 0, sizeof prof);
#endif
        while (!t.irq) {
            tick();
#ifdef VG_PROF
            sample();
#endif
            uint64_t a = wbeats; for (int i = 0; i < 8; i++) a += rb[i];
            if (a != act) { act = a; seen = now; }
            if (now - seen > 4000000) { fprintf(stderr, "vg_sim: operation %ld (%s) hangs\n", op, op_name[kind]); finish_trace(); _Exit(3); }
        }
        uint64_t cyc = now - t0;
        busy_clocks += cyc;
        finish_trace();
        uint32_t st = reg_read(VG_REG_STATUS), ne = reg_read(VG_REG_PERF_EDGES), hit = reg_read(VG_REG_PERF_CACHE_HIT), miss = reg_read(VG_REG_PERF_CACHE_MISS);
        reg_write(VG_REG_IRQ_STATUS, 0xFFFFFFFFu); tick(); tick(); tick();
        if (t.irq || !(st & VG_STATUS_IDLE) || !rd.empty() || !wr.empty()) { fprintf(stderr, "vg_sim: operation %ld: status %08x after the interrupt\n", op, st); abort(); }
        bool err = st >> 31;
        c->perf_edges = ne;
        c->rf[VG_REG_PERF_CYCLES / 4] += (uint32_t)cyc; c->rf[VG_REG_PERF_CACHE_HIT / 4] += hit; c->rf[VG_REG_PERF_CACHE_MISS / 4] += miss;
        if (stats) fprintf(stats, "%ld %s ns=%ld bpp=%d sink=%u paint=%u img=%u/%u q=%u/%u blend=%u mask=%u clocks=%llu pixels=%lu edges=%u hit=%u miss=%u rd=%llu,%llu,%llu,%llu,%llu,%llu rbeats=%llu wbeats=%llu\n",
            op, op_name[kind], ns, 1 << (R(VG_REG_SURF_PIXBITS) >> 20 & 7), R(VG_REG_RASTER_SINK) & 1, R(VG_REG_GRAD_TYPE), R(VG_REG_IMAGE_EN) & 1, R(VG_REG_IMAGE_MODE) & 3,
            R(VG_REG_TEX(0, VG_TEX_QUALITY)), R(VG_REG_TEX(1, VG_TEX_QUALITY)), R(VG_REG_BLEND_MODE), shadow[VG_REG_MASK_EN / 4], (unsigned long long)cyc, px, ne, hit, miss,
            (unsigned long long)(rb[0] - b0[0]), (unsigned long long)(rb[1] - b0[1]), (unsigned long long)(rb[2] - b0[2]), (unsigned long long)(rb[3] - b0[3]),
            (unsigned long long)(rb[4] - b0[4]), (unsigned long long)(rb[5] - b0[5]), (unsigned long long)(rbeats - r0), (unsigned long long)(wbeats - w0));

#ifdef VG_PROF
        if (stats) print_prof();
#endif
        if (check) {
            bool ds = sn && memcmp(s0, copy_s.data(), sn), dc = c->cov && memcmp(c->cov, copy_c.data(), (size_t)w * h * 4);
            bool de = err != (e != 0) || (kind != OP_RESOLVE && !e && ne != ref.perf_edges);
            if (ds || dc || de) {
                if (bad++ < env("VG_SIM_MAXDIFF", 10)) {
                    fprintf(stderr, "vg_sim: operation %ld (%s, %ldx%ld ns %ld bpp %d, sink %u, paint %u, image %u mode %u, blend %u, mask %u/%d, xform %u) differs:%s%s%s\n", op, op_name[kind], w, h, ns, 1 << (R(VG_REG_SURF_PIXBITS) >> 20 & 7),
                        R(VG_REG_RASTER_SINK) & 1, R(VG_REG_GRAD_TYPE), R(VG_REG_IMAGE_EN) & 1, R(VG_REG_IMAGE_MODE) & 3, R(VG_REG_BLEND_MODE), shadow[VG_REG_MASK_EN / 4], mb, R(VG_REG_COLOR_XFORM_EN) & 1, ds ? " surface" : "", dc ? " coverage" : "", de ? " status" : "");
                    if (de) fprintf(stderr, "  error RTL %d C %x, edges RTL %u C %u\n", err, e, ne, ref.perf_edges);
                    int k = 0; size_t nd = 0;
                    for (size_t i = 0; i < sn; i++) nd += s0[i] != copy_s[i];
                    for (size_t i = 0; ds && i < sn && k < 4; i++) if (s0[i] != copy_s[i]) {
                        size_t o = (size_t)(c->surf_stride < 0 ? -(int64_t)c->surf_stride : c->surf_stride); long y = (long)(i / o); if (c->surf_stride < 0) y = h - 1 - y;
                        fprintf(stderr, "  row %ld byte %zu: RTL %02x C %02x (%zu bytes differ)\n", y, i % o, s0[i], copy_s[i], nd); k++; }
                    for (size_t i = 0; dc && i < (size_t)w * h && k < 8; i++) if (c->cov[i] != copy_c[i]) { fprintf(stderr, "  coverage (%zu,%zu): RTL %08x C %08x\n", i % w, i / w, c->cov[i], copy_c[i]); k++; }
                }
                if (env("VG_SIM_STOP", 0)) _Exit(1);
                memcpy(s0, copy_s.data(), sn);                           // go on from the correct picture
                if (c->cov) memcpy(c->cov, copy_c.data(), (size_t)w * h * 4);
            }
        } else e = err ? VGC_BAD_PATH : VGC_OK;
        op++;
        return e;
    }
    void finish_trace() {
#ifdef VG_TRACE
        if (vcd) { vcd->close(); delete vcd; vcd = nullptr; }
#endif
    }
};
sim_t &sim() { static sim_t s; return s; }
}

double sc_time_stamp() { return 0; }          // asked for by the Verilator library
extern "C" int vgc_draw(vg_core_t *c) { return sim().run(c, OP_DRAW); }
extern "C" int vgc_clear(vg_core_t *c) { return sim().run(c, OP_CLEAR); }
extern "C" int vgc_resolve(vg_core_t *c) { return sim().run(c, OP_RESOLVE); }
extern "C" int vgc_resume(vg_core_t *) { return VGC_OK; }         // never needed: the RTL has no tile lists
extern "C" uint64_t vg_sim_tex_bytes(void) { return sim().tbeats * 16; }
