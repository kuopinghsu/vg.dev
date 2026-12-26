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
 *   VG_SIM_DDR5=4800   DDR5 memory with a controller behind the AXI master (ddr5.h) instead of the fixed
 *                      latency; 4800 or 3200 million transfers per second.  VG_SIM_DDR5_BITS: 16 or 32 bits (default 32),
 *                      VG_SIM_DDR5_MAP: "bg" (default) or "page", how addresses go to banks,
 *                      VG_SIM_DDR5_PIPE: ns that controller, PHY and bus add to every read (default 40),
 *                      VG_SIM_MHZ: clock of the core (default 500).  Pictures start at multiples of 4096.
 *                      VG_SIM_DDR5_MODEL=ramulator: Ramulator 2 instead of ddr5.h, in programs linked with
 *                      ramulator.cpp; requests to open pages first.  ramulator_ready: whatever is ready first.
 *                      ddr4 with VG_SIM_DDR5=3200, lpddr5 with VG_SIM_DDR5=6400: these memories, with Ramulator
 *   VG_SIM_TILE=64x16  the DDR5 memory sees pictures cut into tiles of 64 bytes and 16 rows, with
 *                      VG_SIM_TILED=1.  The core goes on with its own tiles, 256x8, so its caches and bursts
 *                      stay as they are.  0x1: rows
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
 *   VG_SIM_BATCH=n     operations overlap: up to n of them are collected and then given to the core
 *                      together, so it always has the next one waiting.  The C core draws at once, into the
 *                      memory of the program; the RTL draws the whole batch into copies, which must be equal
 *                      at the end.  A difference makes the program fail (exit code 1).
 *   VG_SIM_LIST=0      a batch goes to the core as register writes over AXI4-Lite, one after the other
 *                      without waiting for the operations; default: as a command list in memory
 *   VG_SIM_TILED=1     the RTL gets the surface, the coverage buffer, the mask and the textures in the tiled
 *                      layout, while the program and the C core go on with rows: the memory of the simulator
 *                      changes the addresses.  2: a random choice for each buffer.  Buffers that the program
 *                      itself keeps in tiles (VG_REG_SURF_LAYOUT) stay as they are.
 *   VG_SIM_STATS=file  one line per operation: what it was, clocks, pixels, cache, bus use
 *                      (with PROF=1 at build time also the states and waits of the units)
 *   PROF=1 at build time: the program ends with a table of what the core did in every clock, and
 *                      how often each interface of the pipeline moved data, was stalled or was empty
 *   VG_SIM_ERRORS=n    the program ends at the n-th failed check in the RTL (rtl/vg_assert.svh), default 1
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
#include <memory>
#include <string>
#include <vector>
#include "ddr5.h"
extern "C" {
#include "vg_core.h"
int ref_draw(vg_core_t *), ref_resume(vg_core_t *), ref_clear(vg_core_t *), ref_resolve(vg_core_t *);
extern unsigned long ref_pixels;
}

namespace {
enum op_e { OP_DRAW, OP_CLEAR, OP_RESOLVE };
const char *const op_name[] = { "draw", "clear", "resolve" };
long env(const char *n, long d) { const char *s = getenv(n); return s && *s ? atol(s) : d; }

// A picture in the memory of the program: rows from row0 on, or tiles.
struct pic_t { const uint8_t *row0; int64_t stride; long rows; size_t bytes; bool tiled; };
// The same picture as the RTL sees it.
struct place_t { uint32_t addr, stride; bool tiled; int orgy; };
// ts != 0: tiles with this stride on the bus, but rows in pic; row 0 is row orgy on the bus.
struct window_t { uint32_t bus; uint8_t *host; size_t size; bool write; const char *name; uint32_t ts; int orgy; pic_t pic; };
// Time NEVER: not known yet, the memory is at work.
const uint64_t NEVER = UINT64_MAX;
// left, tag, in: with DDR5, parts of the burst that are not read yet, its number, time of the request
struct burst_t { uint64_t t; uint32_t id; int beat, beats; uint8_t d[128]; int left; uint32_t tag; uint64_t in; };
struct wreq_t { uint32_t addr, id; int beats; };
struct wdone_t { uint64_t t; uint32_t id, addr; int beats; uint8_t d[64], s[64]; bool sent; };

struct sim_t {
    VerilatedContext ctx;
    Vvg_top t;
    uint64_t now = 0;
    long check = env("VG_SIM_CHECK", 1), lat = env("VG_SIM_LATENCY", 40), stall = env("VG_SIM_STALL", 0), nocache = env("VG_SIM_NOCACHE", 0), cut = env("VG_SIM_RESET", 0), buserr = env("VG_SIM_BUSERR", 0);
    FILE *stats = getenv("VG_SIM_STATS") ? fopen(getenv("VG_SIM_STATS"), "w") : nullptr;
    std::vector<window_t> win;
    uint32_t next_bus = 0;
    std::vector<uint32_t> shadow = std::vector<uint32_t>(0x4080 / 4, 0), known = std::vector<uint32_t>(0x4080 / 4, 0);
    std::unique_ptr<ddr5_t> ddr = make_ddr();
    long mhz = env("VG_SIM_MHZ", 500), ddr_pipe = (env("VG_SIM_DDR5_PIPE", 40) * mhz + 999) / 1000;
    uint32_t ddr_tag = 0;
    uint64_t ddr_lat = 0, ddr_reads = 0;            // sum of the read latencies in clocks of the core, reads
    std::deque<burst_t> rd;
    std::deque<wreq_t> aw;
    std::deque<wdone_t> wr;
    wdone_t cur; int cur_n = 0;
    uint64_t rb[8] = { 0 }, wbeats = 0, rbeats = 0, tbeats = 0, lastr = 0;
    uint8_t *ebuf = nullptr;
    long op = 0, bad = 0;
    long batch = env("VG_SIM_BATCH", 0), by_list = env("VG_SIM_LIST", 1), batches = 0;
    bool recording = false;                         // register writes go into the list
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
        ctx.errorLimit((int)env("VG_SIM_ERRORS", 1));           // failed checks in the RTL until the program ends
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
        auto checks = [&] {
            if (!ctx.errorCount() && !ctx.gotError()) return;   // else: the message of the check stands above; no result is valid
            fprintf(stderr, "vg_sim: FAILED, a check in the RTL, operation %ld\n", op); fflush(nullptr); _Exit(4);
        };
        checks(); flush(); checks();
        if (stats) fclose(stats);
#ifdef VG_PROF
        print_totals();
#endif
        fprintf(stderr, "vg_sim: %ld operations on the RTL, %llu clocks\n", op, (unsigned long long)busy_clocks);
        if (ddr) ddr_print();
        if (cut) fprintf(stderr, "vg_sim: %ld resets during an operation\n", resets);
        if (buserr) fprintf(stderr, "vg_sim: %ld operations stopped by a bus error (%ld read, %ld write), longest stop %llu clocks\n", errs, err_rd, err_wr, (unsigned long long)err_max);
        if (alias) fprintf(stderr, "vg_sim: %ld writes to packed registers, %ld registers read back\n", aliases, reads);
        if (batch) fprintf(stderr, "vg_sim: %ld batches of up to %ld operations, %s\n", batches, batch, by_list ? "as command lists" : "as register writes");
        if ((check || batch) && op) fprintf(stderr, "vg_sim: %ld operations compared with the C core, %ld different\n", op, bad);
        t.final();
        if (batch && bad) { fflush(nullptr); _Exit(1); }       // the program itself has only seen the C core's results
    }
    // ---- DDR5 ----------------------------------------------------------------------------------------
    static std::unique_ptr<ddr5_t> make_ddr() {
        long mt = env("VG_SIM_DDR5", 0), bits = env("VG_SIM_DDR5_BITS", 32);
        const char *e = getenv("VG_SIM_DDR5_MAP");
        std::string m = e && *e ? e : "bg";
        if (!mt) return nullptr;
        const ddr5_t::map_e am = m == "bg" ? ddr5_t::MAP_BG : ddr5_t::MAP_PAGE;
        const char *k = getenv("VG_SIM_DDR5_MODEL");
        const bool other = k && (!strcmp(k, "ddr4") || !strcmp(k, "lpddr5"));
        if ((!other && !ddr5_t::speed_ok(mt)) || (bits != 16 && bits != 32) || (m != "bg" && m != "page")) { fprintf(stderr, "vg_sim: VG_SIM_DDR5: 4800 or 3200, _BITS: 16 or 32, _MAP: bg or page\n"); exit(2); }
        if (!k || !*k) return std::unique_ptr<ddr5_t>(new ddr5_t(mt, (int)bits, am));
        ddr5_t *d = ddr5_other ? ddr5_other(k, mt, (int)bits, am) : nullptr;
        if (!d) { fprintf(stderr, "vg_sim: VG_SIM_DDR5_MODEL=%s: %s\n", k, ddr5_other ? "ramulator, ramulator_ready, ddr4 with VG_SIM_DDR5=3200 or lpddr5 with VG_SIM_DDR5=6400 and 16 bits" : "this program is linked without Ramulator"); exit(2); }
        return std::unique_ptr<ddr5_t>(d);
    }
    // Clocks of the memory at the beginning of clock t of the core, and back, rounded up.
    long ddr_mt = env("VG_SIM_DDR5", 0), ddr_per = ddr ? ddr->per_ck : 2;
    uint64_t to_ddr(uint64_t c) const { return c * ddr_mt / (ddr_per * mhz); }
    uint64_t from_ddr(uint64_t c) const { return (c * ddr_per * mhz + ddr_mt - 1) / ddr_mt; }
    // Bytes from bus address a on, as the memory sees them: f(address, first byte, number) for every piece.
    static tile_shape_t get_shape() {
        tile_shape_t s; const char *e = getenv("VG_SIM_TILE"); char x;
        if (!e || !*e) return s;
        if (sscanf(e, "%ux%u%c", &s.w, &s.h, &x) != 2 || s.w % 64 || s.w > 65536 || !s.h || s.h > 256 || env("VG_SIM_TILED", 0) != 1 || !env("VG_SIM_DDR5", 0)) { fprintf(stderr, "vg_sim: VG_SIM_TILE: bytes, a multiple of 64 (0: whole rows), x rows, up to 256, with VG_SIM_TILED=1 and VG_SIM_DDR5\n"); exit(2); }
        return s;
    }
    tile_shape_t shape = get_shape();
    template <class F> void pieces(uint32_t a, int n, F f) {
        window_t *w = shape.on() ? find(a) : nullptr;
        if (!w || !w->ts) { f(a, 0, n); return; }
        for (int i = 0; i < n;) {
            size_t k, o = shape.at(w->ts, a + i - w->bus, k);
            const int m = (int)std::min<size_t>(k, n - i);
            f((uint32_t)(w->bus + o), i, m); i += m;
        }
    }
    void ddr_step() {
        while (ddr->ck < to_ddr(now)) ddr->step();
        for (const auto &d : ddr->done) for (burst_t &b : rd) if (b.tag == d.tag) {
            b.t = std::max(b.t == NEVER ? 0 : b.t, from_ddr(d.t) + ddr_pipe);
            if (!--b.left) { ddr_lat += b.t - b.in; ddr_reads++; }
            break;
        }
        ddr->done.clear();
        for (wdone_t &w : wr) {                      // a write is acknowledged when the controller has it
            if (w.id == 99) break;
            if (w.sent) continue;
            if (!ddr->write_room(ddr->parts(w.addr, 16 * w.beats))) break;
            pieces(w.addr, 16 * w.beats, [&](uint32_t a, int i, int n) { ddr->write(a, w.s + i, n); }); w.sent = true; w.t = now + 10;
        }
    }
    // The burst whose data come next: one that has begun, or the oldest one that is complete.  Bursts
    // with the same ID stay in order.
    size_t ddr_pick() const {
        uint32_t seen = 0;
        for (size_t i = 0; i < rd.size(); i++) if (rd[i].beat) return i;
        for (size_t i = 0; i < rd.size(); i++) {
            if (!(seen >> rd[i].id & 1) && !rd[i].left && rd[i].t <= now) return i;
            seen |= 1u << rd[i].id;
        }
        return rd.size();
    }
    void ddr_print() const {
        const auto &n = ddr->n;
        const uint64_t bursts = n.reads + n.writes, miss = n.rd_miss + n.wr_miss;
        fprintf(stderr, "vg_sim: %s-%ld, %d bits, map %s, %s: %llu bursts read, %llu written, open page %.2f %% of them (read %.2f, written %.2f), %llu activates, %llu refreshes, %llu bursts from the write queue, data bus busy %.1f %%, read latency %.1f clocks\n",
            ddr->kind(), ddr_mt, ddr->bits, ddr->map == ddr5_t::MAP_BG ? "bg" : "page", ddr->name(), (unsigned long long)n.reads, (unsigned long long)n.writes,
            100.0 * (bursts - miss) / std::max<uint64_t>(bursts, 1), 100.0 * (n.reads - n.rd_miss) / std::max<uint64_t>(n.reads, 1), 100.0 * (n.writes - n.wr_miss) / std::max<uint64_t>(n.writes, 1),
            (unsigned long long)n.act, (unsigned long long)n.ref, (unsigned long long)n.forwarded, 100.0 * bursts * ddr->burst_ck / std::max<uint64_t>(to_ddr(busy_clocks), 1), (double)ddr_lat / std::max<uint64_t>(ddr_reads, 1));
    }
    bool pause() { if (!stall) return false; rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return (long)(rs >> 8) % 100 < stall; }

    // ---- memory ------------------------------------------------------------------------------------
    uint32_t map(const void *lo, size_t size, bool write, const char *name) {
        uint8_t *p = (uint8_t *)lo;
        if (ddr && size >= 4096) next_bus = (next_bus + 4095) & ~4095u;
        uint32_t bus = next_bus + (uint32_t)((uintptr_t)p & 63);
        next_bus = (uint32_t)(((uint64_t)bus + size + 191) & ~63ull);
        win.push_back({ bus, p, size, write, name, 0, 0, {} });
        return bus;
    }
    long tile = env("VG_SIM_TILED", 0);
    bool in_tiles() { return tile == 1 || (tile == 2 && rand() % 2); }
    // Memory that a picture takes.
    struct range_t { const uint8_t *p; size_t n; };
    static range_t range(const pic_t &g) {
        if (!g.row0 || g.rows <= 0 || g.bytes == 0) return { nullptr, 0 };
        if (g.tiled) return { g.row0, VG_TILED_SIZE(g.stride, g.rows) };
        int64_t first = g.stride < 0 ? g.stride * (g.rows - 1) : 0, span = (g.stride < 0 ? -g.stride : g.stride) * (g.rows - 1);
        return { g.row0 + first, (size_t)span + g.bytes };
    }
    // Gives the RTL a picture with rows as one with tiles.  orgy: rows above it in its first tiles.
    place_t map_tiles(const pic_t &g, int orgy, uint32_t stride, bool write, const char *name) {
        const uint32_t tb = shape.w * shape.h, al = !ddr ? VG_TILED_ALIGN : tb > 4096 && !(tb & (tb - 1)) ? tb : 4096;
        uint32_t bus = (next_bus + al - 1) & ~(al - 1);
        size_t size = VG_TILED_SIZE(stride, g.rows + orgy);
        next_bus = (uint32_t)(bus + (shape.on() ? std::max(size, shape.size(stride, (uint32_t)(size / stride))) : size) + 128);
        win.push_back({ bus, nullptr, size, write, name, stride, orgy, g });
        return { bus, stride, true, orgy };
    }
    // Bytes from bus address a on that lie side by side in the memory of the program: where, and how many.
    // nullptr: a is between two rows, right of or below the picture.
    static uint8_t *host(const window_t &w, uint32_t a, size_t &k) {
        size_t o = a - w.bus;
        if (!w.ts) { k = w.size - o; return w.host + o; }
        size_t row = o / (8 * (size_t)w.ts), in = o % (8 * (size_t)w.ts), xb = in / 2048 * 256 + in % 256;
        long y = (long)(row * 8 + in / 256 % 8) - w.orgy;
        k = 256 - in % 256;
        if (y < 0 || y >= w.pic.rows || xb >= w.pic.bytes) { if (y >= 0 && y < w.pic.rows) k = 1; return nullptr; }
        k = std::min(k, w.pic.bytes - xb);
        return (uint8_t *)w.pic.row0 + y * w.pic.stride + xb;
    }
    // A picture for one operation, straight from the memory of the program.
    place_t map_pic(const pic_t &g, bool tiles, int orgy, bool write, const char *name) {
        range_t q = range(g);
        if (!q.n) return { 0, 0, false, 0 };
        if (tiles && !g.tiled) return map_tiles(g, orgy, VG_TILED_STRIDE(g.bytes), write, name);
        if (g.tiled) next_bus = (next_bus + VG_TILED_ALIGN - 1) & ~(VG_TILED_ALIGN - 1u);
        return { map(q.p, q.n, write, name) + (uint32_t)(g.row0 - q.p), (uint32_t)g.stride, g.tiled, orgy };
    }
    window_t *find(uint32_t a) {
        static size_t last = 0;
        if (last < win.size() && a - win[last].bus < win[last].size) return &win[last];
        size_t lo = 0, hi = win.size();                  // the addresses rise from window to window
        while (lo < hi) { size_t m = (lo + hi) / 2; if (win[m].bus <= a) lo = m + 1; else hi = m; }
        if (lo && a - win[lo - 1].bus < win[lo - 1].size) { last = lo - 1; return &win[last]; }
        return nullptr;
    }
    void mem_read(uint32_t a, uint8_t *d, int n) {
        for (int i = 0; i < n;) {
            window_t *w = find(a + i);
            if (!w) { d[i] = (uint8_t)(0xA5 ^ (a + i) ^ op); i++; continue; }      // not allocated: rubbish
            size_t k;
            uint8_t *p = host(*w, a + i, k);
            if (k > (size_t)(n - i)) k = n - i;
            if (p) memcpy(d + i, p, k); else memset(d + i, 0x5A ^ (int)op, k);
            i += (int)k;
        }
    }
    void mem_write(uint32_t a, const uint8_t *d, const uint8_t *s, int n) {
        for (int i = 0; i < n; i++) if (s[i]) {
            window_t *w = find(a + i);
            if (!w || !w->write) { fprintf(stderr, "vg_sim: operation %ld writes to %s address %08x\n", op, w ? w->name : "an unmapped", a + i); abort(); }
            size_t k;
            uint8_t *p = host(*w, a + i, k);
            if (!p) { fprintf(stderr, "vg_sim: operation %ld writes outside the picture in the %s, address %08x\n", op, w->name, a + i); abort(); }
            *p = d[i];
        }
    }

#ifdef VG_PROF
    // ---- where the clocks go: edge store states, and who waits for whom -------------------------------
    uint64_t prof[40];
    void sample() {
        auto *r = t.rootp;
#define SIG(n) r->vg_top__DOT__u_core__DOT__##n
        // tiler that belongs to the operation in the back part
#ifdef VG_TILERS1
#define TIL(n) SIG(g_til__BRA__0__KET____DOT__u_til__DOT__##n)
#else
#define TIL(n) (SIG(bt) ? SIG(g_til__BRA__1__KET____DOT__u_til__DOT__##n) : SIG(g_til__BRA__0__KET____DOT__u_til__DOT__##n))
#endif
        both += SIG(busy_f) && SIG(busy_b); only_f += SIG(busy_f) && !SIG(busy_b); only_b += !SIG(busy_f) && SIG(busy_b); none += !SIG(busy_f) && !SIG(busy_b);
        if (batch) kx = SIG(resolving) ? 2 : SIG(sink);
        prof[TIL(st) & 15]++;
        prof[16] += SIG(j_v) && !SIG(j_r); prof[17] += SIG(e_v) && !(SIG(e_r) >> SIG(ft) & 1); prof[18] += SIG(e_v) && SIG(e_r) >> SIG(ft) & 1;
        prof[19] += SIG(op_v) && !SIG(op_r); prof[20] += SIG(op_v) && SIG(op_r); prof[21] += SIG(rc_v) && !SIG(rc_r);
        prof[22] += SIG(u_ctl__DOT__cs) == 4; prof[23] += t.m_wvalid; prof[24] += t.m_rvalid; prof[25] += SIG(j_v) && SIG(j_r); prof[26] += SIG(u_rop__DOT__l_v);
        // blend unit: why an operation waits
        if (SIG(u_rop__DOT__p_v)) {
            bool hit = SIG(u_rop__DOT__hit);
            prof[27] += !SIG(u_rop__DOT__f_r);
            prof[28] += SIG(u_rop__DOT__f_r) && !hit && SIG(u_rop__DOT__used) == 32;
            prof[29] += SIG(u_rop__DOT__f_r) && SIG(u_rop__DOT__need) && SIG(u_rop__DOT__wb) != 0;
            prof[30] += SIG(u_rop__DOT__f_r) && hit && !SIG(u_rop__DOT__ok);
        }
        prof[31] += SIG(u_rop__DOT__h_v) && !SIG(u_rop__DOT__h_ok);
        // rasteriser: tiles, segments, scan side at work, .. only emptying itself, edge side waits for it
        prof[32] += SIG(u_ras__DOT__hand); prof[33] += SIG(u_ras__DOT__r_v) && SIG(u_ras__DOT__s_ce);
        prof[34] += !SIG(u_ras__DOT__sc_idle); prof[35] += !SIG(u_ras__DOT__sc_idle) && !SIG(u_ras__DOT__pend) && !SIG(u_ras__DOT__f_v) && !SIG(u_ras__DOT__r_v);
        prof[36] += SIG(u_ras__DOT__stall) && !SIG(u_ras__DOT__init); prof[37] += SIG(tj_v) && SIG(tj_r);

        // interfaces: data moved, stalled (valid, not taken), empty: a bubble
        auto flow = [&](int i, bool v, bool y) { pipe[i][v ? !y : 2]++; };
        flow(0, SIG(u_fe__DOT__fn) != 0, SIG(u_fe__DOT__ft) != 0); flow(1, SIG(e_v), SIG(e_r) >> SIG(ft) & 1); flow(2, SIG(j_v), SIG(j_r));
        flow(3, SIG(c_v), SIG(c_r)); flow(4, SIG(op_v), SIG(op_r)); flow(5, SIG(u_rop__DOT__h_v), SIG(u_rop__DOT__h_r));

        // One reason for every clock, from the blend unit upwards: the unit nearest to it that has work.
        int fe = SIG(u_fe__DOT__st), ts = TIL(st), cs = SIG(u_ctl__DOT__cs), y;
        if (SIG(op_v)) y = SIG(op_r) ? 0 : 1;
        else if (cs == 4) y = 12;
        else if (cs != 3) y = 13;
        else if (SIG(pix_busy)) y = SIG(ready) ? 3 : 2;
        else if (!SIG(u_ras__DOT__sc_idle) || SIG(u_ras__DOT__s2_v) || SIG(u_ras__DOT__s3_v) || SIG(u_ras__DOT__s4_v) || SIG(rv_busy)) y = 4;
        else if (SIG(j_v) || SIG(u_ras__DOT__i_v) || SIG(u_ras__DOT__v) || SIG(u_ras__DOT__wv)) y = 5;
        else if (ts != 0) y = 6;
        else if (SIG(e_v)) y = 7;
        else if (fe == 1 || fe == 4) y = 8;
        else if (fe != 0 || SIG(u_fe__DOT__dv) >> 7) y = 9;
        else if (SIG(u_fe__DOT__run) && SIG(u_fe__DOT__fl) != 0 && SIG(u_fe__DOT__fn) == 0) y = 10;
        else y = 11;
        why[kx][y]++;
    }
    // totals of the program: interfaces; reasons for each kind of operation
    uint64_t both = 0, only_f = 0, only_b = 0, none = 0;
    uint64_t pipe[6][3] = {}, why[4][14] = {}, kn[4] = {}, kp[4] = {}, ke[4] = {};
    int kx = 0;
    void print_totals() {
        static const char *const in[] = { "path words -> front end", "edges -> edge store", "edge rows -> rasteriser", "chunks -> pixel stages", "operations -> blend unit", "operations with their line" };
        static const char *const wy[] = { "operation enters the blend unit", "blend unit is full", "set-up of the colour", "pixel stages", "tile is scanned", "edges in the rasteriser",
            "tile lists", "edge is stored", "front end: curve set-up", "front end: points and segments", "front end: waits for memory", "front end: words on their way", "write back, end of memory", "start, end" };
        uint64_t all = 0, k[4] = {};
        for (int i = 0; i < 4; i++) for (uint64_t n : why[i]) { k[i] += n; all += n; }
        if (!all) return;
        fprintf(stderr, "\n%-34s %11s %11s %11s %11s %11s\n", "clocks", "fills", "strokes", "resolve", "clear", "all");
        auto row = [&](const char *n, uint64_t a, uint64_t b, uint64_t c, uint64_t d) { fprintf(stderr, "%-34s %11llu %11llu %11llu %11llu %11llu", n, (unsigned long long)a, (unsigned long long)b, (unsigned long long)c, (unsigned long long)d, (unsigned long long)(a + b + c + d)); };
        for (int y = 0; y < 14; y++) { row(wy[y], why[0][y], why[1][y], why[2][y], why[3][y]); fprintf(stderr, " %5.1f %%\n", 100.0 * (why[0][y] + why[1][y] + why[2][y] + why[3][y]) / all); }
        row("total", k[0], k[1], k[2], k[3]); fprintf(stderr, "\n");
        fprintf(stderr, "front part and back part at work: both %.1f %%, only the front %.1f %%, only the back %.1f %%, none %.1f %%\n", 100.0 * both / all, 100.0 * only_f / all, 100.0 * only_b / all, 100.0 * none / all);
        row("operations", kn[0], kn[1], kn[2], kn[3]); fprintf(stderr, "\n");
        row("edges", ke[0], ke[1], ke[2], ke[3]); fprintf(stderr, "\n");
        if (check) { row("pixels", kp[0], kp[1], kp[2], kp[3]); fprintf(stderr, "\n"); }
        fprintf(stderr, "\n%-34s %11s %11s %11s\n", "interface, % of the clocks", "moved", "stalled", "empty");
        for (int i = 0; i < 6; i++) fprintf(stderr, "%-34s %11.1f %11.1f %11.1f\n", in[i], 100.0 * pipe[i][0] / all, 100.0 * pipe[i][1] / all, 100.0 * pipe[i][2] / all);
        fprintf(stderr, "\n");
    }
    void print_prof() {
        static const char *const sn[] = { "tiles", "segments", "scan", "drain", "edge_side_waits" };
        static const char *const st[] = { "fill", "dump", "flush", "check", "need", "load", "win", "abort", "band", "setup", "sweep", "fb", "next", "done" };
        fprintf(stats, "   edge store:");
        for (int i = 0; i < 14; i++) if (prof[i]) fprintf(stats, " %s %llu", st[i], (unsigned long long)prof[i]);
        fprintf(stats, "\n   front end: %llu edges, waits %llu; raster: %llu jobs, tiler waits %llu, raster waits %llu; blend: %llu ops, %llu jobs, waits %llu (queue full %llu, no line free %llu, line being written %llu, older shape %llu), queue waits for memory %llu; flush %llu; beats read %llu written %llu\n",
            (unsigned long long)prof[18], (unsigned long long)prof[17], (unsigned long long)prof[25], (unsigned long long)prof[16], (unsigned long long)prof[21],
            (unsigned long long)prof[20], (unsigned long long)prof[26], (unsigned long long)prof[19], (unsigned long long)prof[27], (unsigned long long)prof[28], (unsigned long long)prof[29], (unsigned long long)prof[30], (unsigned long long)prof[31], (unsigned long long)prof[22], (unsigned long long)prof[24], (unsigned long long)prof[23]);
        fseek(stats, -1, SEEK_CUR);
        fprintf(stats, "; scan side:");
        for (int i = 0; i < 5; i++) fprintf(stats, " %s=%llu", sn[i], (unsigned long long)prof[32 + i]);
        fprintf(stats, "\n");
    }
#endif

    // After a bus error software has to clear the coverage buffer before the next operation uses it.  In a batch the
    // next one starts by itself, 512 clocks behind the last transaction: the time to do it.
    int err_quiet = 0; long err_done = 0;           // clocks without traffic, errors that have been dealt with
    void clear_after_error(bool moves) {
        if (err_seen < err_done) err_done = 0;
        if (err_seen == err_done) { err_quiet = 0; return; }
        err_quiet = moves || !rd.empty() || !wr.empty() || !aw.empty() || cur_n ? 0 : err_quiet + 1;
        if (err_quiet <= 200) return;
        err_done = err_seen;
        for (window_t &w : win) if (w.write && !strcmp(w.name, "coverage")) {
            if (w.host) memset(w.host, 0, w.size);
            else for (long y = 0; y < w.pic.rows; y++) memset((uint8_t *)w.pic.row0 + y * w.pic.stride, 0, w.pic.bytes);
        }
    }

    // ---- one clock --------------------------------------------------------------------------------------
    // Reads see memory as it is when the request is accepted and writes arrive with their
    // response: the least favourable order the bus allows.
    bool aw_ok = false, ar_ok = false, r_ok = false;     // register port: taken in the last clock
    uint32_t r_data = 0;
    void tick() {
        static size_t pick = 0;
        t.clk = 0;
        t.s_bready = !pause(); t.s_rready = !pause();    // the processor takes its time, too
        t.m_arready = !pause(); t.m_awready = !pause(); t.m_wready = !pause();
        if (ddr) {                                   // room in the queues of the controller, for the longest burst
            ddr_step();
            t.m_arready = t.m_arready && ddr->read_room(128 / ddr->bytes); t.m_awready = t.m_awready && aw.size() < 8; t.m_wready = t.m_wready && wr.size() < 8;
        }
        pick = ddr ? ddr_pick() : 0;
        bool rv = pick < rd.size() && rd[pick].t <= now && !pause();
        if (rv && stall && !ddr) {                           // another ID may overtake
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
            lastr = e + n; b.t = e; b.left = 0; b.tag = ++ddr_tag; b.in = now; b.id = t.m_arid; b.beat = 0; b.beats = n; mem_read(t.m_araddr, b.d, 16 * n); if (ddr) { b.t = NEVER; pieces(t.m_araddr, 16 * n, [&](uint32_t a, int, int k) { b.left += ddr->parts(a, k); ddr->read(a, k, b.tag); }); }
            rd.push_back(b); rb[t.m_arid & 7]++; rbeats += n; if (t.m_arid == 4) tbeats += n;
        }
        if (awo) aw.push_back({ t.m_awaddr, t.m_awid, t.m_awlen + 1 });
        if (wo) {
            if (cur_n == 4) { fprintf(stderr, "vg_sim: write burst too long\n"); abort(); }
            memcpy(cur.d + 16 * cur_n, &t.m_wdata, 16);
            for (int i = 0; i < 16; i++) cur.s[16 * cur_n + i] = t.m_wstrb >> i & 1;
            cur_n++; wbeats++;
            if (t.m_wlast) { cur.beats = cur_n; cur.t = 0; cur.id = 99; cur.sent = false; cur_n = 0; wr.push_back(cur); }
        }
        for (auto &w : wr) {                         // give write data its address
            if (w.id != 99) continue;
            if (aw.empty()) break;
            if (aw.front().beats != w.beats) { fprintf(stderr, "vg_sim: write burst length\n"); abort(); }
            w.id = aw.front().id; w.addr = aw.front().addr; w.t = ddr ? NEVER : now + 10 + (stall ? rs % 40 : 0); aw.pop_front();
        }
        if (bv) { wdone_t &w = wr.front(); mem_write(w.addr, w.d, w.s, 16 * w.beats); wr.pop_front(); }
        aw_ok = t.s_awvalid && t.s_awready; ar_ok = t.s_arvalid && t.s_arready; r_ok = t.s_rvalid && t.s_rready; r_data = t.s_rdata;
        ctx.time(now);                               // the time in messages of the checks: clocks
        t.clk = 1; t.eval();
#ifdef VG_TRACE
        if (vcd) vcd->dump(now * 2);
#endif
        now++;
        clear_after_error(ar || awo || wo || rv || bv);
    }

    // Reset, with the memory system behind it, at any phase of the clock.  All outputs must be
    // inactive at once, without a clock edge.
    void reset() {
        t.clk = rand() & 1; t.eval();
        t.rst_n = 0; t.s_awvalid = t.s_wvalid = t.s_arvalid = 0; t.eval();     // the processor is reset too
        for (int n = rand() % 4;; n--) {
            if (t.m_arvalid || t.m_awvalid || t.m_wvalid || t.s_rvalid || t.s_bvalid || t.s_awready || t.s_wready || t.s_arready || t.irq) { fprintf(stderr, "vg_sim: operation %ld: an output is active during reset\n", op); abort(); }
            if (n <= 0) break;
            t.clk = !t.clk; t.eval();
        }
        rd.clear(); aw.clear(); wr.clear(); cur_n = 0; lastr = 0; if (ddr) ddr->clear();
        t.rst_n = 1; t.eval();
        reset_values(); resets++;
    }

    // ---- registers -----------------------------------------------------------------------------------------
    std::vector<uint32_t> list;                     // register writes of the batch: address, value
    uint64_t busy_t = 0;                            // last sign of progress
    uint64_t cut_at = UINT64_MAX;                   // the reset comes at this clock: writes stop
    void reg_write(uint32_t a, uint32_t v) {
        if (recording) { list.push_back(a); list.push_back(v); return; }
        if (now >= cut_at) return;
        t.s_awaddr = a; t.s_wdata = v; bool ok = false; const uint64_t from = now;
        int part = stall ? rand() % 8 : 0;              // address or data may come first
        t.s_awvalid = part < 4 || part & 1; t.s_wvalid = part < 4 || !(part & 1);
        for (;;) { tick(); ok = aw_ok; if (part >= 4) { part = 0; t.s_awvalid = t.s_wvalid = 1; } if (ok || now >= cut_at) break; if (now - from > 40000000) { fprintf(stderr, "vg_sim: operation %ld: write to register %04x hangs\n", op, a); _Exit(3); } }
        if (ok) t.s_awvalid = t.s_wvalid = 0;        // else it waits until the reset
    }
    uint32_t reg_read(uint32_t a) {
        int more = stall && rand() % 4 == 0;            // a second read may wait behind the first one
        t.s_arvalid = 1; t.s_araddr = a;
        do tick(); while (!ar_ok);
        t.s_arvalid = more;
        for (int got = 0; got <= more; got += r_ok) { tick(); if (ar_ok) t.s_arvalid = 0; }
        return r_data;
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
            if (!known[a / 4] || a == VG_REG_COV_RESOLVE || a == VG_REG_PATH_KICK || (a >= 0x280 && a < 0x400)) continue;   // commands, lists, counters
            uint32_t v = reg_read(a);
            if (v != shadow[a / 4]) { fprintf(stderr, "vg_sim: register %04x reads %08x, written %08x\n", a, v, shadow[a / 4]); bad++; }
            reads++;
        }
    }

    // Registers of an operation that the core does not hold yet.  level() gives the bus address of a mip level.
    struct addr_t { place_t surf, cov, mask; uint32_t eb, path; };
    bool skip(uint32_t a) {
        if (a == VG_REG_FILL_COLOR || (a >= VG_REG_CRAMP_OFFSET(0) && a <= VG_REG_CRAMP_COLOR(15))) return true;      // expanded by the wrapper
        if (a == VG_REG_PATH_KICK || a == VG_REG_COV_RESOLVE || (a >= 0x280 && a < 0x400)) return true;               // commands, lists, counters
        if (a < 0x1000 || a >= 0x2000) return false;
        uint32_t x = a & 0x3FF;                                                                                       // places of textures
        return x == VG_TEX_ORG_Y || x == VG_TEX_LAYOUT || (x >= 0x100 && x < 0x1F0 && (x & 15) < 8);
    }
    template <class F> void load_regs(vg_core_t *c, const addr_t &ad, F level) {
        const uint32_t *r = c->rf;
        auto R = [&](uint32_t a) { return r[a / 4]; };
        for (uint32_t a = 0x50; a < sizeof c->rf; a += 4) {
            if (skip(a) || a == VG_REG_PATH_ADDR || a == VG_REG_PATH_SIZE || a == VG_REG_MASK_ADDR || a == VG_REG_MASK_STRIDE || a == VG_REG_MASK_EN || a == VG_REG_COV_ADDR || a == VG_REG_TILE_LIST_ADDR) continue;
            if (alias && aliased(r, a)) continue;
            put(a, r[a / 4]);
        }
        if (alias && !recording) read_back();
        put(VG_REG_SURF_LAYOUT, (ad.surf.tiled ? VG_LAYOUT_SURF : 0) | (ad.cov.tiled ? VG_LAYOUT_COV : 0) | (ad.mask.tiled ? VG_LAYOUT_MASK : 0));
        put(VG_REG_SURF_ADDR, ad.surf.addr); put(VG_REG_SURF_STRIDE, ad.surf.stride); put(VG_REG_SURF_WIDTH, R(VG_REG_SURF_WIDTH)); put(VG_REG_SURF_HEIGHT, R(VG_REG_SURF_HEIGHT));
        put(VG_REG_COV_ADDR, ad.cov.addr); put(VG_REG_TILE_LIST_ADDR, ad.eb);
        put(VG_REG_MASK_ADDR, ad.mask.addr); put(VG_REG_MASK_STRIDE, ad.mask.stride); put(VG_REG_MASK_EN, (R(VG_REG_MASK_EN) & 1) && c->mask);
        put(VG_REG_PATH_ADDR, ad.path); put(VG_REG_PATH_SIZE, ad.path ? c->path_size : 0);
        put(0x310, nocache);
        levels(c, [&](int u, int l, const pic_t &g) {
            static bool tiles; static int above;         // all levels have the same layout; more rows above level 0
            if (l == 0) {
                uint32_t oy = c->rf[VG_REG_TEX(u, VG_TEX_ORG_Y) / 4] & 7;
                tiles = in_tiles() && !g.tiled; above = tiles && !oy ? rand() % 8 : 0;
                put(VG_REG_TEX(u, VG_TEX_ORG_Y), oy + (uint32_t)above); put(VG_REG_TEX(u, VG_TEX_LAYOUT), tiles || g.tiled);
            }
            place_t p = level(g, tiles, l ? 0 : above);
            put(VG_REG_TEX(u, VG_TEX_LV(l, 0)), p.addr); put(VG_REG_TEX(u, VG_TEX_LV(l, 1)), p.stride);
        });
    }
    // Calls f for every mip level that the operation can use.
    template <class F> void levels(vg_core_t *c, F f) {
        for (int u = 0; u < 2; u++) {
            const uint32_t *q = &c->rf[VG_REG_TEX(u, 0) / 4];
            if (!(u ? c->rf[VG_REG_GRAD_TYPE / 4] == VG_GRAD_PATTERN : c->rf[VG_REG_IMAGE_EN / 4] & 1)) continue;
            int n = (int)q[VG_TEX_LEVELS / 4]; n = n < 1 ? 1 : n > VG_MAX_MIP ? VG_MAX_MIP : n;
            for (int l = 0; l < n; l++) {
                const uint32_t *v = &q[VG_TEX_LV(l, 0) / 4];
                // rows: with those above the image in its storage
                f(u, l, pic_t { c->tex_ptr[u][l], (int32_t)v[1], (long)(int32_t)v[3] + (l ? 0 : (long)(q[VG_TEX_ORG_Y / 4] & 7)),
                    (((size_t)(l ? 0 : q[VG_TEX_ORG_X / 4]) + v[2]) * (1u << (q[0] >> 20 & 7)) + 7) / 8, (q[VG_TEX_LAYOUT / 4] & 1) != 0 });
            }
        }
    }

    // ---- batches: operations that overlap (VG_SIM_BATCH) -------------------------------------------------------------
    // The memory of a batch.  area_t: written by operations; the RTL has its own copy (rtl), `want` is what the
    // program's memory held after the last operation of the C core.  When the program itself changes the memory
    // between two operations, the second one gets a new copy at another address, and the batch goes on.
    // input_t: copy of data that is only read.
    // bus: 0 if the RTL sees the area in tiles only (VG_SIM_TILED); at: the picture that made it, for the RTL.
    struct area_t { const uint8_t *host; std::vector<uint8_t> first, rtl, want; uint32_t bus; bool cov; pic_t pic; place_t at; };
    struct input_t { const uint8_t *host; std::vector<uint8_t> d; uint32_t bus; };
    std::deque<area_t> areas;
    std::deque<input_t> inputs;
    size_t batch_bytes = 0;
    long batch_ops = 0, batch_errs = 0, batch_first = 0, batch_max = 0;
    uint64_t batch_edges = 0;
    bool batch_clean = false;                       // the coverage buffer was empty at the start
    std::vector<uint32_t> base_shadow, base_known;  // registers at the start

    uint32_t new_bus(const uint8_t *host, uint8_t *data, size_t n, bool write, const char *name, bool tiled = false) {
        uint32_t al = ddr && n >= 4096 ? 4096 : tiled ? VG_TILED_ALIGN : 64, bus = ((next_bus + al - 1) & ~(al - 1)) + (uint32_t)((uintptr_t)host & 63);     // same position inside a line
        next_bus = (uint32_t)(((uint64_t)bus + n + 191) & ~63ull);
        win.push_back({ bus, data, n, write, name, 0, 0, {} }); batch_bytes += n;
        return bus;
    }
    area_t *area(const pic_t &g, bool cov) {
        range_t q = range(g);
        if (!q.n) return nullptr;
        for (size_t i = areas.size(); i-- > 0;) if (areas[i].host == q.p && areas[i].want.size() == q.n) {
            const pic_t &p = areas[i].pic;
            if (memcmp(q.p, areas[i].want.data(), q.n) || p.row0 != g.row0 || p.stride != g.stride || p.rows != g.rows || p.bytes != g.bytes || p.tiled != g.tiled) break;
            return &areas[i];
        }
        areas.push_back({ q.p, std::vector<uint8_t>(q.p, q.p + q.n), {}, {}, 0, cov, g, {} });
        area_t &a = areas.back(); a.rtl = a.want = a.first;
        const char *name = cov ? "coverage" : "surface";
        if (in_tiles() && !g.tiled) {
            pic_t d = g; d.row0 = a.rtl.data() + (g.row0 - q.p);
            a.at = map_tiles(d, 0, VG_TILED_STRIDE(g.bytes), true, name); batch_bytes += q.n;
        } else {
            a.bus = new_bus(q.p, a.rtl.data(), q.n, true, name, g.tiled);
            a.at = { a.bus + (uint32_t)(g.row0 - q.p), (uint32_t)g.stride, g.tiled, 0 };
        }
        return &a;
    }
    // Copy of data that is read: where it is, and its bus address (0: none yet).
    uint8_t *input(range_t q, uint32_t &bus) {
        for (area_t &a : areas) if (q.p >= a.host && q.p + q.n <= a.host + a.want.size() && !memcmp(q.p, a.want.data() + (q.p - a.host), q.n)) {     // drawn by this batch
            bus = a.bus ? a.bus + (uint32_t)(q.p - a.host) : 0; return a.rtl.data() + (q.p - a.host);
        }
        for (input_t &i : inputs) if (q.p >= i.host && q.p + q.n <= i.host + i.d.size() && !memcmp(q.p, i.d.data() + (q.p - i.host), q.n)) {
            bus = i.bus ? i.bus + (uint32_t)(q.p - i.host) : 0; return i.d.data() + (q.p - i.host);
        }
        inputs.push_back({ q.p, std::vector<uint8_t>(q.p, q.p + q.n), 0 });
        bus = 0; return inputs.back().d.data();
    }
    place_t input(const pic_t &g, bool tiles, int above, const char *name) {
        range_t q = range(g);
        if (!q.n) return { 0, 0, false, 0 };
        uint32_t bus; uint8_t *data = input(q, bus);
        if (tiles && !g.tiled) { pic_t d = g; d.row0 = data + (g.row0 - q.p); return map_tiles(d, above, VG_TILED_STRIDE(g.bytes), false, name); }
        if (!bus || (g.tiled && bus % VG_TILED_ALIGN)) {
            bus = new_bus(q.p, data, q.n, false, name, g.tiled);
            for (input_t &i : inputs) if (i.d.data() == data && i.d.size() == q.n) i.bus = bus;
        }
        return { bus + (uint32_t)(g.row0 - q.p), (uint32_t)g.stride, g.tiled, 0 };
    }
    int record(vg_core_t *c, op_e kind) {
        const uint32_t *r = c->rf;
        auto R = [&](uint32_t a) { return r[a / 4]; };
        long w = R(VG_REG_SURF_WIDTH), h = R(VG_REG_SURF_HEIGHT), ns = R(VG_REG_SURF_SAMPLES);
        if (ns != 4 && ns != 32) ns = 1;
        int mb = R(VG_REG_MASK_BITS) == 1 ? 1 : R(VG_REG_MASK_BITS) == 4 ? 4 : 8;
        uint32_t lay = R(VG_REG_SURF_LAYOUT);
        pic_t surf = { c->surf, c->surf_stride, h, ((size_t)w * ns * (1u << (R(VG_REG_SURF_PIXBITS) >> 20 & 7)) + 7) / 8, (lay & VG_LAYOUT_SURF) != 0 };
        pic_t cov = { (const uint8_t *)c->cov, lay & VG_LAYOUT_COV ? (int64_t)VG_TILED_STRIDE(w * 4) : w * 4, h, (size_t)w * 4, (lay & VG_LAYOUT_COV) != 0 };
        pic_t mask = { c->mask, c->mask_stride, h, (size_t)(w * (ns > 1 ? ns : mb) + 7) / 8, (lay & VG_LAYOUT_MASK) != 0 };
        range_t path = { c->path, c->path && kind == OP_DRAW ? c->path_size : 0 };
        if (batch_bytes > (48u << 20)) flush();
        if (!batch_ops) {
            win.clear(); next_bus = 0x10000000u; batch_first = op;
            map(ebuf, (size_t)VG_MAX_EDGES * 32 + 64, true, "edge buffer");
            batch_max = stall ? 1 + rand() % batch : batch;
            batch_clean = c->cx0 == INT32_MAX;
            base_shadow = shadow; base_known = known;
        }
        recording = true;
        addr_t ad;
        area_t *as = area(surf, false), *ac = area(cov, true);
        ad.surf = as ? as->at : place_t {}; ad.cov = ac ? ac->at : place_t {}; ad.eb = (win[0].bus + 63) & ~63u;
        ad.mask = input(mask, in_tiles(), 0, "mask"); ad.path = input({ path.p, 0, 1, path.n, false }, false, 0, "path").addr;
        load_regs(c, ad, [&](const pic_t &g, bool tiles, int above) { return input(g, tiles, above, "texture"); });
        if (kind == OP_RESOLVE) reg_write(VG_REG_COV_RESOLVE, 1); else if (kind == OP_DRAW && rand() % 2) reg_write(VG_REG_PATH_KICK, 1); else reg_write(VG_REG_CTRL, kind == OP_CLEAR ? VG_CTRL_CLEAR : VG_CTRL_START);
        recording = false;

        if (!c->edge) { c->edge = ref.edge; c->tile_head = ref.tile_head; }       // fuzz.c has none
        int e = kind == OP_DRAW ? ref_draw(c) : kind == OP_CLEAR ? ref_clear(c) : ref_resolve(c);
        while (e & VGC_NEED_IDS) {
            c->tile_ids = (uint32_t *)realloc(c->tile_ids, 4 * (size_t)c->tile_ids_need); c->tile_ids_cap = c->tile_ids_need;
            e = ref_resume(c);
        }
        for (area_t *a : { as, ac }) if (a) memcpy(a->want.data(), a->host, a->want.size());
        batch_errs += e != 0; if (kind != OP_RESOLVE) batch_edges += c->perf_edges;
        op++;
        if (++batch_ops >= batch_max) flush();
        return e;
    }
    // Gives the batch to the core and waits.  False: the reset time came first.
    bool play(uint32_t list_bus) {
        size_t n = list.size() / 2;
        busy_t = now;
        reg_write(VG_REG_IRQ_ENABLE, by_list ? VG_IRQ_LIST_DONE : 0); known[VG_REG_IRQ_ENABLE / 4] = 0;
        for (uint32_t a : { VG_REG_PERF_CYCLES, VG_REG_PERF_EDGES, VG_REG_PERF_CACHE_HIT, VG_REG_PERF_CACHE_MISS }) reg_write(a, 0);
        t_start = now;
        uint64_t act = 0;
        auto step = [&] {
            tick();
#ifdef VG_PROF
            sample();
#endif
            uint64_t a = wbeats + rbeats;
            if (a != act) { act = a; busy_t = now; }
            if (now - busy_t > (err_seen ? 20000 : 4000000)) { fprintf(stderr, "vg_sim: batch of operation %ld hangs\n", batch_first); finish_trace(); _Exit(3); }
            return now < cut_at;
        };
        bool poke = stall && rand() % 4 == 0;
        if (by_list) {
            reg_write(VG_REG_LIST_ADDR, list_bus); reg_write(VG_REG_LIST_SIZE, (uint32_t)n);
            t_start = now;
            reg_write(VG_REG_LIST_KICK, 1);
            while (!t.irq) {
                if (!step()) return false;
                if (poke) reg_write(VG_REG_IRQ_STATUS, 0);               // clears nothing, also not an event of this clock
                if (stall && rand() % 500 == 0 && !t.irq) {              // software looks at STATUS from time to time
                    uint32_t s = reg_read(VG_REG_STATUS);
                    if (s & VG_STATUS_IDLE) for (int i = 0; i < 4; i++) tick();
                    if ((s & VG_STATUS_IDLE && !t.irq) || (!(s & VG_STATUS_IDLE) && s & (VG_STATUS_ERROR | VG_STATUS_BUS_ERROR))) { fprintf(stderr, "vg_sim: status %08x while a list is running\n", s); abort(); }
                }
            }
        } else {
            for (size_t i = 0; i < n; i++) { reg_write(list[2 * i], list[2 * i + 1]); if (now >= cut_at) return false; }
            busy_t = now;
            while (!(reg_read(VG_REG_STATUS) & VG_STATUS_IDLE)) for (int i = 0; i < 50; i++) if (!step()) return false;
        }
        return true;
    }
    uint64_t t_start = 0;
    // Back to the start of the batch: memory and registers.
    void rewind() {
        for (area_t &a : areas) a.rtl.assign(a.first.begin(), a.first.end());
        for (uint32_t a = 0x20; a < base_known.size() * 4; a += 4) {
            bool tex = a >= 0x1000 && a < 0x2000;
            if ((skip(a) && !tex) || (a >= VG_REG_SCISSOR_X && a <= VG_REG_SCISSOR_H) || !base_known[a / 4]) continue;
            reg_write(a, base_shadow[a / 4]);
        }
        reg_write(0x310, nocache);
    }
    void flush() {
        if (!batch_ops) return;
        std::vector<uint32_t> mem = list; while (mem.size() % 16) mem.push_back(0xDEADBEEF);
        uint32_t list_bus = map(nullptr, 0, false, "command list");
        list_bus = (list_bus + 63) & ~63u; win.back() = { list_bus, (uint8_t *)mem.data(), list.size() * 4, false, "command list", 0, 0, {} }; next_bus = (uint32_t)(list_bus + mem.size() * 4 + 128);
        std::vector<uint32_t> end_shadow = shadow, end_known = known;
        auto ack = [&] {
            reg_write(VG_REG_IRQ_STATUS, 0xFFFFFFFFu); tick(); tick(); tick();
            if (t.irq || !rd.empty() || !wr.empty() || !aw.empty() || cur_n) { fprintf(stderr, "vg_sim: batch of operation %ld: open transactions at its end\n", batch_first); abort(); }
        };
        // Resets and bus errors: the core must recover; then everything is done again.  The registers must be
        // known (no aliases), and the core forgets which part of the coverage buffer is in use.
        if (cut && !alias && batch_clean && rand() % 100 < cut) {
            cut_at = now + rand() % (1l << (6 + rand() % 14));
            bool ended = play(list_bus);
            cut_at = UINT64_MAX;
            if (ended) ack();
            reset();
            std::fill(known.begin(), known.end(), 0);
            rewind();
        }
        if (buserr && !alias && batch_clean && rand() % 100 < buserr) {
            err_n = 1l << rand() % 14; err_kind = rand() % 3; err_seen = 0;
            play(list_bus);
            long seen = err_seen; uint64_t stop = now - err_t; err_n = 0; err_seen = 0;
            uint32_t s = reg_read(VG_REG_STATUS), q = reg_read(VG_REG_IRQ_STATUS);
            if (seen) {
                errs++; if (by_list) err_max = std::max(err_max, stop);   // without a list the other operations follow
                if ((by_list && s != (VG_STATUS_IDLE | VG_STATUS_ERROR | VG_STATUS_BUS_ERROR)) || !(q & VG_IRQ_BUS_ERROR) || !(q & VG_IRQ_ERROR)) { fprintf(stderr, "vg_sim: batch of operation %ld: status %08x irq %08x after a bus error\n", batch_first, s, q); abort(); }
            } else if (s & VG_STATUS_BUS_ERROR || q & VG_IRQ_BUS_ERROR) { fprintf(stderr, "vg_sim: batch of operation %ld: bus error reported without one\n", batch_first); abort(); }
            ack();
            std::fill(known.begin(), known.end(), 0);
            rewind();
        }
        play(list_bus);
        uint64_t cyc = now - t_start;
        busy_clocks += cyc; batches++;
        uint32_t s = reg_read(VG_REG_STATUS), q = reg_read(VG_REG_IRQ_STATUS), ne = reg_read(VG_REG_PERF_EDGES), pos = reg_read(VG_REG_LIST_POS);
        uint32_t want_s = VG_STATUS_IDLE | (batch_errs ? VG_STATUS_ERROR : 0);
        uint32_t want_q = VG_IRQ_DONE | VG_IRQ_FE_DONE | VG_IRQ_BE_DONE | (by_list ? VG_IRQ_LIST_DONE : 0) | (batch_errs ? VG_IRQ_ERROR : 0);
        // in a batch of register writes the core may be idle between two operations; then STATUS shows only the last ones
        if ((by_list ? s != want_s : (s & ~VG_STATUS_ERROR) != VG_STATUS_IDLE) || q != want_q || (!batch_errs && ne != (uint32_t)batch_edges) || (by_list && pos != list.size() / 2)) {
            fprintf(stderr, "vg_sim: operations %ld to %ld: status %08x instead of %08x, irq %08x instead of %08x, edges %u instead of %llu, list position %u of %zu\n",
                batch_first, op - 1, s, want_s, q, want_q, ne, (unsigned long long)batch_edges, pos, list.size() / 2);
            bad++;
        }
        ack();
        for (area_t &a : areas) if (a.rtl != a.want) {
            size_t i = 0, nd = 0; while (a.rtl[i] == a.want[i]) i++;
            for (size_t k = 0; k < a.rtl.size(); k++) nd += a.rtl[k] != a.want[k];
            if (bad++ < env("VG_SIM_MAXDIFF", 10)) fprintf(stderr, "vg_sim: operations %ld to %ld: the %s differs in %zu of %zu bytes, first at %zu: RTL %02x C %02x\n", batch_first, op - 1, a.cov ? "coverage" : "surface", nd, a.rtl.size(), i, a.rtl[i], a.want[i]);
        }
        if (stats) fprintf(stats, "batch %ld+%ld entries=%zu clocks=%llu edges=%u\n", batch_first, batch_ops, list.size() / 2, (unsigned long long)cyc, ne);
        shadow = end_shadow; known = end_known;
        reg_write(VG_REG_IRQ_ENABLE, 0); known[VG_REG_IRQ_ENABLE / 4] = 0;
        batch_ops = batch_errs = 0; batch_edges = 0; batch_bytes = 0;
        areas.clear(); inputs.clear(); list.clear(); win.clear();
        if (alias) read_back();
    }

    // ---- one operation --------------------------------------------------------------------------------------------
    int run(vg_core_t *c, op_e kind) {
        if (batch) return record(c, kind);
        const uint32_t *r = c->rf;
        auto R = [&](uint32_t a) { return r[a / 4]; };
        long w = R(VG_REG_SURF_WIDTH), h = R(VG_REG_SURF_HEIGHT), ns = R(VG_REG_SURF_SAMPLES);
        if (ns != 4 && ns != 32) ns = 1;
        int mb = R(VG_REG_MASK_BITS) == 1 ? 1 : R(VG_REG_MASK_BITS) == 4 ? 4 : 8;
        uint32_t lay = R(VG_REG_SURF_LAYOUT);
        pic_t surf = { c->surf, c->surf_stride, h, ((size_t)w * ns * (1u << (R(VG_REG_SURF_PIXBITS) >> 20 & 7)) + 7) / 8, (lay & VG_LAYOUT_SURF) != 0 };
        pic_t cov = { (const uint8_t *)c->cov, lay & VG_LAYOUT_COV ? (int64_t)VG_TILED_STRIDE(w * 4) : w * 4, h, (size_t)w * 4, (lay & VG_LAYOUT_COV) != 0 };
        pic_t mask = { c->mask, c->mask_stride, h, (size_t)(w * (ns > 1 ? ns : mb) + 7) / 8, (lay & VG_LAYOUT_MASK) != 0 };
        win.clear(); next_bus = 0x10000000u;
        addr_t ad;
        ad.surf = map_pic(surf, in_tiles(), 0, true, "surface");
        ad.cov = map_pic(cov, in_tiles(), 0, true, "coverage");
        ad.eb = (map(ebuf, (size_t)VG_MAX_EDGES * 32, true, "edge buffer") + 63) & ~63u;
        ad.mask = map_pic(mask, in_tiles(), 0, false, "mask");
        ad.path = c->path && c->path_size && kind == OP_DRAW ? map(c->path, c->path_size, false, "path") : 0;

        auto level = [&](const pic_t &g, bool tiles, int above) { return map_pic(g, tiles, above, false, "texture"); };
        std::vector<window_t> base = win; uint32_t base_bus = next_bus;
        auto load = [&] {
            win = base; next_bus = base_bus;
            load_regs(c, ad, level);
            put(VG_REG_IRQ_ENABLE, VG_IRQ_DONE);
            reg_write(VG_REG_PERF_CYCLES, 0); reg_write(VG_REG_PERF_EDGES, 0); reg_write(VG_REG_PERF_CACHE_HIT, 0); reg_write(VG_REG_PERF_CACHE_MISS, 0);
        };
        auto start = [&] { if (kind == OP_RESOLVE) reg_write(VG_REG_COV_RESOLVE, 1); else reg_write(VG_REG_CTRL, kind == OP_CLEAR ? VG_CTRL_CLEAR : VG_CTRL_START); };
        load();

        uint8_t *s0 = (uint8_t *)range(surf).p; size_t sn = range(surf).n, cn = range(cov).n;
        if (cut && rand() % 100 < cut) {
            std::vector<uint8_t> k(s0, s0 + sn);
            start();
            for (long n = rand() % (1l << (4 + rand() % 12)); n > 0 && !t.irq; n--) tick();
            reset();
            memcpy(s0, k.data(), sn);
            // The core has forgotten which part of the coverage buffer is in use: software clears the buffer.
            if (c->cov) memset(c->cov, 0, cn);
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
            for (bool poke = rand() % 4 == 0; !t.irq; ) { tick(); if (poke) reg_write(VG_REG_IRQ_STATUS, 0); if (now - (err_seen ? err_t : g) > (err_seen ? 20000 : 40000000)) { fprintf(stderr, "vg_sim: operation %ld (%s) hangs after a bus error\n", op, op_name[kind]); _Exit(3); } }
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
            if (c->cov) memset(c->cov, 0, cn);     // software clears the coverage buffer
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
            if (sn) ref.surf = copy_s.data() + (c->surf - s0);
            if (c->cov) { copy_c.assign(c->cov, c->cov + cn / 4); ref.cov = copy_c.data(); }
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
        kx = kind == OP_CLEAR ? 3 : kind == OP_RESOLVE ? 2 : R(VG_REG_RASTER_SINK) & 1;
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
        kn[kx]++; kp[kx] += px; ke[kx] += kind == OP_RESOLVE ? 0 : ne;
#endif
        if (check) {
            bool ds = sn && memcmp(s0, copy_s.data(), sn), dc = c->cov && memcmp(c->cov, copy_c.data(), cn);
            bool de = err != (e != 0) || (kind != OP_RESOLVE && !e && ne != ref.perf_edges);
            if (ds || dc || de) {
                if (bad++ < env("VG_SIM_MAXDIFF", 10)) {
                    fprintf(stderr, "vg_sim: operation %ld (%s, %ldx%ld ns %ld bpp %d, sink %u, paint %u, image %u mode %u, blend %u, mask %u/%d, xform %u, tiles %u) differs:%s%s%s\n", op, op_name[kind], w, h, ns, 1 << (R(VG_REG_SURF_PIXBITS) >> 20 & 7),
                        R(VG_REG_RASTER_SINK) & 1, R(VG_REG_GRAD_TYPE), R(VG_REG_IMAGE_EN) & 1, R(VG_REG_IMAGE_MODE) & 3, R(VG_REG_BLEND_MODE), shadow[VG_REG_MASK_EN / 4], mb, R(VG_REG_COLOR_XFORM_EN) & 1, shadow[VG_REG_SURF_LAYOUT / 4], ds ? " surface" : "", dc ? " coverage" : "", de ? " status" : "");
                    if (de) fprintf(stderr, "  error RTL %d C %x, edges RTL %u C %u\n", err, e, ne, ref.perf_edges);
                    int k = 0; size_t nd = 0;
                    for (size_t i = 0; i < sn; i++) nd += s0[i] != copy_s[i];
                    for (size_t i = 0; ds && i < sn && k < 4; i++) if (s0[i] != copy_s[i]) {
                        size_t o = (size_t)(c->surf_stride < 0 ? -(int64_t)c->surf_stride : c->surf_stride); long y = (long)(i / o); if (c->surf_stride < 0) y = h - 1 - y;
                        fprintf(stderr, "  row %ld byte %zu: RTL %02x C %02x (%zu bytes differ)\n", y, i % o, s0[i], copy_s[i], nd); k++; }
                    for (size_t i = 0; dc && i < cn / 4 && k < 8; i++) if (c->cov[i] != copy_c[i]) { fprintf(stderr, "  coverage word %zu of rows of %ld: RTL %08x C %08x\n", i, (long)cov.stride / 4, c->cov[i], copy_c[i]); k++; }
                }
                if (env("VG_SIM_STOP", 0)) _Exit(1);
                memcpy(s0, copy_s.data(), sn);                           // go on from the correct picture
                if (c->cov) memcpy(c->cov, copy_c.data(), cn);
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
