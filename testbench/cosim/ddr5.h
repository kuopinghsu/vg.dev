/*
 * ddr5.h - timing model of a DDR5 memory with its controller, behind the AXI port of the core.
 *
 * ramulator.cpp has another controller with the same interface, Ramulator 2, for comparison.
 *
 * It answers one question: when is a read or a write done?  It holds no data; vg_sim.cpp does.
 * One channel, one rank of x16 chips with 16 Gbit: one chip (16 bits) or two (32 bits, like one
 * half of a DIMM).  Each chip has 4 bank groups of 4 banks and pages of 2 KB.
 *
 *   AXI --> read queue ---+--> scheduler --> commands: ACT RD WR PRE REF
 *       --> write queue --+
 *
 * Controller:
 *   - A read or write is cut into bursts of 16 transfers: 32 bytes with 16 bits, 64 bytes with 32.
 *   - Requests to open pages go first, otherwise the oldest one.  A request that has waited for
 *     AGE clocks is not overtaken any more in its bank.
 *   - Pages stay open until another page of the bank is needed, or until the refresh.
 *   - Writes wait in their queue and are acknowledged there.  They go to the memory when the queue
 *     is 3/4 full or no reads have been waiting for a while.  A read of bytes that wait in the write queue
 *     gets them from there if one write has all of them, else it waits for these writes.
 *   - All banks are refreshed together every 3.9 us.
 *
 * Address map, from the lowest bits on (map):
 *   BG    burst, bank group, column, bank, row: addresses in a row use all bank groups, which is the
 *         fastest way to read them.  4 pages are open next to each other: 8 KB or 16 KB
 *   PAGE  burst, column, bank group, bank, row: every page is one piece of 2 KB or 4 KB
 * The lowest bits of the row are added (XOR) to the bank, so pictures behind each other in memory don't
 * always meet in the same bank.
 *
 * Timing in clocks of the memory (nCK): JEDEC speed bins 4800B and 3200B.  The rules below are in
 * ddr5_test.cpp a second time, written independently, and are checked there for every command.
 */
#ifndef DDR5_H
#define DDR5_H
#include <algorithm>
#include <cstdint>
#include <deque>
#include <vector>

struct ddr5_time_t {
    int CL, CWL, RCD, RP, RAS, RC;      // read and write latency; ACT to RD/WR, PRE to ACT, ACT to PRE, ACT to ACT
    int RRD_S, RRD_L, FAW;              // ACT to ACT in another, in the same bank group; window for 4 ACT
    int CCD_S, CCD_L;                   // RD to RD
    int CCD_LW, CCD_LWM;                // WR to WR in the same bank group: whole burst; with masked bytes, which the
                                        // chip has to read first because of its error correction
    int WTR_S, WTR_L, RTP, WR;          // end of write data to RD; RD to PRE; end of write data to PRE
    int RFC, REFI;                      // length of a refresh, time between them
    int RTW() const { return CL + BL + 4 - CWL; }       // RD to WR: the data bus turns round
    enum { BL = 8, CMD = 2 };           // clocks per burst; clocks per command
};

// Pictures cut into other tiles than those of the core, to see what the memory makes of them.  The core
// goes on with its own (256 bytes, 8 rows), and every address is moved on its way to the memory model.
struct tile_shape_t {
    uint32_t w = 0, h = 0;                              // bytes, a multiple of 64 (0: a whole row of the picture); rows
    bool on() const { return h != 0; }
    uint32_t width(uint32_t stride) const { return w ? w : stride; }
    uint32_t stride(uint32_t stride) const { return (stride + width(stride) - 1) / width(stride) * width(stride); }
    size_t size(uint32_t s, uint32_t rows) const { return (size_t)stride(s) * ((rows + h - 1) / h * h); }
    // Byte o of a picture in the tiles of the core: where is it, and how many bytes follow it there (k)?
    size_t at(uint32_t s, size_t o, size_t &k) const {
        const size_t band = 8 * (size_t)s, in = o % band, x = in / 2048 * 256 + in % 256, y = o / band * 8 + in / 256 % 8, tw = width(s);
        k = std::min(256 - in % 256, tw - x % tw);
        return y / h * h * stride(s) + x / tw * tw * h + y % h * tw + x % tw;
    }
};

struct ddr5_t {
    enum { BGS = 4, BAS = 4, BANKS = BGS * BAS, COLS = 64, QUEUE = 64, HIGH = 48, LOW = 16, IDLE = 100, AGE = 4000 };
    enum cmd_e { ACT, RD, WR, PRE, PREA, REF };
    enum map_e { MAP_BG, MAP_PAGE };
    struct cmd_t { uint64_t t; cmd_e c; int bank, row, col; bool masked; };
    struct where_t { int bank, row, col; };
    struct req_t { uint64_t burst, in, seq; where_t w; uint32_t tag; bool masked, full, act; };
    struct done_t { uint64_t t; uint32_t tag; };
    struct count_t { uint64_t reads, writes, rd_miss, wr_miss, act, ref, forwarded, wait, clocks; };

    const int bits, bytes;              // width; bytes per burst
    const map_e map;
    ddr5_time_t T;
    uint64_t ck = 0;                    // clocks of the memory
    count_t n = {};
    std::vector<done_t> done;           // bursts read: when their last data are there, and for whom
    std::vector<cmd_t> *log = nullptr;

    static bool speed_ok(long mt) { return mt == 4800 || mt == 3200; }
    static ddr5_time_t timing(long mt) {
        if (mt == 3200) return { 26, 24, 26, 26, 52, 78, 8, 8, 40, 8, 8, 16, 32, 4, 16, 12, 48, 472, 6240 };
        return { 40, 38, 39, 39, 77, 116, 8, 12, 40, 8, 12, 24, 48, 6, 24, 18, 72, 708, 9360 };
    }
    virtual ~ddr5_t() {}
    virtual const char *name() const { return "ddr5.h"; }
    virtual const char *kind() const { return "DDR5"; }
    int per_ck = 2, burst_ck = ddr5_time_t::BL;          // transfers per clock, clocks per burst
    ddr5_t(long mt, int width, map_e m) : bits(width), bytes(2 * width), map(m), T(timing(mt)) { ref_at = T.REFI; }
    ddr5_t(map_e m, int width, int burst) : bits(width), bytes(burst), map(m), T(timing(4800)) { ref_at = T.REFI; }    // other memories

    virtual where_t where(uint64_t addr) const {
        uint64_t a = addr / bytes;
        int bg, col, ba, row;
        if (map == MAP_BG) { bg = a % BGS; a /= BGS; col = a % COLS; a /= COLS; }
        else { col = a % COLS; a /= COLS; bg = a % BGS; a /= BGS; }
        ba = a % BAS; row = (int)(a / BAS);
        bg ^= row % BGS; ba ^= row / BGS % BAS;
        return { bg * BAS + ba, row, col };
    }

    // ---- requests ----------------------------------------------------------------------------------
    // Bursts that n bytes at addr touch; is there room for so many?
    int parts(uint64_t addr, int n) const { return (int)((addr + n - 1) / bytes - addr / bytes) + 1; }
    virtual bool read_room(int k) const { return (int)rq.size() + k <= QUEUE; }
    virtual bool write_room(int k) const { return (int)wq.size() + k <= QUEUE; }
    virtual void read(uint64_t addr, int len, uint32_t tag) {
        for (uint64_t b = addr / bytes; b <= (addr + len - 1) / bytes; b++) {
            const req_t *w = nullptr;
            for (const req_t &q : wq) if (q.burst == b) w = &q;         // the youngest write counts
            if (w && w->full) { n.forwarded++; done.push_back({ ck, tag }); continue; }
            rq.push_back({ b, ck, w ? w->seq : 0, where(b * bytes), tag, false, false, false });
        }
    }
    // s: write enables of the bytes
    virtual void write(uint64_t addr, const uint8_t *s, int len) {
        for (uint64_t b = addr / bytes; b <= (addr + len - 1) / bytes; b++) {
            int k = 0;
            for (int i = 0; i < len; i++) k += s[i] && (addr + i) / bytes == b;
            if (k) wq.push_back({ b, ck, ++seq, where(b * bytes), 0, k < bytes, k == bytes, false });
        }
    }
    virtual bool idle() const { return rq.empty() && wq.empty(); }
    virtual void clear() { rq.clear(); wq.clear(); done.clear(); }

    // ---- one clock of the memory ---------------------------------------------------------------------
    virtual void step() {
        ck++; n.clocks++;
        if (!rq.empty()) empty_since = ck;
        if (ck < cmd_ok) return;
        if (ck >= ref_at) { refresh(); return; }
        // reads or writes?  hold: a read waits for a write
        bool hold = false;
        for (const req_t &q : rq) hold |= waits(q);
        if (!writing) writing = !wq.empty() && (wq.size() >= HIGH || hold || ck - empty_since > IDLE);
        else if (wq.empty() || (wq.size() <= LOW && !rq.empty() && !hold)) writing = false;
        serve(writing ? wq : rq);
    }

private:
    struct bank_t { int row = -1; uint64_t act_ok = 0, col_ok = 0, pre_ok = 0; };
    struct group_t { uint64_t act_ok = 0, rd_ok = 0, wr_ok = 0, wrm_ok = 0; };
    std::deque<req_t> rq, wq;                           // oldest first
    bank_t bank[BANKS];
    group_t group[BGS];
    uint64_t cmd_ok = 0, act_ok = 0, rd_ok = 0, wr_ok = 0, act_t[4] = {}, ref_at, seq = 0, empty_since = 0;
    int act_n = 0;
    bool writing = false;

    static void later(uint64_t &a, uint64_t b) { if (a < b) a = b; }
    void issue(cmd_e c, int b, int row, int col, bool masked = false) {
        cmd_ok = ck + T.CMD;
        if (log) log->push_back({ ck, c, b, row, col, masked });
    }
    bool waits(const req_t &q) const { return q.seq && !wq.empty() && wq.front().seq <= q.seq && pending(q.seq); }
    bool pending(uint64_t s) const { for (const req_t &w : wq) if (w.seq == s) return true; return false; }

    void refresh() {
        bool open = false;
        for (const bank_t &b : bank) { if (ck < b.pre_ok && b.row >= 0) return; open |= b.row >= 0; }
        if (open) {
            for (bank_t &b : bank) if (b.row >= 0) { b.row = -1; later(b.act_ok, ck + T.RP); }
            issue(PREA, -1, -1, -1);
            return;
        }
        for (const bank_t &b : bank) if (ck < b.act_ok) return;
        for (bank_t &b : bank) b.act_ok = ck + T.RFC;
        issue(REF, -1, -1, -1);
        ref_at += T.REFI; n.ref++;
    }

    void serve(std::deque<req_t> &q) {
        const bool w = &q == &wq;
        // A request that finds its page open goes first.  Meanwhile: the oldest request of every
        // bank that needs another page, if nobody needs the open one.
        int first[BANKS];
        bool used[BANKS] = {}, stop[BANKS] = {};
        for (int &f : first) f = -1;
        for (size_t i = 0; i < q.size(); i++) {
            const req_t &r = q[i];
            const int b = r.w.bank;
            if (stop[b] || (!w && waits(r))) continue;
            if (bank[b].row == r.w.row) {
                used[b] = true;
                const group_t &g = group[b / BAS];
                if (ck >= bank[b].col_ok && (w ? ck >= wr_ok && ck >= (r.masked ? g.wrm_ok : g.wr_ok) : ck >= rd_ok && ck >= g.rd_ok)) { column(q, i, w); return; }
            } else {
                if (first[b] < 0) first[b] = (int)i;
                if (ck - r.in > AGE) stop[b] = true;
            }
        }
        int best = -1;
        bool close = false;
        for (int b = 0; b < BANKS; b++) {
            if (first[b] < 0 || used[b] || (best >= 0 && first[b] > best)) continue;
            if (bank[b].row >= 0) { if (ck >= bank[b].pre_ok) { best = first[b]; close = true; } }
            else if (ck >= bank[b].act_ok && ck >= act_ok && ck >= group[b / BAS].act_ok && (act_n < 4 || ck >= act_t[act_n % 4] + T.FAW)) { best = first[b]; close = false; }
        }
        if (best < 0) return;
        req_t &r = q[best];
        bank_t &k = bank[r.w.bank];
        if (close) {
            k.row = -1; later(k.act_ok, ck + T.RP);
            issue(PRE, r.w.bank, -1, -1);
        } else {
            k.row = r.w.row; k.col_ok = ck + T.RCD; k.pre_ok = ck + T.RAS; k.act_ok = ck + T.RC;
            act_ok = ck + T.RRD_S; group[r.w.bank / BAS].act_ok = ck + T.RRD_L; act_t[act_n++ % 4] = ck;
            r.act = true; n.act++;
            issue(ACT, r.w.bank, r.w.row, -1);
        }
    }

    void column(std::deque<req_t> &q, size_t i, bool w) {
        const req_t r = q[i];
        bank_t &k = bank[r.w.bank];
        group_t &g = group[r.w.bank / BAS];
        issue(w ? WR : RD, r.w.bank, r.w.row, r.w.col, r.masked);
        if (w) {
            const uint64_t end = ck + T.CWL + T.BL;             // of the data
            later(wr_ok, ck + T.CCD_S); g.wr_ok = ck + T.CCD_LW; g.wrm_ok = ck + T.CCD_LWM;
            later(rd_ok, end + T.WTR_S); later(g.rd_ok, end + T.WTR_L); later(k.pre_ok, end + T.WR);
            n.writes++; n.wr_miss += r.act;
        } else {
            later(rd_ok, ck + T.CCD_S); later(g.rd_ok, ck + T.CCD_L); later(wr_ok, ck + T.RTW()); later(k.pre_ok, ck + T.RTP);
            n.reads++; n.rd_miss += r.act; n.wait += ck - r.in;
            done.push_back({ ck + T.CL + T.BL, r.tag });
        }
        q.erase(q.begin() + (long)i);
    }
};

// Another model, if one is linked: ramulator.cpp sets this.  kind: see there.
inline ddr5_t *(*ddr5_other)(const char *kind, long mt, int bits, ddr5_t::map_e m) = nullptr;
#endif
