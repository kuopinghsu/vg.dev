/*
 * ddr5_test.cpp - checks the DDR5 model (ddr5.h) without the core.
 *
 *   1. Random reads and writes.  Every command is compared with all commands before it, pair by pair, with
 *      a table of the smallest distances that is written a second time (ddr5_check.h), in ns where JEDEC does.  Pages,
 *      data bus and refresh are followed separately.
 *   2. Every request is carried out exactly once, at the right place, and reads after earlier writes to the
 *      same address.
 *   3. Bandwidth and latency of simple patterns against numbers that follow from the timing.
 *   4. The check itself: the model runs with one wrong timing value after the other, and the
 *      check must find every one of them.
 *
 * Exit code 0: everything as expected.
 */
#include "ddr5_check.h"
#include <map>
#include <set>
#include <string>
#include <tuple>

struct run_t {
    std::string wrong;                                  // first broken rule
    double busy = 0, wait_max = 0;
};

// pat(i, addr, len, write, full): request i
template <class F> static run_t run(D &d, const rules_t &r, int n, F pat) {
    run_t o;
    std::vector<D::cmd_t> log;
    d.log = &log;
    std::map<uint32_t, int> left;                       // parts of the reads that are missing
    std::map<uint64_t, uint64_t> last_write;            // burst: number of its last write request
    std::map<uint64_t, std::vector<std::pair<bool, uint64_t>>> want;     // burst: its accesses in order (write, writes before)
    std::set<std::tuple<int, int, int>> seen;
    uint64_t reads = 0, writes = 0, fwd0 = d.n.forwarded;
    int i = 0;
    uint64_t addr; int len; bool w, full;
    bool have = false;
    uint8_t s[128];
    for (uint64_t guard = 0; (i < n || !d.idle()) && guard < 100000000; guard++) {
        while (i < n) {
            if (!have) { pat(i, addr, len, w, full); have = true; }
            const int k = d.parts(addr, len);
            if (w ? !d.write_room(k) : !d.read_room(k)) break;
            if (w) {
                for (int b = 0; b < len; b++) s[b] = full || rnd() % 3;
                s[0] = s[len - 1] = 1;
                for (uint64_t b = addr / d.bytes; b <= (addr + len - 1) / d.bytes; b++) {
                    bool any = false;
                    for (int j = 0; j < len; j++) any |= s[j] && (addr + j) / d.bytes == b;
                    if (any) { want[b].push_back({ true, 0 }); writes++; }
                }
                d.write(addr, s, len);
            } else {
                left[(uint32_t)i] = k;
                for (uint64_t b = addr / d.bytes, e = addr + len; b <= (e - 1) / d.bytes; b++) {       // one part at a time
                    const uint64_t f = d.n.forwarded, a0 = std::max(addr, b * d.bytes), a1 = std::min(e, (b + 1) * d.bytes);
                    d.read(a0, (int)(a1 - a0), (uint32_t)i);
                    reads++;
                    if (d.n.forwarded != f) continue;           // answered from the write queue
                    size_t before = 0;
                    for (auto &x : want[b]) before += x.first;
                    want[b].push_back({ false, before });
                }
            }
            i++; have = false;
        }
        d.step();
        for (auto &x : d.done) if (--left[x.tag] < 0) o.wrong = "a read is answered twice";
        d.done.clear();
    }
    for (auto &x : left) if (x.second) o.wrong = "a read is not answered";
    if (o.wrong.empty()) o.wrong = check(log, r);
    // The commands again, by address: every access once, a read behind the writes that came before it.
    if (o.wrong.empty()) {
        std::map<std::tuple<int, int, int>, uint64_t> back;
        for (auto &x : want) { D::where_t p = d.where(x.first * d.bytes); if (!back.insert({ { p.bank, p.row, p.col }, x.first }).second) o.wrong = "two addresses at one place"; }
        std::map<uint64_t, uint64_t> wr, rd;
        uint64_t nr = 0, nw = 0;
        for (auto &c : log) if (c.c == D::RD || c.c == D::WR) {
            auto f = back.find({ c.bank, c.row, c.col });
            if (f == back.end()) { o.wrong = "access to a place that nobody asked for"; break; }
            if (c.c == D::WR) { wr[f->second]++; nw++; continue; }
            nr++;
            uint64_t k = rd[f->second]++, seen_reads = 0;       // the k-th read of this burst at least
            for (auto &a : want[f->second]) if (!a.first && seen_reads++ == k) { if (wr[f->second] < a.second) o.wrong = "a read overtakes a write to its address"; break; }
        }
        if (nw != writes) o.wrong = "writes are missing";
        if (nr + d.n.forwarded - fwd0 != reads) o.wrong = "reads are missing";
        o.busy = 8.0 * (nr + nw) / (log.back().t - log.front().t);
    }
    d.log = nullptr;
    return o;
}

int main() {
    int bad = 0;
    auto say = [&](bool ok, const char *what, const std::string &more) { printf("%-6s %s%s%s\n", ok ? "ok" : "FAILED", what, more.empty() ? "" : ": ", more.c_str()); bad += !ok; };
    char s[200];
    // 1, 2: random requests
    for (int mt : { 4800, 3200 }) for (int bits : { 16, 32 }) for (D::map_e m : { D::MAP_BG, D::MAP_PAGE }) {
        std::string w; uint64_t n = 0, act = 0, fwd = 0;
        for (int k = 0; k < 4 && w.empty(); k++) { D d(mt, bits, m); w = run(d, rules_t(mt), 20000, mix_t(k)).wrong; n += d.n.reads + d.n.writes; act += d.n.act; fwd += d.n.forwarded; }
        snprintf(s, sizeof s, "random requests, DDR5-%d, %d bits, map %s: %llu bursts, %llu activates, %llu from the write queue", mt, bits, m == D::MAP_BG ? "bg" : "page", (unsigned long long)n, (unsigned long long)act, (unsigned long long)fwd);
        say(w.empty(), s, w);
    }
    // 3: patterns with a known result.  A refresh costs tRFC + tRP + the way back to full speed.
    struct { const char *n; D::map_e m; int bits; double lo, hi; int kind; } pt[] = {
        { "one read after the other, bg: bus full except for refresh, 92 %", D::MAP_BG, 16, 0.89, 0.925, 0 },
        { "the same with 32 bits", D::MAP_BG, 32, 0.89, 0.925, 0 },
        { "whole writes, bg", D::MAP_BG, 32, 0.88, 0.925, 1 },
        { "writes with masked bytes, bg: 48 clocks in a bank group, 4 groups, 8/12", D::MAP_BG, 32, 0.58, 0.62, 2 },
        { "another page of one bank every time: 8 clocks of every tRC = 116", D::MAP_BG, 32, 0.060, 0.069, 3 },
        { "reads in one bank group: 8 of 12 clocks", D::MAP_PAGE, 32, 0.58, 0.62, 4 },
    };
    for (auto &p : pt) {
        D d(4800, p.bits, p.m);
        const uint64_t B = d.bytes;
        run_t o = run(d, rules_t(4800), p.kind == 3 ? 4000 : 40000, [&](int i, uint64_t &a, int &len, bool &w, bool &full) {
            len = (int)B; w = p.kind == 1 || p.kind == 2; full = p.kind == 1;
            // kind 3: rows whose lowest 4 bits are 0 stay in bank 0; kind 4: 4 pages, the 4 banks of group 0
            a = p.kind == 3 ? (uint64_t)i * 16 * B * 64 * 16 : p.kind == 4 ? (uint64_t)(i % 4) * 4 * 64 * B + (uint64_t)(i / 4 % 64) * B : (uint64_t)i * B;
        });
        snprintf(s, sizeof s, "%s: data bus busy %.1f %% (%.1f to %.1f)", p.n, 100 * o.busy, 100 * p.lo, 100 * p.hi);
        say(o.wrong.empty() && o.busy >= p.lo && o.busy <= p.hi, s, o.wrong);
    }
    {
        D d(4800, 32, D::MAP_BG);
        for (int i = 0; i < 50; i++) d.step();
        const uint64_t t = d.ck; d.read(4096, 64, 7);
        while (d.done.empty()) d.step();
        snprintf(s, sizeof s, "one read, page closed: %d clocks (tRCD + CL + 8 = 87, and 1 to start)", (int)(d.done[0].t - t));
        say(d.done[0].t - t == 88, s, "");
        for (int i = 0; i < 100; i++) d.step();
        const uint64_t t2 = d.ck; d.done.clear(); d.read(4096 + 256, 64, 8);
        while (d.done.empty()) d.step();
        snprintf(s, sizeof s, "one more, page open: %d clocks (CL + 8 = 48, and 1 to start)", (int)(d.done[0].t - t2));
        say(d.done[0].t - t2 == 49, s, "");
    }
    // Other tiles for the pictures (tile_shape_t): every byte has its own place, bytes of one tile lie together, row
    // by row, and the tiles of the core stay where they are.
    for (uint32_t tw : { 0u, 64u, 128u, 192u, 256u, 512u, 1024u }) for (uint32_t th : { 1u, 4u, 8u, 16u, 32u }) {
        std::string w;
        tile_shape_t f; f.w = tw; f.h = th;
        for (uint32_t st : { 256u, 768u, 7680u }) for (uint32_t rows : { 8u, 40u }) {
            const size_t size = f.size(st, rows);
            std::vector<uint8_t> hit(size, 0);
            for (uint32_t y = 0; y < rows && w.empty(); y++) for (uint32_t x = 0; x < st; x++) {
                const size_t core = (size_t)(y / 8) * 8 * st + x / 256 * 2048 + y % 8 * 256 + x % 256;
                size_t k, a = f.at(st, core, k);
                const uint32_t tb = tw ? tw : st, tiles = (st + tb - 1) / tb;
                const size_t want = ((size_t)(y / th) * tiles + x / tb) * tb * th + y % th * tb + x % tb;
                if (a != want || a >= size || hit[a]++) { w = "wrong place"; break; }
                if (!k || k > 256 - x % 256 || k > tb - x % tb || (tw == 256 && th == 8 && a != core)) { w = "wrong length"; break; }
            }
        }
        snprintf(s, sizeof s, "tiles of %u bytes and %u rows", tw, th);
        say(w.empty(), s, w);
    }
    // 4: does the check notice?
    struct { const char *n; int ddr5_time_t::*f; int by; } fault[] = {
        { "CL", &ddr5_time_t::CL, -1 }, { "RCD", &ddr5_time_t::RCD, -1 }, { "RP", &ddr5_time_t::RP, -1 }, { "RAS", &ddr5_time_t::RAS, -1 },
        { "RRD_S", &ddr5_time_t::RRD_S, -1 }, { "RRD_L", &ddr5_time_t::RRD_L, -1 }, { "FAW", &ddr5_time_t::FAW, -1 },
        { "CCD_S", &ddr5_time_t::CCD_S, -1 }, { "CCD_L", &ddr5_time_t::CCD_L, -1 }, { "CCD_LW", &ddr5_time_t::CCD_LW, -1 }, { "CCD_LWM", &ddr5_time_t::CCD_LWM, -1 },
        { "WTR_S", &ddr5_time_t::WTR_S, -1 }, { "WTR_L", &ddr5_time_t::WTR_L, -1 }, { "RTP", &ddr5_time_t::RTP, -1 }, { "WR", &ddr5_time_t::WR, -1 },
        { "RFC", &ddr5_time_t::RFC, -1 }, { "REFI", &ddr5_time_t::REFI, 2000 },
    };
    for (auto &f : fault) {
        std::string w;
        for (int k = 0; k < 8 && w.empty(); k++) { D d(4800, k & 4 ? 16 : 32, D::MAP_BG); d.T.*f.f += f.by; w = run(d, rules_t(4800), 20000, mix_t(k % 4)).wrong; }
        snprintf(s, sizeof s, "wrong %s is noticed", f.n);
        say(!w.empty(), s, w);
    }
    printf(bad ? "ddr5_test: %d FAILED\n" : "ddr5_test: all passed\n", bad);
    return bad != 0;
}
