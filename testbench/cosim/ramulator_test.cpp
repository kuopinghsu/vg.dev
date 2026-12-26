/*
 * ramulator_test.cpp - ddr5.h and Ramulator 2 check each other.
 *
 *   1. Random requests to Ramulator.  Its commands must obey the rules of ddr5_check.h, every read is answered
 *      exactly once, and the commands go to the places that were asked for.
 *   2. The same requests to ddr5.h.  The DRAM of Ramulator must allow every command.
 *   3. Wrong timing in ddr5.h: does Ramulator notice?
 *   4. DDR4 and LPDDR5 of Ramulator: random requests against the rules of ddr5_check.h, and patterns whose speed
 *      can be calculated by hand
 *   5. Simple patterns on both: how much of the time is the data bus busy?
 *
 * Both take their timing from the same tables, so this doesn't tell whether the tables are right.
 */
#include "ddr5_check.h"
#include <map>
#include <memory>
#include <set>
#include <tuple>

std::string ramulator_check(const std::vector<ddr5_t::cmd_t> &log, long mt, int bits);

struct got_t { std::string wrong; double busy = 0, open = 0; };
// Requests as fast as d takes them.
template <class F> static got_t run(D &d, int n, F pat, std::vector<D::cmd_t> &log) {
    got_t o;
    d.log = &log;
    std::map<uint32_t, int> left;
    std::set<std::tuple<int, int, int, bool>> places;
    uint64_t reads = 0, addr = 0;
    int i = 0, len = 0;
    bool have = false, w = false, full = false;
    uint8_t s[128];
    for (uint64_t guard = 0; (i < n || !d.idle()) && guard < 20000000; guard++) {
        while (i < n) {
            if (!have) { pat(i, addr, len, w, full); have = true; }
            const int k = d.parts(addr, len);
            if (w ? !d.write_room(k) : !d.read_room(k)) break;
            for (int j = 0; j < k; j++) { D::where_t p = d.where((addr / d.bytes + j) * d.bytes); places.insert({ p.bank, p.row, p.col, w }); }
            if (w) {
                for (int b = 0; b < len; b++) s[b] = full || rnd() % 3;
                s[0] = s[len - 1] = 1;
                d.write(addr, s, len);
            } else { left[(uint32_t)i] = k; reads += k; d.read(addr, len, (uint32_t)i); }
            i++; have = false;
        }
        d.step();
        for (auto &x : d.done) if (--left[x.tag] < 0) o.wrong = "a read is answered twice";
        d.done.clear();
    }
    d.log = nullptr;
    for (auto &x : left) if (x.second) o.wrong = "a read is not answered";
    uint64_t rd = 0, wr = 0;
    for (auto &c : log) if (c.c == D::RD || c.c == D::WR) {
        (c.c == D::WR ? wr : rd)++;
        if (!places.count({ c.bank, c.row, c.col, c.c == D::WR })) o.wrong = "access to a place that nobody asked for";
    }
    if (rd + d.n.forwarded != reads) o.wrong = "reads are missing";
    o.busy = 8.0 * (rd + wr) / (log.back().t - log.front().t);
    o.open = 1 - (double)d.n.act / (rd + wr);
    return o;
}

int main() {
    int bad = 0;
    char s[300];
    auto say = [&](bool ok, const char *what, const std::string &more) { printf("%-6s %s%s%s\n", ok ? "ok" : "FAILED", what, more.empty() ? "" : ": ", more.c_str()); fflush(stdout); bad += !ok; };
    for (int mt : { 4800, 3200 }) for (int bits : { 32, 16 }) for (D::map_e m : { D::MAP_BG, D::MAP_PAGE }) {
        for (const char *kind : { "ramulator", "ramulator_ready", "ddr5.h" }) {
            const bool own = std::string(kind) == "ddr5.h";
            std::string w; uint64_t cmds = 0;
            for (int k = 0; k < 4 && w.empty(); k++) {
                std::unique_ptr<D> d(own ? new D(mt, bits, m) : ddr5_other(kind, mt, bits, m));
                std::vector<D::cmd_t> log;
                rs = 1 + k;
                w = run(*d, 6000, mix_t(k), log).wrong; cmds += log.size();
                if (w.empty()) w = own ? ramulator_check(log, mt, bits) : check(log, rules_t(mt));
            }
            snprintf(s, sizeof s, "%s, DDR5-%d, %d bits, map %s: %llu commands against the rules of %s", kind, mt, bits, m == D::MAP_BG ? "bg" : "page", (unsigned long long)cmds, own ? "Ramulator" : "ddr5_check.h");
            say(w.empty(), s, w);
        }
    }
    // The two other memories, against the rules of ddr5_check.h; then patterns with a known result.
    struct { const char *kind; int mt, bits; bool lp; } other[] = { { "ddr4", 3200, 32, false }, { "ddr4", 3200, 16, false }, { "lpddr5", 6400, 16, true } };
    for (auto &o : other) {
        const rules2_t r(o.lp);
        for (D::map_e m : { D::MAP_BG, D::MAP_PAGE }) {
            std::string w; uint64_t cmds = 0;
            for (int k = 0; k < 4 && w.empty(); k++) {
                std::unique_ptr<D> d(ddr5_other(o.kind, o.mt, o.bits, m));
                std::vector<D::cmd_t> log;
                rs = 1 + k;
                w = run(*d, 6000, mix_t(k), log).wrong; cmds += log.size();
                if (w.empty()) w = check(log, r);
            }
            snprintf(s, sizeof s, "%s-%d, %d bits, map %s: %llu commands against the rules of ddr5_check.h", o.kind, o.mt, o.bits, m == D::MAP_BG ? "bg" : "page", (unsigned long long)cmds);
            say(w.empty(), s, w);
        }
        // data clocks: all but the refresh; half in one bank group; one burst in every tRC
        const double ref = 1 - r.ck(o.lp ? 280 : 350) / r.refi(), trc = r.ck(o.lp ? 42 : 32) + r.ck(o.lp ? 18 : 13.75);
        const struct { const char *n; double want; int kind; } pt[] = { { "reads one after the other", ref, 0 }, { "reads in one bank group", ref / 2, 1 }, { "another page of one bank every time", ref * r.data / trc, 2 } };
        for (auto &p : pt) {
            std::unique_ptr<D> d(ddr5_other(o.kind, o.mt, o.bits, p.kind == 1 ? D::MAP_PAGE : D::MAP_BG));
            std::vector<D::cmd_t> log;
            const uint64_t B = d->bytes, page = o.lp ? 64 : 128, bgs = o.lp ? 4 : 2;
            got_t g = run(*d, p.kind == 2 ? 2000 : 20000, [&](int i, uint64_t &a, int &len, bool &w, bool &full) {
                len = (int)B; w = false; full = true;
                a = p.kind == 2 ? (uint64_t)i * 16 * B * page * bgs * 4 : p.kind == 1 ? (uint64_t)(i % 4) * bgs * page * B + (uint64_t)(i / 4 % page) * B : (uint64_t)i * B;
            }, log);
            const double busy = g.busy * r.data / 8;
            snprintf(s, sizeof s, "%s-%d, %d bits, %s: data bus busy %.1f %%, by hand %.1f %%", o.kind, o.mt, o.bits, p.n, 100 * busy, 100 * p.want);
            say(g.wrong.empty() && busy < p.want + 0.004 && busy > 0.93 * p.want, s, g.wrong);
        }
        std::unique_ptr<D> d(ddr5_other(o.kind, o.mt, o.bits, D::MAP_BG));
        for (int i = 0; i < 50; i++) d->step();
        const uint64_t t = d->ck; d->read(4096, d->bytes, 7);
        while (d->done.empty()) d->step();
        const int got = (int)(d->done[0].t - t), least = r.ck(o.lp ? 18 : 13.75) + r.cl + r.data;
        snprintf(s, sizeof s, "%s-%d, %d bits, one read, page closed: %d clocks, tRCD + CL + data = %d", o.kind, o.mt, o.bits, got, least);
        say(got >= least && got <= least + 5, s, "");
        // is a wrong rule noticed at all?  Commands from slower tables must break nothing, one clock less must.
        std::vector<D::cmd_t> log;
        std::unique_ptr<D> e(ddr5_other(o.kind, o.mt, o.bits, D::MAP_BG));
        rs = 1; run(*e, 6000, mix_t(1), log);
        int found = 0, tried = 0;
        for (size_t i = 1; i < log.size() && tried < 200; i++) if (log[i].c == D::ACT || log[i].c == D::RD || log[i].c == D::WR) {
            std::vector<D::cmd_t> l(log.begin(), log.begin() + (long)i + 1);
            for (size_t j = i; j-- > 0 && log[i].t - log[j].t < 800;) if (log[i].t - log[j].t == (uint64_t)r.need(log[j], log[i])) { l.back().t--; tried++; found += !check(l, r).empty(); break; }
        }
        snprintf(s, sizeof s, "%s-%d, %d bits, a command one clock too early: noticed %d of %d times", o.kind, o.mt, o.bits, found, tried);
        say(tried > 20 && found == tried, s, "");
    }
    struct { const char *n; int ddr5_time_t::*f; } fault[] = {
        { "RCD", &ddr5_time_t::RCD }, { "RP", &ddr5_time_t::RP }, { "RAS", &ddr5_time_t::RAS }, { "RRD_S", &ddr5_time_t::RRD_S }, { "RRD_L", &ddr5_time_t::RRD_L },
        { "CCD_S", &ddr5_time_t::CCD_S }, { "CCD_L", &ddr5_time_t::CCD_L }, { "CCD_LW", &ddr5_time_t::CCD_LW }, { "WTR_S", &ddr5_time_t::WTR_S }, { "WTR_L", &ddr5_time_t::WTR_L },
        { "RTP", &ddr5_time_t::RTP }, { "WR", &ddr5_time_t::WR }, { "RFC", &ddr5_time_t::RFC }, { "FAW", &ddr5_time_t::FAW },
    };
    for (auto &f : fault) {
        std::string w;
        for (int k = 0; k < 8 && w.empty(); k++) { D d(4800, k & 4 ? 16 : 32, D::MAP_BG); d.T.*f.f -= 1; std::vector<D::cmd_t> log; run(d, 6000, mix_t(k % 4), log); w = ramulator_check(log, 4800, k & 4 ? 16 : 32); }
        snprintf(s, sizeof s, "ddr5.h with a wrong %s: Ramulator notices", f.n);
        say(!w.empty(), s, w);
    }
    // kind of pattern: 0 reads in a row, 1 whole writes in a row, 2 another page of one bank each time, 3 mixed
    const char *const pn[] = { "reads one after the other", "whole writes one after the other", "another page of one bank every time", "reads in one bank group", "2 streams of reads and 1 of writes" };
    for (int bits : { 32, 16 }) for (int p = 0; p < 5; p++) {
        got_t g[3];
        for (int k = 0; k < 3; k++) {
            const D::map_e m = p == 3 ? D::MAP_PAGE : D::MAP_BG;
            std::unique_ptr<D> d(!k ? new D(4800, bits, m) : ddr5_other(k == 1 ? "ramulator" : "ramulator_ready", 4800, bits, m));
            std::vector<D::cmd_t> log;
            const uint64_t B = d->bytes;
            g[k] = run(*d, p == 2 ? 2000 : 20000, [&](int i, uint64_t &a, int &len, bool &w, bool &full) {
                len = (int)B; w = p == 1 || (p == 4 && i % 3 == 2); full = true;
                a = p == 2 ? (uint64_t)i * 16 * B * 64 * 16 : p == 3 ? (uint64_t)(i % 4) * 4 * 64 * B + (uint64_t)(i / 4 % 64) * B : p == 4 ? (uint64_t)(i % 3) * 0x340000 + (uint64_t)(i / 3) * B : (uint64_t)i * B;
            }, log);
        }
        snprintf(s, sizeof s, "%s, %d bits: data bus busy %.1f %% in ddr5.h, %.1f and %.1f %% in Ramulator (open page %.1f, %.1f and %.1f %%)", pn[p], bits, 100 * g[0].busy, 100 * g[1].busy, 100 * g[2].busy, 100 * g[0].open, 100 * g[1].open, 100 * g[2].open);
        say(g[0].wrong.empty() && g[1].wrong.empty() && (p == 4 || std::fabs(g[0].busy - g[1].busy) < 0.03), s, g[0].wrong + g[1].wrong);
    }
    printf(bad ? "ramulator_test: %d FAILED\n" : "ramulator_test: all passed\n", bad);
    return bad != 0;
}
