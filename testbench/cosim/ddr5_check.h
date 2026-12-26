/*
 * ddr5_check.h - timing rules of DDR5 a second time, and a check of a list of commands against them.
 *
 * Used by ddr5_test.cpp for the controller in ddr5.h and by ramulator_test.cpp for the one of Ramulator.
 * Tables of values in ns, from the standards as far as I know them, not copied from the models.
 * The time of a command with two clocks (ACT, RD, WR) is that of its second one.
 */
#ifndef DDR5_CHECK_H
#define DDR5_CHECK_H
#include "ddr5.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

typedef ddr5_t D;
static uint32_t rs = 1;
static uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs >> 4; }

// Smallest distance between two commands, after JESD79-5, for 16 Gbit chips with 16 bits.
struct rules_t {
    double tck;
    int cl;
    int cwl, data = 8;
    explicit rules_t(int mt) : tck(2000.0 / mt), cl(mt == 4800 ? 40 : 26), cwl(cl - 2) {}
    int faw() const { return std::max(40, ck(50.0 / 3)); }
    double refi() const { return 3900 / tck; }
    // Rounding rule of the standard as Ramulator quotes it: 0.3 % less is allowed, tCK in whole ps.
    int ck(double ns, int least = 0) const { return std::max(least, (int)((long)(ns * 1000 + 0.5) * 997 / (long)(tck * 1000) + 1000) / 1000); }
    int need(const D::cmd_t &p, const D::cmd_t &c) const {
        const bool all = p.bank < 0 || c.bank < 0, bank = all || p.bank == c.bank, group = bank || p.bank / 4 == c.bank / 4;
        const int trcd = ck(16.25), trp = ck(16.25);
        const bool pre = c.c == D::PRE || c.c == D::PREA;
        const int bus = c.c == D::PRE || c.c == D::PREA || c.c == D::REF ? 1 : 2;           // clocks of the command itself
        switch (p.c) {
        case D::REF: return ck(295);
        case D::PRE: case D::PREA: return bank && (c.c == D::ACT || c.c == D::REF) ? trp : 2;                        // 2: tPPD
        case D::ACT:
            if (c.c == D::ACT) return bank ? ck(32) + trp : group ? ck(5, 8) : 8;
            if (c.c == D::RD || c.c == D::WR) return bank ? trcd : bus;
            return pre && bank ? ck(32) : bus;
        case D::RD:
            if (c.c == D::RD) return group ? ck(5, 8) : 8;
            if (c.c == D::WR) return cl + data + 4 - cwl;               // 4 clocks between the data
            return pre && bank ? ck(7.5, 12) : bus;
        case D::WR:
            if (c.c == D::WR) return !group ? 8 : c.masked ? ck(20, 32) : ck(10, 16);
            if (c.c == D::RD) return cwl + data + (group ? ck(10, 16) : ck(2.5, 4));
            return pre && bank ? cwl + data + ck(30) : bus;
        }
        return 2;
    }
};

// The same for the two other memories of ramulator.cpp, whose commands count from their first and only clock:
// DDR4-3200AA (JESD79-4, x16 chips) and LPDDR5-6400 (JESD209-5, 16 banks in groups, WCK 4 times CK).
struct rules2_t {
    bool lp; double tck; int cl, cwl, data;
    explicit rules2_t(bool l) : lp(l), tck(l ? 1.25 : 0.625), cl(l ? 17 : 22), cwl(l ? 9 : 16), data(l ? 2 : 4) {}
    int ck(double ns, int least = 0) const { return std::max(least, (int)std::ceil(ns / tck - 0.01)); }
    int faw() const { return lp ? ck(20) : ck(30, 28); }
    double refi() const { return (lp ? 3906 : 7800) / tck; }
    int need(const D::cmd_t &p, const D::cmd_t &c) const {
        const bool all = p.bank < 0 || c.bank < 0, bank = all || p.bank == c.bank, group = bank || p.bank / 4 == c.bank / 4;
        const int trcd = ck(lp ? 18 : 13.75), tras = ck(lp ? 42 : 32), trp = ck(lp ? (p.c == D::PREA ? 21 : 18) : 13.75);
        const bool pre = c.c == D::PRE || c.c == D::PREA;
        switch (p.c) {
        case D::REF: return ck(lp ? 280 : 350);
        case D::PRE: case D::PREA: return bank && (c.c == D::ACT || c.c == D::REF) ? trp : 1;
        case D::ACT:
            if (c.c == D::ACT) return bank ? tras + trp : lp ? ck(5) : group ? ck(6.4, 4) : ck(5.3, 4);
            if (c.c == D::RD || c.c == D::WR) return bank ? trcd : 1;
            return pre && bank ? tras : 1;
        case D::RD:
            if (c.c == D::RD) return group ? 2 * data : data;
            if (c.c == D::WR) return cl + data - cwl;                    // the data must not meet
            return pre && bank ? (lp ? ck(7.5) : ck(7.5, 4)) : 1;
        case D::WR:
            if (c.c == D::WR) return group ? 2 * data : data;
            if (c.c == D::RD) return cwl + data + (lp ? ck(group ? 12 : 6.25) : group ? ck(7.5, 4) : ck(2.5, 2));
            return pre && bank ? cwl + data + ck(lp ? 34 : 15) : 1;
        }
        return 1;
    }
};

static const char *const cn[] = { "ACT", "RD", "WR", "PRE", "PREA", "REF" };
template <class R> static std::string check(const std::vector<D::cmd_t> &log, const R &r) {
    char s[200];
    int open[D::BANKS];
    std::fill(open, open + D::BANKS, -1);
    std::vector<uint64_t> acts;
    uint64_t bus = 0, ref = 0;
    for (size_t i = 0; i < log.size(); i++) {
        const D::cmd_t &c = log[i];
        for (size_t j = i; j-- > 0 && c.t - log[j].t < 800;) if (c.t - log[j].t < (uint64_t)r.need(log[j], c)) {
            snprintf(s, sizeof s, "%s %d -> %s %d after %d clocks instead of %d", cn[log[j].c], log[j].bank, cn[c.c], c.bank, (int)(c.t - log[j].t), r.need(log[j], c));
            return s;
        }
        if (c.c == D::ACT) {
            if (open[c.bank] >= 0) return "ACT in an open bank";
            open[c.bank] = c.row; acts.push_back(c.t);
            if (acts.size() > 4 && c.t - acts[acts.size() - 5] < (uint64_t)r.faw()) return "more than 4 ACT in tFAW";
        } else if (c.c == D::PRE) { if (open[c.bank] < 0) return "PRE in a closed bank"; open[c.bank] = -1; }
        else if (c.c == D::PREA) std::fill(open, open + D::BANKS, -1);
        else if (c.c == D::REF) {
            for (int o : open) if (o >= 0) return "REF with an open page";
            if (c.t - ref > (uint64_t)(1.1 * r.refi())) return "refresh too late";
            ref = c.t;
        } else {
            if (open[c.bank] != c.row) return "access to a closed page";
            const uint64_t from = c.t + (c.c == D::RD ? r.cl : r.cwl);
            if (from < bus) return "two bursts on the data bus";
            bus = from + r.data;
        }
    }
    if (!log.empty() && log.back().t - ref > (uint64_t)(1.2 * r.refi())) return "no refresh";
    return "";
}

// Jumps between a few pictures: short runs of neighbours, many conflicts, reads behind writes.
struct mix_t {
    uint64_t a = 0; int run = 0; bool w = false; int kind;
    explicit mix_t(int k) : kind(k) {}
    void operator()(int, uint64_t &addr, int &len, bool &wr, bool &full) {
        if (!run--) { run = rnd() % (kind == 1 ? 3 : 24); a = (uint64_t)(rnd() % (kind == 2 ? 4 : 64)) * 16384 * (kind == 2 ? 16 : 5) + rnd() % 256 * 64; w = rnd() % 100 < (kind == 3 ? 80u : 35u); }
        len = 16 << rnd() % 4; if (w && len > 64) len = 64;
        a = (a + len - 1) / len * len; addr = a; a += len; wr = w; full = rnd() % 4 != 0;
    }
};
#endif
