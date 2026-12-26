/*
 * ramulator.cpp - Ramulator 2 behind the interface of ddr5.h.
 *
 * Ramulator (https://github.com/CMU-SAFARI/ramulator2) is a DRAM simulator with a controller of its own.  A program
 * that is linked with this file and with lib.o of ramulator.sh can use it instead of ddr5.h:
 * VG_SIM_DDR5_MODEL=ramulator.  Chips, speed, queues and the map from addresses to banks are the same, so what differs is
 * the controller:
 *   - It knows no byte masks.  A write that leaves bytes out is as fast as a whole one, and a read gets its
 *     data from any write to the same burst that still waits.
 *   - A second write to a burst that waits in the queue is joined with the first one.
 *   - Writes start as soon as no read waits, or when the queue is 80 % full, and go on down to 20 %.
 *   - A request that opens a page keeps it until it is served.  There is no limit for waiting.
 *
 * Two other memories are there to compare tiles on them (ddr5.py tiles), both with chips of 16 Gbit and pages of
 * 2 KB per chip, and with the first of the two maps of ddr5.h:
 *   ddr4     DDR4-3200AA, x16 chips: 2 bank groups of 4 banks, bursts of 8 transfers
 *   lpddr5   LPDDR5-6400, one channel of 16 bits: 4 bank groups of 4 banks, bursts of 16 transfers
 *
 * ramulator_check() is the opposite: it gives the commands of any controller to the DRAM of Ramulator, which
 * has its own rules for what is allowed when.
 */
#include "ddr5.h"
#include <cstdio>
#include <stdexcept>
#include <string>
#include "ramulator/base/config.h"
#include "ramulator/base/factory.h"
#include "ramulator/base/request.h"
#include "ramulator/controller/controller_base.h"
#include "ramulator/controller/plugin/i_controller_plugin.h"
#include "ramulator/dram/device.h"
#include "ramulator/frontend/i_frontend.h"
#include "ramulator/memory_system/i_memory_system.h"

namespace {
struct ramulator_t;
ramulator_t *making;                                    // the object whose controller is being created

std::string file(const char *kind, long mt, int bits) { return std::string(RAMULATOR_CFG) + "/" + kind + "-" + std::to_string(mt) + "-" + std::to_string(bits) + ".yaml"; }

struct ramulator_t : ddr5_t {
    struct part_t { uint64_t burst; uint32_t tag; bool write; };
    std::deque<part_t> in_r, in_w;                      // one request of the bus each, on its way into the queues
    uint64_t open = 0;                                  // bursts in the queues or on their way back
    Ramulator::IFrontEnd *front;
    Ramulator::IMemorySystem *mem;
    std::string impl;
    int bgs = BGS, cols = COLS;                         // bank groups; bursts per page

    ramulator_t(const char *k, long mt, int width, map_e m, bool d4, bool lp) : ddr5_t(m, width, d4 ? width : 2 * width), impl(k) {
        if (d4) { bgs = 2; cols = 128; burst_ck = 4; }
        if (lp) { per_ck = 8; burst_ck = 2; }
        Ramulator::ConfigNode c = Ramulator::Config::parse_config_file(file(k, mt, width));
        // vg_log, below, sees every command
        Ramulator::ConfigNode ms = c["memory_system"], ctrl = ms["controllers"].seq().at(0), log;
        log.set("impl", "vg_log");
        ctrl.set("controller_plugins", Ramulator::ConfigNode::Seq{ log });
        ms.set("controllers", Ramulator::ConfigNode::Seq{ ctrl });
        c.set("memory_system", ms);
        making = this;
        front = Ramulator::Factory::create_frontend(c);
        mem = Ramulator::Factory::create_memory_system(c);
        front->connect_memory_system(mem);
        mem->connect_frontend(front);
        if (mem->get_tx_bytes() != bytes) throw std::runtime_error("ramulator.cpp: wrong size of a burst");
    }
    const char *name() const override { return impl.c_str(); }
    const char *kind() const override { return bgs == 2 ? "DDR4" : per_ck == 8 ? "LPDDR5" : "DDR5"; }
    // The map of ddr5.h, for any number of bank groups.
    where_t where(uint64_t addr) const override {
        uint64_t a = addr / bytes;
        int bg, col;
        if (map == MAP_BG) { bg = a % bgs; a /= bgs; col = a % cols; a /= cols; }
        else { col = a % cols; a /= cols; bg = a % bgs; a /= bgs; }
        int ba = a % BAS, row = (int)(a / BAS);
        bg ^= row % bgs; ba ^= row / bgs % BAS;
        return { bg * BAS + ba, row, col };
    }
    bool read_room(int) const override { return in_r.empty(); }
    bool write_room(int) const override { return in_w.empty(); }
    void read(uint64_t addr, int len, uint32_t tag) override {
        for (uint64_t b = addr / bytes; b <= (addr + len - 1) / bytes; b++) in_r.push_back({ b, tag, false });
    }
    void write(uint64_t addr, const uint8_t *s, int len) override {
        for (uint64_t b = addr / bytes; b <= (addr + len - 1) / bytes; b++) {
            bool any = false;
            for (int i = 0; i < len; i++) any |= s[i] && (addr + i) / bytes == b;
            if (any) in_w.push_back({ b, 0, true });
        }
    }
    bool idle() const override { return in_r.empty() && in_w.empty() && !open; }
    // After a reset of the core: what is in the queues of Ramulator goes on, but nobody waits for it.
    void clear() override { in_r.clear(); in_w.clear(); done.clear(); }
    bool send(const part_t &p) {
        const where_t w = where(p.burst * bytes);
        Ramulator::Request q((Ramulator::Addr_t)(p.burst * bytes), p.write ? 1 : 0);
        q.addr_vec = { 0, 0, w.bank / BAS, w.bank % BAS, w.row, w.col };
        q.source_id = 0; q.size_bytes = bytes;
        q.callback = [this, t = p.tag, wr = p.write](Ramulator::Request &r) {
            open--;
            if (wr) return;
            if (r.depart - r.arrive == 1) n.forwarded++;
            done.push_back({ ck, t });
        };
        open++;
        if (mem->send(q)) return true;
        open--;
        return false;
    }
    void step() override {
        while (!in_r.empty() && send(in_r.front())) in_r.pop_front();
        while (!in_w.empty() && send(in_w.front())) in_w.pop_front();
        ck++; n.clocks++;
        mem->tick();
    }
};

}

// Counts and records the commands.
namespace Ramulator {
class vg_log_t : public IControllerPlugin, public Implementation {
    RAMULATOR_REGISTER_IMPLEMENTATION(IControllerPlugin, vg_log_t, "vg_log")
    ramulator_t *m = nullptr;
    enum { other = 99 };                                // a command that prepares ACT, RD or WR
    std::vector<int> kind;                              // number of the command: cmd_e, other, -1: does not occur
    void init() override {
        m = making;
        const DRAMSpec &s = *cast_parent<ControllerBase>()->m_device.m_spec;
        kind.assign(s.command_names.size(), -1);
        const std::pair<const char *, int> k[] = { { "ACT", ddr5_t::ACT }, { "RD", ddr5_t::RD }, { "WR", ddr5_t::WR }, { "PREpb", ddr5_t::PRE }, { "PREab", ddr5_t::PREA }, { "REFab", ddr5_t::REF },
            { "ACT1", other }, { "ACT2", ddr5_t::ACT }, { "CAS_RD", other }, { "CAS_WR", other } };      // LPDDR5
        for (auto &x : k) for (size_t i = 0; i < s.command_names.size(); i++) if (s.command_names[i] == x.first) kind[i] = x.second;
    }
    void on_issue(const Request &r) override {
        const int k = kind.at(r.command);
        if (k < 0) throw std::runtime_error("ramulator.cpp: unexpected command");
        if (k == other) return;
        // The page stays open for the request that opened it, so an ACT is one access that did not find its page open.
        if (k == ddr5_t::ACT) { m->n.act++; (r.type_id ? m->n.wr_miss : m->n.rd_miss)++; }
        else if (k == ddr5_t::RD) m->n.reads++;
        else if (k == ddr5_t::WR) m->n.writes++;
        else if (k == ddr5_t::REF) m->n.ref++;
        if (!m->log) return;
        const bool ddr5 = m->bgs == 4 && m->per_ck == 2, two = ddr5 && (k == ddr5_t::ACT || k == ddr5_t::RD || k == ddr5_t::WR), all = k == ddr5_t::PREA || k == ddr5_t::REF;
        const std::vector<int> &a = r.addr_vec;
        m->log->push_back({ m->ck + two, (ddr5_t::cmd_e)k, all ? -1 : a[2] * ddr5_t::BAS + a[3], all || k == ddr5_t::PRE ? -1 : a[4], k == ddr5_t::RD || k == ddr5_t::WR ? a[5] : -1, false });
    }
};
}

namespace {
ddr5_t *make(const char *kind, long mt, int bits, ddr5_t::map_e m) {
    const std::string k = kind;
    const bool d4 = k == "ddr4" && mt == 3200, lp = k == "lpddr5" && mt == 6400 && bits == 16;
    if (k != "ramulator" && k != "ramulator_ready" && !d4 && !lp) return nullptr;
    return new ramulator_t(kind, mt, bits, m, d4, lp);
}
[[maybe_unused]] const bool linked = (ddr5_other = make, true);
}

// The first command that Ramulator does not allow, or "".
std::string ramulator_check(const std::vector<ddr5_t::cmd_t> &log, long mt, int bits) {
    const Ramulator::ConfigNode c = Ramulator::Config::parse_config_file(file("ramulator", mt, bits));
    Ramulator::DRAMDevice d;
    d.init(Ramulator::DRAMSpec::create("DDR5", c["memory_system"]["controllers"].seq().at(0)));
    d.set_channel_id(0);
    const char *const names[] = { "ACT", "RD", "WR", "PREpb", "PREab", "REFab" };
    for (const ddr5_t::cmd_t &x : log) {
        const int id = d.m_spec->get_command_id(names[x.c]);
        const bool two = x.c == ddr5_t::ACT || x.c == ddr5_t::RD || x.c == ddr5_t::WR;
        const Ramulator::Clk_t t = (Ramulator::Clk_t)x.t - two;             // Ramulator: time of the first clock
        const std::vector<int> a = x.bank < 0 ? std::vector<int>{ 0, 0, -1, -1, -1, -1 } : std::vector<int>{ 0, 0, x.bank / ddr5_t::BAS, x.bank % ddr5_t::BAS, x.row, x.col };
        const int first = d.get_preq_command(id, a, t);
        if (first != id && x.c != ddr5_t::PRE) return std::string(names[x.c]) + " at " + std::to_string(x.t) + " needs " + d.m_spec->command_names[first] + " first";
        if (!d.check_timing(id, a, t)) return std::string(names[x.c]) + " in bank " + std::to_string(x.bank) + " at " + std::to_string(x.t) + " is too early";
        d.issue_command(id, a, t);
    }
    return "";
}
