// Things shared by the test programs.
#pragma once

#include <cstdio>
#include <cstring>
#include <stdexcept>

#include "board.h"
#include "electron_sim.h"

inline std::string rom_dir;

inline void check(bool ok, const std::string &what) {
    if (!ok) throw std::runtime_error(what);
}

inline void check_text(const ElectronSim &e, int cols, int height, const std::string &want) {
    const std::string got = e.screen_text(cols, height);
    check(got.find(want) != std::string::npos, "expected \"" + want + "\" on screen, got:\n" + got);
}

inline void boot(ElectronSim &e) {
    e.load_os(rom_dir + "/os.rom");
    e.load_rom(10, rom_dir + "/basic.rom");
    e.load_rom(11, rom_dir + "/basic.rom");
    if (e.board()) e.board()->flash.load(rom_dir + "/mode7font.rom", Board::kMode7Font);
    e.reset();
    e.run_frames(100);
}

// A pair of machines, the second of which uses Verilator's scheduler, and gives every
// clock to every part of a board.  The results must be the same.
struct Comparison {
    struct Machine {
        ElectronSim e;
        std::vector<uint64_t> cycles;
        uint32_t seed = 1; // for tests to use
        uint64_t next = 0;
        bool level = false;
    } m[2];

    Comparison() {
        for (auto &x : m) {
            x.e.set_verilator_step(&x == &m[1]);
            x.e.on_bus_cycle = [&x](const ElectronSim::BusCycle &b) {
                x.cycles.push_back(b.clock << 32 | b.addr << 16 | b.data << 8 | b.rom_latch << 4 |
                                   b.read << 1 | b.sync);
            };
        }
    }

    // Do the same thing to both, and compare them.
    void step(const char *what, const std::function<void(ElectronSim &)> &fn) {
        for (auto &x : m) fn(x.e);
        const std::string w = std::string(" differ after ") + what;
        check(!m[0].cycles.empty(), "no bus cycles");
        check(m[0].cycles == m[1].cycles, "bus cycles" + w);
        check(m[0].e.frame() == m[1].e.frame(), "pictures" + w);
        check(m[0].e.sound() == m[1].e.sound() && m[0].e.motor() == m[1].e.motor() &&
              m[0].e.cassette_out() == m[1].e.cassette_out(), "outputs" + w);
        for (int a = 0; a < 0x8000; a++) check(m[0].e.peek(a) == m[1].e.peek(a), "RAM" + w);
        for (auto &x : m) x.cycles.clear();
    }
};

struct Test {
    const char *name;
    void (*fn)();
};

inline int run_tests(int argc, char **argv, const std::vector<Test> &tests) {
    if (argc < 2) return fprintf(stderr, "usage: %s romdir [test]\n", argv[0]), 2;
    rom_dir = argv[1];
    int failed = 0, ran = 0;
    for (const auto &t : tests) {
        if (argc > 2 && strcmp(argv[2], t.name)) continue;
        ran++;
        try {
            t.fn();
            printf("PASS %s\n", t.name);
        } catch (std::exception &x) {
            printf("FAIL %s: %s\n", t.name, x.what());
            failed++;
        }
        fflush(stdout);
    }
    return failed || !ran;
}
