// End-to-end tests: boot the RTL, type at it, and look at the picture.
// Usage: test_electron <directory containing os.rom and basic.rom> [test name]
#include <cstdio>
#include <cstring>
#include <stdexcept>

#include "electron_sim.h"

static std::string rom_dir;

static void check(bool ok, const std::string &what) {
    if (!ok) throw std::runtime_error(what);
}

static void check_text(const ElectronSim &e, int cols, int height, const std::string &want) {
    const std::string got = e.screen_text(cols, height);
    check(got.find(want) != std::string::npos, "expected \"" + want + "\" on screen, got:\n" + got);
}

static void boot(ElectronSim &e) {
    e.load_os(rom_dir + "/os.rom");
    e.load_rom(10, rom_dir + "/basic.rom");
    e.load_rom(11, rom_dir + "/basic.rom");
    e.reset();
    e.run_frames(100);
}

static void test_boot() {
    ElectronSim e;
    boot(e);
    check_text(e, 40, 10, "Acorn Electron");
    check_text(e, 40, 10, "BASIC\n\n>");
}

static void test_basic() {
    ElectronSim e;
    boot(e);
    e.type("P.6*7;\"!\"\n");
    e.run_frames(5);
    check_text(e, 40, 10, "\n        42!\n");
}

// Every mode must be displayed correctly after a single MODE command.
static void test_modes() {
    static const struct { int cols, height; } modes[] = {
        {80, 8}, {40, 8}, {20, 8}, {80, 10}, {40, 8}, {20, 8}, {40, 10}};
    ElectronSim e;
    boot(e);
    for (int m = 0; m < 7; m++) {
        e.type("MODE" + std::to_string(m) + "\nP.\"HI\"\n");
        e.run_frames(5);
        try {
            check_text(e, modes[m].cols, modes[m].height, "\nHI\n");
        } catch (std::exception &x) {
            throw std::runtime_error("MODE " + std::to_string(m) + ": " + x.what());
        }
    }
}

// A single write to FE07 must take effect immediately.  Uses a tiny program
// rather than the OS, which writes the register repeatedly.
static void test_mode_register() {
    ElectronSim e;
    boot(e);
    // SEI: LDA #&30: STA &FE07 (mode 6): LDA #&08: STA &FE07 (mode 1): JMP self
    static const uint8_t code[] = {0x78, 0xa9, 0x30, 0x8d, 0x07, 0xfe,
                                   0xa9, 0x08, 0x8d, 0x07, 0xfe, 0x4c, 0x0b, 0x20};
    for (size_t i = 0; i < sizeof code; i++) e.poke(0x2000 + i, code[i]);
    e.type("CALL&2000\n");
    // Colour 1 (red) stripes.  In mode 1, 0x0f is four pixels of colour 1.
    for (int a = 0x3000; a < 0x8000; a++) e.poke(a, 0x0f);
    // mode 1 palette: 0 black, 1 red, 2 yellow, 3 white is whatever BASIC left,
    // so only look at the shape: mode 1 gives solid colour, 1bpp gives stripes.
    e.run_frames(3);
    const auto &f = e.frame();
    bool solid = true;
    for (int x = 0; x < 640; x++) solid &= f[x] == f[0];
    check(solid, "display is still using the previously written mode");
}

static void test_frame_rate() {
    ElectronSim e;
    boot(e);
    const uint64_t start = e.frame_count();
    e.run_frames(50);
    check(e.frame_count() - start == 50, "expected 50 frames in 50 * 1024 * 312 clocks");
    // The OS clock advances from the ULA's 50Hz interrupts; TIME counts in 1/100s.
    e.type("T=TIME:REP.U.TIME>T+99:P.\"OK\"\n");
    e.run_frames(60);
    check_text(e, 40, 10, "\nOK\n");
}

int main(int argc, char **argv) {
    static const struct { const char *name; void (*fn)(); } tests[] = {
        {"boot", test_boot},
        {"basic", test_basic},
        {"modes", test_modes},
        {"mode_register", test_mode_register},
        {"frame_rate", test_frame_rate},
    };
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
