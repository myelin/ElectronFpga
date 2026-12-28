// End-to-end tests: boot the RTL, type at it, and look at the picture.
// Usage: test_electron <directory containing os.rom and basic.rom> [test name]
#include "testing.h"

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

// tick() skips Verilator's scheduler.  The results must be the same with it.
static void test_stepping() {
    Comparison c;
    for (auto &x : c.m) {
        x.e.load_os(rom_dir + "/os.rom");
        x.e.load_rom(10, rom_dir + "/basic.rom");
        // Pulses of random lengths on the cassette input, and the odd interrupt
        x.e.on_clock = [&x] {
            const uint64_t t = x.e.clocks();
            if (t >= x.next) {
                x.seed = x.seed * 1664525 + 1013904223;
                x.next = t + 400 + (x.seed >> 16) % 8000;
                x.e.set_cassette_in(x.level = !x.level);
            }
            if (t % 1000003 == 0) x.e.set_irq(true);
            if (t % 1000003 == 40) x.e.set_irq(false);
            if (t == 50000000) x.e.set_nmi(true);
            if (t == 50000040) x.e.set_nmi(false);
        };
    }
    c.step("booting", [](ElectronSim &e) { e.reset(); e.run_frames(30); });
    // The CPU only moves every 8 clocks or more, so try resets that start and end at
    // different points between its cycles.
    c.step("resets", [](ElectronSim &e) {
        for (int i = 0; i < 64; i++) {
            e.run_clocks(5003 + i);
            e.reset(1 + i % 7);
        }
        e.run_frames(50);
    });
    c.step("sound", [](ElectronSim &e) { e.type("MO.2\nSO.1,-15,99,9\n"); });
    c.step("tape", [](ElectronSim &e) { e.type("*CAT\n"); e.run_frames(20); });
    // Changing over while it's running mustn't matter either.
    c.step("changing over", [&](ElectronSim &e) {
        e.set_verilator_step(&e == &c.m[0].e);
        e.run_frames(5);
    });
}

int main(int argc, char **argv) {
    return run_tests(argc, argv, {
        {"boot", test_boot},
        {"basic", test_basic},
        {"modes", test_modes},
        {"mode_register", test_mode_register},
        {"frame_rate", test_frame_rate},
        {"stepping", test_stepping},
    });
}
