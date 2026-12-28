// Boot, type some text, and save the screen.
// Usage: screenshot <romdir> <out.ppm> [text to type]   ("\n" in text is RETURN)
#include <chrono>
#include <cstdio>

#include "electron_sim.h"

int main(int argc, char **argv) {
    if (argc < 3) return fprintf(stderr, "usage: %s romdir out.ppm [text]\n", argv[0]), 2;
    const std::string dir = argv[1];
    ElectronSim e;
    e.load_os(dir + "/os.rom");
    e.load_rom(10, dir + "/basic.rom");
    e.load_rom(11, dir + "/basic.rom");
    const auto start = std::chrono::steady_clock::now();
    e.reset();
    e.run_frames(100);
    if (argc > 3) {
        std::string s = argv[3];
        for (size_t p; (p = s.find("\\n")) != std::string::npos;) s.replace(p, 2, "\n");
        e.type(s);
        e.run_frames(50);
    }
    const std::chrono::duration<double> took = std::chrono::steady_clock::now() - start;
    e.write_ppm(argv[2]);
    printf("%.1f emulated seconds in %.1f s (%.2fx real time)\n", e.clocks() / 16e6,
           took.count(), e.clocks() / 16e6 / took.count());
}
