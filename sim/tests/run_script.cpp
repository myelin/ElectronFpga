// Run a scripted session on the RTL, e.g. load a game and check what it shows.
//
// Usage: run_script <romdir> <script> [--update]
//
// Script commands, one per line (paths are relative to the script):
//   rom <slot> <file>         fit a ROM
//   reset                     press Break
//   tape <file.uef>           put a tape in the cassette recorder
//   frames <n>                run for n frames (50 per second)
//   type <text>               type at the keyboard; \n is RETURN
//   keydown/keyup <row> <col> hold or release a key, by matrix position
//   until <seconds> <columns> <line height> <text>
//                             run until text is on screen, or fail
//   tapeend <seconds>         run until the tape has finished, or fail
//   screen <file.png>         compare the screen with a reference picture;
//                             --update (re)creates the references instead
//
// and, if it was built with BOARD=1:
//   mgc <bank> <slot> <file>  put a ROM for slot 2 or 3 in the Mega Games Cartridge
//   sd <file.img>             insert an SD card; the file won't be changed
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>

#include "board.h"
#include "electron_sim.h"
#include "uef_tape.h"

static void need_board(ElectronSim &e) {
    if (!e.board()) throw std::runtime_error("needs BOARD=1");
}

static std::string slurp(const std::string &path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("can't open " + path);
    return {std::istreambuf_iterator<char>(f), {}};
}

static void run(const std::string &romdir, const std::string &script, bool update) {
    const size_t slash = script.rfind('/');
    const std::string dir = slash == std::string::npos ? "" : script.substr(0, slash + 1);
    ElectronSim e;
    UefTape tape;
    e.on_clock = [&] { tape.tick(e); };
    e.load_os(romdir + "/os.rom");
    e.load_rom(10, romdir + "/basic.rom");
    e.load_rom(11, romdir + "/basic.rom");
    if (e.board()) e.board()->flash.load(romdir + "/mode7font.rom", Board::kMode7Font);
    e.reset();

    std::istringstream lines(slurp(script));
    std::string line;
    for (int number = 1; std::getline(lines, line); number++) try {
        std::istringstream in(line);
        std::string cmd, arg;
        if (!(in >> cmd) || cmd[0] == '#') continue;
        int a = 0, b = 0, c = 0;
        const auto rest = [&] { std::getline(in >> std::ws, arg); };
        if (cmd == "rom") {
            in >> a; rest();
            e.load_rom(a, dir + arg);
        } else if (cmd == "reset") {
            e.reset();
        } else if (cmd == "mgc") {
            in >> a >> b; rest();
            need_board(e);
            if (a < 0 || a > 127 || (b != 2 && b != 3)) throw std::runtime_error("bad bank or slot");
            if (slurp(dir + arg).size() > Board::kRomSize) throw std::runtime_error(arg + " is over 16KB");
            e.board()->flash.load(dir + arg, Board::mgc_address(a, b));
        } else if (cmd == "sd") {
            rest();
            need_board(e);
            const std::string image = slurp(dir + arg);
            e.board()->sd.insert(std::vector<uint8_t>(image.begin(), image.end()));
        } else if (cmd == "tape") {
            rest();
            tape.load(dir + arg);
        } else if (cmd == "frames") {
            in >> a;
            e.run_frames(a);
        } else if (cmd == "type") {
            rest();
            for (size_t p; (p = arg.find("\\n")) != std::string::npos;) arg.replace(p, 2, "\n");
            e.type(arg);
        } else if (cmd == "keydown" || cmd == "keyup") {
            in >> a >> b;
            e.set_key(a, b, cmd == "keydown");
        } else if (cmd == "until") {
            in >> a >> b >> c; rest();
            if (b < 20 || c < 8) throw std::runtime_error("bad columns or line height");
            for (int f = a * 50; e.screen_text(b, c).find(arg) == std::string::npos; f--) {
                if (f <= 0)
                    throw std::runtime_error("\"" + arg + "\" didn't appear. Screen:\n" + e.screen_text(b, c));
                e.run_frames(1);
            }
        } else if (cmd == "tapeend") {
            in >> a;
            for (int f = a * 50; !tape.finished(); f--) {
                if (f <= 0) throw std::runtime_error("tape still at " + std::to_string(int(tape.position() * 100)) + "%");
                e.run_frames(1);
            }
        } else if (cmd == "screen") {
            rest();
            const std::string ref = dir + arg;
            if (update) {
                e.write_png(ref);
                printf("wrote %s\n", ref.c_str());
            } else if (!e.matches_png(ref)) {
                e.write_png(ref + ".actual.png");
                throw std::runtime_error("screen differs: compare " + ref + ".actual.png");
            }
        } else {
            throw std::runtime_error("unknown command " + cmd);
        }
        if (in.fail() && !in.eof()) throw std::runtime_error("bad arguments");
    } catch (std::exception &x) {
        throw std::runtime_error("line " + std::to_string(number) + ": " + x.what());
    }
    printf("PASS %s (%.1f emulated seconds)\n", script.c_str(), e.clocks() / 16e6);
}

int main(int argc, char **argv) {
    if (argc < 3) return fprintf(stderr, "usage: %s romdir script [--update]\n", argv[0]), 2;
    try {
        run(argv[1], argv[2], argc > 3 && !strcmp(argv[3], "--update"));
    } catch (std::exception &x) {
        printf("FAIL %s: %s\n", argv[2], x.what());
        return 1;
    }
}
