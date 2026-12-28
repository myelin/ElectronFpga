# Electron RTL simulation

Compiles the ULA and 6502 RTL to C++, so that it can be tested automatically or
run inside an emulator:

    VHDL --(ghdl --synth)--> Verilog --(verilator)--> C++ --> build/libelectron_sim.a

The VHDL in `../src` stays the only source; the Verilog is generated.

On Linux:

    apt install ghdl verilator g++ python3 zlib1g-dev
    make -j4 test

On macOS, install the Xcode command line tools and `brew install verilator`.
Homebrew no longer has GHDL, so get it from its
[releases](https://github.com/ghdl/ghdl/releases) and say where it is:

    make -j4 test GHDL=/opt/ghdl/bin/ghdl

### Options

These work with any target, and each combination is built in its own directory:

* `PGO=1` uses link-time and profile-guided optimization, which is about 15% faster.
  It builds the simulator twice, and runs the tape test in between to find out which
  code matters, so that test has to pass. It needs clang and `llvm-profdata`, which
  are part of the command line tools on macOS; it hasn't been tried on Linux.
* `MMC=1` includes the 6522 at `FCB0` that drives the SD card. Real Electrons don't
  have one, and it slows everything down by about half. No SD card is simulated.
* `STEP=verilator` uses Verilator's own scheduler; see below.

Times for the tape test, which is 12.9 seconds of emulated time, on an M2 MacBook Air:

| Options | Time |
|---|---|
| `PGO=1` | 8.7s |
| none | 10.4s |
| `MMC=1 PGO=1` | 13.4s |
| `STEP=verilator` | 22.2s |

### Stepping

All of the logic runs on the rising edge of the 16MHz clock, so `tick()` calls the code
Verilator generates for that directly, instead of having `eval()` look for clock edges.
That isn't a public interface, so `gen_step.py` reads the details from the generated
code, and stops the build if it doesn't recognise it. That could happen with a different
version of Verilator (this was written with 5.054); `STEP=verilator` will still work.
The `stepping` test checks that both ways give the same results.

## What is simulated

`rtl/electron_sim_top.vhd` connects the T65 to `ElectronULA.vhd`, with the
generics that `ElectronULA_max10.vhd` uses, apart from `IncludeMMC`. It leaves
out the rest of the MAX 10 top level (SDRAM and flash controllers, Mega Games
Cartridge, Plus 1, USB serial) and Mode 7, and the SD card interface unless it's
built with `MMC=1`. ROMs are read directly by the C++ code instead.

## Testing a game

`build/run_script` runs a session described by a text file. Commands are
documented at the top of `tests/run_script.cpp`; `tests/tape.script` is an example.

    # mygame.script
    tape mygame.uef
    until 5 40 10 >
    type *RUN\n
    tapeend 600
    frames 100
    screen mygame-title.png

    build/run_script build/roms mygame.script --update   # save the reference picture
    build/run_script build/roms mygame.script            # compare with it

Look at the reference pictures before trusting them: `--update` saves whatever
the RTL does. Tapes play at their real speed in emulated time, and everything is
deterministic.

## Elkulator

    apt install autoconf automake liballegro4-dev libopenal-dev libalut-dev   # Linux
    brew install allegro freealut                                             # macOS
    make elkulator   # with GHDL=... as above on macOS

builds [Elkulator](https://github.com/stardot/elkulator) in `build/elkulator`
with the patch in `elkulator/`. The OS and BASIC ROMs come from `../src`; blank
files stand in for the others, so replace those in `build/elkulator/roms` to use
expansions (see `Readme-ROMS.txt`). Then:

    cd build/elkulator
    ./elkulator -rtl -tape game.uef

With `-rtl` the 6502, ULA and main RAM are the RTL; paged ROMs, cartridges and
expansion hardware are Elkulator's. Save states, movies, the debugger, CSW tapes,
fast tape loading and saving to tape don't work in this mode, and discs are
untested.

Elkulator needs Allegro 4, which doesn't support current versions of macOS. There,
it is built against `elkulator/allegro5`, which provides the parts of Allegro 4
that Elkulator uses on top of Allegro 5. The menus are in the menu bar, rather
than opened with the Menu key.

## Using the library elsewhere

See `electron_sim.h`. `on_read`/`on_write` connect an emulator's memory map, and
`on_bus_cycle` reports every CPU cycle, for comparing against another 6502.
