# Electron RTL simulation

Compiles the ULA and 6502 RTL to C++, so that it can be tested automatically or
run inside an emulator:

    VHDL --(ghdl --synth)--> Verilog --(verilator)--> C++ --> build/libelectron_sim.a

The VHDL in `../src` stays the only source; the Verilog is generated.

    apt install ghdl verilator g++ python3 zlib1g-dev
    make -j4 test

## What is simulated

`rtl/electron_sim_top.vhd` connects the T65 to `ElectronULA.vhd`, with the
generics that `ElectronULA_max10.vhd` uses. It leaves out the rest of the MAX 10
top level (SDRAM and flash controllers, Mega Games Cartridge, Plus 1, USB serial)
and Mode 7. ROMs are read directly by the C++ code instead.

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

    apt install autoconf automake liballegro4-dev libopenal-dev libalut-dev
    make elkulator

builds [Elkulator](https://github.com/stardot/elkulator) in `build/elkulator`
with the patch in `elkulator/`. Put its ROMs in `build/elkulator/roms` (see its
`Readme-ROMS.txt`), then:

    cd build/elkulator
    ./elkulator -rtl -tape game.uef

With `-rtl` the 6502, ULA and main RAM are the RTL; paged ROMs, cartridges and
expansion hardware are Elkulator's. Save states, movies, the debugger, CSW tapes,
fast tape loading and saving to tape don't work in this mode, and discs are
untested.

## Using the library elsewhere

See `electron_sim.h`. `on_read`/`on_write` connect an emulator's memory map, and
`on_bus_cycle` reports every CPU cycle, for comparing against another 6502.
