# Ultimate Electron Upgrade simulator

Compiles the FPGA's VHDL to C++, so that it can be tested automatically or run inside an
emulator:

    VHDL --(ghdl --synth)--> Verilog --(verilator)--> C++ --> libelectron_sim.a

The VHDL in `../src` stays the only source; the Verilog is generated. There are two
versions:

| | Default | `BOARD=1` |
|---|---|---|
| Top level | `rtl/electron_sim_top.vhd`, a cut-down one | `../src/altera/ElectronULA_max10.vhd`, the real one |
| 6502, ULA, 32K RAM, keyboard, tape, sound | yes | yes |
| Paged ROMs | plain C++ arrays | in the flash chip, except BASIC |
| Sideways RAM, Mega Games Cartridge | no | yes |
| Mode 7 | no | yes |
| SD card | no | yes |
| Plus 1 | no | only the status register at `FC72`, as that's all the RTL has |
| Serial port at `FCA0` | no | yes, and can be connected to a TCP socket |
| Speed on an M2 MacBook Air | a bit faster than real time | about a third of real time |

Use the default for anything that only needs an Electron, and `BOARD=1` to test the rest.

## Building

On Linux:

    apt install ghdl verilator g++ python3 zlib1g-dev
    make -j4 test

On macOS, install the Xcode command line tools and `brew install verilator`.
Homebrew no longer has GHDL, so get it from its
[releases](https://github.com/ghdl/ghdl/releases) and say where it is:

    make -j4 test GHDL=/opt/ghdl/bin/ghdl

`BOARD=1` has only been tried on macOS so far.

### Options

These work with any target:

* `BOARD=1` simulates the whole board.
* `PGO=1` uses link-time and profile-guided optimization, which takes 15-20% off the
  time. It builds the simulator twice, and runs the tape test in between to find out
  which code matters, so that test has to pass. It needs clang and `llvm-profdata`, which
  are part of the command line tools on macOS; it hasn't been tried on Linux.
* `MMC=1` adds the 6522 at `FCB0` that drives the SD card to the default version, but no
  card. It can't be combined with `BOARD=1`, which has both.
* `STEP=verilator` uses Verilator's own scheduler; see "How it goes faster" below.

Each combination is built in its own directory: `build` with no options, or for example
`build/board` or `build/board-pgo`. The commands below are for `build`.

Times for the tape test, which is 12.9 seconds of emulated time, on an M2 MacBook Air:

| Options | Time |
|---|---|
| `PGO=1` | 8.7s |
| none | 10.4s |
| `MMC=1 PGO=1` | 13.4s |
| `STEP=verilator` | 22.2s |
| `BOARD=1 PGO=1` | 33.7s |
| `BOARD=1` | 41.5s |

## Tests

`make test` runs all of them, and `make test-modes`, for example, runs one. They type at
the Electron, and check its screen and memory.

* `boot`, `basic`, `modes`, `mode_register`, `frame_rate`: the basics
* `tape`: loads a program from a UEF, and compares the screen with a picture
* `stepping`: the shortcuts described below don't change anything

`BOARD=1` runs those on the whole board, and adds:

* `flash_roms`, `mega_games_cartridge`, `sideways_ram`: every slot, and a selection of
  the cartridge's banks, with made-up contents rather than real games
* `plus1`: the status register
* `mode7`: compares a page of text and graphics with pictures of both fields
* `sd_card`, `sdhc_card`: load and save with MMFS
* `serial`, `tcp`: the serial port, directly and through a socket
* `flash_programming`: erases and programs the flash through the FPGA, using the same
  commands as the microcontroller's firmware
* `board_stepping`: like `stepping`, but using the parts of the board

### Testing a game

`run_script` runs a session described by a text file. Commands are documented at the top
of `tests/run_script.cpp`; `tests/tape.script` is an example.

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

With `BOARD=1`, scripts can also put ROMs in the Mega Games Cartridge with `mgc`, and
insert an SD card with `sd`. Follow those, or `rom`, with `reset` for the OS to notice.
This lists what's on a card, using MMFS in sideways RAM:

    # card.script
    rom 5 ../roms/mmfs_swram.rom
    sd sd.img
    reset
    until 5 40 10 >
    type *CAT\n
    frames 50
    screen card.png

    build/board/run_script build/roms card.script --update

### Known problems in the RTL

The simulator does what the VHDL says, including these, in `ElectronULA_max10.vhd`:

* The Mode 7 font is loaded one byte late, so characters are a line too low, and there's
  a white block beside double height text. The pictures for the `mode7` test show this.
  After fixing it, look at the new ones that this makes:
  `UPDATE=1 build/board/test_board build/roms mode7`
* The serial port says that it has received a byte when it's powered up. The tests read
  it before they start.
* When the CPU reads `FC72`, `bus_write_from_internal_device` isn't set, so the data
  buffer looks to be driving the FPGA's data pins at the same time as the FPGA. The
  `plus1` test avoids depending on this, and it hasn't been checked on a real board.

## The board's chips

With `BOARD=1`, `rtl/board_top.v` stands in for the motherboard, and connects the FPGA to
C++ models of the other chips, which are in `board.h`:

* `flash_chip.h`: the W25Q128 flash, with paged ROMs 0, 1 and 12-15, the Mega Games
  Cartridge's 128 banks for each of ROMs 2 and 3, and the Mode 7 character set
* `sdram_chip.h`: the SDRAM, which is paged ROMs 4-7
* `sd_card.h`: an SD card in an image file, or SDHC if that's over 2GB
* `microcontroller.h`: the SPI side of `firmware_d11`, for the serial port and
  programming the flash. The firmware itself isn't run.
* `tcp_serial.h`: connects the serial port to a TCP socket, on this computer only

BASIC (ROMs 10 and 11) and the OS come from the motherboard, as on the real thing.

The flash and SDRAM models count commands that the real chips wouldn't accept, and the
tests check that there weren't any. They don't check timing, and the PLL and the phases
of its clocks aren't simulated, so none of this says whether the board's timing is right.

These make the images to go in the chips:

    python3 make_flash_image.py flash.bin 15=../roms/M7_191.rom mgc0=game.rom
    python3 make_sd_image.py sd.img disc1.ssd disc2.ssd     # for MMFS

`mgc0` to `mgc127` appear as ROM 2, and `mgc128` to `mgc255` as ROM 3.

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

If it's built with `BOARD=1`, the board's ROMs, sideways RAM and expansion hardware are
used instead, and Elkulator only provides what the board doesn't. That's too slow for
playing games, and has had little testing. These options fill in the chips:

    ./elkulator -rtl -board-flash flash.bin -board-sd sd.img -board-serial 6502

* `-board-flash` is an image from `make_flash_image.py`. Changes to it aren't saved.
* `-board-sd` is an SD card image. The Electron's writes do go to the file.
* `-board-serial` listens for a connection on that TCP port, on this computer only, and
  passes bytes to and from the Electron. `nc localhost 6502` will connect to it.

There is only one `build/elkulator`, which has whichever version was built last.

Elkulator needs Allegro 4, which doesn't support current versions of macOS. There,
it is built against `elkulator/allegro5`, which provides the parts of Allegro 4
that Elkulator uses on top of Allegro 5. The menus are in the menu bar, rather
than opened with the Menu key.

## Using the library elsewhere

See `electron_sim.h`. `on_read`/`on_write` connect an emulator's memory map, and
`on_bus_cycle` reports every CPU cycle, for comparing against another 6502.

If the library was built with `BOARD=1`, `board()` gives access to the chips.
Load the flash before the first `reset()`, as the FPGA reads the Mode 7 character set from
it when it powers up. For a serial port on a socket, call `TcpSerial::poll()` regularly.
In Mode 7, `frame()` is one field.

## How it goes faster

Verilator's `eval()` spends a lot of time looking for clock edges. `tick()` knows which
clocks it's changing, so it calls the code Verilator generates for them directly. That
isn't a public interface, so `gen_step.py` reads the details from the generated code, and
stops the build if it doesn't recognise it. That could happen with a different version of
Verilator (this was written with 5.054); `STEP=verilator` will still work.

By default, everything runs on the rising edge of the 16MHz clock, and the 6502 is only
clocked when it's going to do something.

The board also has a 96MHz clock, but most of it has nothing to do most of the time. So
`split_clocks.py` gives each part of the design its own clock, and `ElectronSim::step()`
leaves out the ones that wouldn't change anything. `board_top.v` says when that is, and
has to be kept up to date with the VHDL: if something new needs the 96MHz clock, add it to
`busy` there.

The `stepping` and `board_stepping` tests compare every CPU cycle, and the picture, with a
run that takes no shortcuts.
