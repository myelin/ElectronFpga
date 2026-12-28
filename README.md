# ElectronFpga

Inspired by [a thread on
Stardot](https://stardot.org.uk/forums/viewtopic.php?f=3&t=9223), this project
implements the Acorn Electron ULA in various FPGAs, and can emulate a full
Electron system on an FPGA eval board.

Features:
- Everything that was in the original Elk ULA (including cassette I/O)
- Turbo mode (memory access at 2MHz)
- JAFA Mode 7
- VGA output
- SD card access and MMFS

## Hardware targets

### Papilio Duo (Xilinx Spartan 6)

This can be used as a standalone Electron emulator, or with an adapter board
and some level shifters, as a ULA replacement.

### Altera DE1

This can be used as a standalone Electron emulator.

### Intel Max 10 (pcb/ folder in this repository)

This is a board designed specifically for this project, to fit inside an
Electron with its ULA replaced with turned-pin sockets.  Components:

- Intel Max 10 10M08SCU169 FPGA with 8k LUTs and 42kB block RAM.
- 32MB SDRAM
- 8+MB flash
- micro SD socket
- micro USB port
- stereo DAC for audio

## Simulator

The `sim/` folder compiles the VHDL to C++, using GHDL and Verilator, so the
design can be tested without any hardware. The VHDL is still the only source;
nothing is ported by hand. There are two versions:

- The default build simulates an Electron: the ULA and 6502 RTL, with the RAM
  and ROMs. It runs a little faster than real time on an M2 MacBook Air.
- `BOARD=1` simulates the whole Max 10 board, using its real top level, with C++
  models of the chips around the FPGA: the flash (paged ROMs, Mega Games
  Cartridge and Mode 7 font), the SDRAM (sideways RAM), an SD card in an image
  file, and the microcontroller, whose serial port is connected to a TCP socket.
  It runs at about a third of real time, so it's for testing rather than playing.

Either one can be used to:

- Run the automatic tests, which boot the Electron, load from tape, and compare
  the screen with reference pictures. `BOARD=1` adds tests for the rest of the
  board, including loading and saving with MMFS.
- Test a game, with a script that loads it, types, and checks the screen.
- Run [Elkulator](https://github.com/stardot/elkulator) with the RTL in place of
  its own 6502, ULA and main RAM.

With GHDL and Verilator installed:

    cd sim
    make -j4 test            # just the Electron
    make -j4 test BOARD=1    # the whole board

See [sim/README.md](sim/README.md) for what to install, the other options, and
what isn't simulated.
