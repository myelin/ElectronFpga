// C++ interface to the Verilated Electron (6502 + ULA + 32K RAM), or to the whole
// upgrade board fitted to an Electron, if it was built with BOARD=1.
//
// This is the machine as the RTL implements it, stepped one 16MHz clock at a
// time.  The motherboard's ROMs, the keyboard matrix, the video capture and the
// board's other chips live on the C++ side.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

struct Board;
class VerilatedContext;
class Velectron_sim_top;

class ElectronSim {
public:
    static constexpr int kWidth = 640, kHeight = 256;  // active display area
    static constexpr int kClocksPerFrame = 1024 * 312; // 16MHz clocks, ~50Hz

    // One completed 6502 bus cycle; use this to run in lockstep with an emulator.
    struct BusCycle {
        uint64_t clock;    // 16MHz clock count at the end of the cycle
        uint16_t addr;
        uint8_t data;      // value read or written
        bool read;
        bool sync;         // opcode fetch
        uint8_t rom_latch; // paged ROM number
    };

    ElectronSim();
    ~ElectronSim();

    // The other chips on the board, or null if this isn't a BOARD=1 build.
    Board *board() { return board_.get(); }

    // Slots 0-15 are the paged ROMs; BASIC lives in 10 (mirrored in 11).  With a
    // board, all but those two and the keyboard's (8 and 9) are in its flash or SDRAM.
    void load_os(const std::string &path);
    void load_rom(int slot, const std::string &path);
    void set_writable(int slot, bool writable); // sideways RAM; not for a board's slots

    // Pull the reset line low for a while.  The first time, this also waits for a
    // board to finish powering up, so its flash has to have been loaded before then.
    void reset(int clocks = 64);
    void tick(); // one 16MHz clock
    // Use Verilator's own scheduler, which is much slower.  Only for checking that
    // the results are the same.
    void set_verilator_step(bool on);
    void run_clocks(uint64_t n);
    void run_frames(int n);

    uint8_t peek(uint16_t addr) const;       // RAM, 0000-7FFF
    void poke(uint16_t addr, uint8_t value);

    // Keyboard, by matrix position (see src/common/ps2kybrd/keyboard.vhd).
    void set_key(int row, int col, bool down);
    void release_all_keys();
    void type(const std::string &text); // '\n' is RETURN; runs the machine

    // Last complete frame, one byte per pixel: bit 0 red, 1 green, 2 blue.
    const std::vector<uint8_t> &frame() const { return frame_; }
    uint64_t frame_count() const { return frames_; }
    void write_png(const std::string &path) const;
    // Is the frame identical to a picture saved by write_png()?
    bool matches_png(const std::string &path) const;
    // Recognise text in the frame by matching pixels against the OS font.
    // Unrecognised cells come back as '~'.
    std::string screen_text(int columns, int line_height) const;

    bool sound() const;
    bool motor() const;
    bool caps() const;
    void set_cassette_in(bool level);
    bool cassette_out() const;

    uint64_t clocks() const { return clocks_; }
    std::function<void(const BusCycle &)> on_bus_cycle;

    // Called after every 16MHz clock, e.g. to drive the cassette input.
    std::function<void()> on_clock;

    // Replace the built-in ROMs with an emulator's memory map.  Called exactly
    // once per CPU access to 8000-FDFF and FF00-FFFF, except for keyboard reads.
    std::function<uint8_t(uint8_t rom_latch, uint16_t addr)> on_read;
    std::function<void(uint8_t rom_latch, uint16_t addr, uint8_t data)> on_write;
    // Interrupts from expansion hardware (true = asserted)
    void set_irq(bool asserted);
    void set_nmi(bool asserted);

    // Have the board's microcontroller do an SPI transaction with the FPGA, and return
    // what it received.  Runs the machine.
    std::vector<uint8_t> mcu_transfer(const std::vector<uint8_t> &tx);

private:
    void step(bool cpu_edge);
    bool running() const; // not being reset
    bool chips96();
    std::string png_pixels() const;
    uint8_t default_read(uint8_t rom_latch, uint16_t addr) const;
    void sync_verilator();
    void capture_video();

    std::unique_ptr<VerilatedContext> ctx_;
    std::unique_ptr<Velectron_sim_top> top_;
    std::unique_ptr<Board> board_;
    std::array<uint8_t, 16384> os_;
    std::array<std::array<uint8_t, 16384>, 16> roms_;
    std::array<bool, 16> writable_{};
    std::array<uint8_t, 14> keys_; // active low
    int kbd_addr_ = -1;            // address the kbd input was last worked out for

    uint64_t clocks_ = 0, frames_ = 0;
    std::vector<uint8_t> frame_, drawing_;
    bool verilator_step_ = false;
    bool inputs_changed_ = true; // since the logic they feed was last evaluated
    int x_ = 0, line_ = 0, sync_low_ = 0;

    // For a board
    uint64_t clocks96_ = 0;
    int skipped96_ = 0;    // 96MHz clocks since the FPGA last saw one, up to 31
    int since_reset_ = 0;  // 16MHz clocks, up to 16
};
