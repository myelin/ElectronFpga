#include "electron_sim.h"
#include "board.h"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <zlib.h>

#include "Velectron_sim_top.h"
#include "Velectron_sim_top___024root.h"
#include "verilated.h"
#ifndef VERILATOR_STEP
#include "step.h"
#endif

// Name GHDL and Verilator give to RAM_32K_DualPort's memory array.
#ifdef ELECTRON_BOARD
#define SIM_RAM rootp->electron_sim_top__DOT__board__DOT__ula__DOT__ram_32k_gen_ram_32k__DOT__ram
#else
#define SIM_RAM rootp->electron_sim_top__DOT__ula__DOT__ram_32k_gen_ram_32k__DOT__ram
#endif

static void load16k(const std::string &path, std::array<uint8_t, 16384> &dest) {
    std::ifstream f(path, std::ios::binary);
    std::vector<char> d((std::istreambuf_iterator<char>(f)), {});
    if (d.empty() || d.size() > dest.size())
        throw std::runtime_error(path + ": missing, empty or larger than 16KB");
    // 8KB ROMs appear twice in the 16KB slot
    for (size_t i = 0; i < dest.size(); i++) dest[i] = d[i % d.size()];
}

ElectronSim::ElectronSim()
    : ctx_(new VerilatedContext), top_(new Velectron_sim_top(ctx_.get())),
      frame_(kWidth * kHeight), drawing_(kWidth * kHeight) {
    os_.fill(0xff);
    for (auto &r : roms_) r.fill(0xff);
    release_all_keys();
    top_->cas_in = 0;
    top_->sd_miso = 1;
    top_->ext_irq_n = 1;
    top_->ext_nmi_n = 1;
#ifdef ELECTRON_BOARD
    board_.reset(new Board);
    top_->rst_n = 1;
    top_->mcu_ss = 1;
    top_->elapsed96 = 1;
#endif
}

ElectronSim::~ElectronSim() { top_->final(); }

void ElectronSim::load_os(const std::string &path) { load16k(path, os_); }
void ElectronSim::load_rom(int slot, const std::string &path) {
    auto &rom = roms_.at(slot);
    load16k(path, rom);
    if (!board_ || slot == 10 || slot == 11) return;
    if (slot == 8 || slot == 9) throw std::runtime_error("ROMs 8 and 9 are the keyboard");
    for (int i = 0; i < 16384; i++) {
        if (slot >= 4 && slot < 8) board_->poke_sideways(slot, i, rom[i]);
        else board_->flash.poke((slot == 2 || slot == 3 ? Board::mgc_address(0, slot) : slot << 14) + i, rom[i]);
    }
}

void ElectronSim::set_writable(int slot, bool w) {
    if (board_ && slot != 10 && slot != 11)
        throw std::runtime_error("the board decides which of its ROMs are writable");
    writable_.at(slot) = w;
}

// tick() doesn't keep Verilator's record of the previous clock and reset levels up
// to date.  Do that before relying on it to spot an edge.
void ElectronSim::sync_verilator() {
    if (!clocks_) return;
    top_->clk_16M00 = 0;
    top_->clk_cpu = 0;
#ifdef ELECTRON_BOARD
    top_->clk_96M00 = top_->clk_via = top_->clk_crtc = top_->clk_ttxt = top_->clk_ttxt_rom = 0;
#endif
    top_->eval();
}

bool ElectronSim::running() const {
#ifdef ELECTRON_BOARD
    return top_->rst_n && top_->rst_out_n;
#else
    return top_->rst_n;
#endif
}

void ElectronSim::set_verilator_step(bool on) {
    sync_verilator();
    verilator_step_ = on;
    inputs_changed_ = true;
}

void ElectronSim::reset(int clocks) {
    sync_verilator();
    top_->rst_n = 0;
    since_reset_ = 0;
    run_clocks(clocks);
#ifdef ELECTRON_BOARD
    for (int i = 0; !top_->rst_out_n; i++) {
        if (i > 1000000) throw std::runtime_error("the board didn't come out of reset");
        tick();
    }
#endif
    top_->rst_n = 1;
    inputs_changed_ = true;
}

uint8_t ElectronSim::default_read(uint8_t latch, uint16_t a) const {
    if (a < 0xc000) return roms_[latch][a & 0x3fff];
    if (a < 0xfc00 || a >= 0xff00) return os_[a & 0x3fff];
    return 0xff; // nothing is fitted at FC00-FDFF
}

void ElectronSim::tick() {
    const bool cpu_edge = top_->bus_clken;
    const uint16_t a = top_->bus_addr;

    // Set up inputs for this clock edge.
    if (a != kbd_addr_) {
        kbd_addr_ = a;
        uint8_t k = 0xf;
        for (int row = 0; row < 14; row++)
            if (!(a >> row & 1)) k &= keys_[row];
        top_->kbd = k;
        inputs_changed_ = true;
    }
    if (cpu_edge) {
        const uint8_t latch = top_->rom_latch;
        const bool read = top_->bus_rnw;
        bool external = a >= 0x8000 && a >> 8 != 0xfe;
        // The keyboard occupies ROM slots 8 and 9.
        if ((a & 0xc000) == 0x8000 && (latch & 0xe) == 8) external = false;
#ifdef ELECTRON_BOARD
        if (read && !top_->bus_external) external = false;
#endif
        if (external && running()) {
            if (read) {
                top_->bus_din = on_read ? on_read(latch, a) : default_read(latch, a);
                inputs_changed_ = true;
            } else if (on_write)
                on_write(latch, a, top_->bus_dout);
            else if (a < 0xc000 && writable_[latch])
                roms_[latch][a & 0x3fff] = top_->bus_dout;
        }
    }

    step(cpu_edge);
    clocks_++;
    capture_video();
    if (on_clock) on_clock();
}

// Tell on_bus_cycle about a CPU cycle, once the inputs for its clock edge have
// reached the data bus.
#define REPORT()                                                                         \
    if (cpu_edge && on_bus_cycle && running()) {                                         \
        const bool read = top_->bus_rnw;                                                 \
        on_bus_cycle({clocks_, top_->bus_addr, read ? top_->bus_rdata : top_->bus_dout,  \
                      read, bool(top_->bus_sync), top_->rom_latch});                     \
    }

#ifndef ELECTRON_BOARD

void ElectronSim::step(bool cpu_edge) {
#ifndef VERILATOR_STEP
    if (running() && !verilator_step_) {
        // Everything happens on the rising edge, except for resets, so run its logic
        // directly.  See gen_step.py.
        auto *const root = top_->rootp;
        if (inputs_changed_) {
            inputs_changed_ = false;
            STEP_EVAL_ICO(root, 0);
        }
        REPORT();
        root->__VnbaTriggered[0] = cpu_edge ? kTrig_clk_16M00 | kTrig_clk_cpu : kTrig_clk_16M00;
        STEP_EVAL_NBA(root);
        return;
    }
#endif
    top_->clk_16M00 = 0;
    top_->clk_cpu = 0;
    top_->eval();
    REPORT();
    top_->clk_16M00 = 1;
    top_->clk_cpu = cpu_edge;
    top_->eval();
}

std::vector<uint8_t> ElectronSim::mcu_transfer(const std::vector<uint8_t> &) {
    throw std::runtime_error("this was built without the board");
}

#else

#ifdef VERILATOR_STEP
enum {
    kTrig_clk_16M00 = 1, kTrig_clk_cpu = 2, kTrig_clk_via = 4, kTrig_clk_crtc = 8,
    kTrig_clk_96M00 = 16, kTrig_clk_ttxt = 32, kTrig_clk_ttxt_rom = 64
};
#endif

// Let the memory chips respond to a 96MHz clock edge.  Returns whether the FPGA's
// inputs changed.
bool ElectronSim::chips96() {
    auto &flash = board_->flash;
    auto &sdram = board_->sdram;
    flash.pins(top_->flash_nce, top_->flash_sck_first, top_->flash_io);
    flash.pins(top_->flash_nce, top_->flash_sck_second, top_->flash_io);
    sdram.clock(top_->sdram_cke, top_->sdram_cmd, top_->sdram_ba, top_->sdram_a, top_->sdram_dqm, top_->sdram_dq);
    if (flash.oe() == top_->flash_oe && flash.out() == top_->flash_out && sdram.oe() == top_->sdram_oe) return false;
    top_->flash_oe = flash.oe();
    top_->flash_out = flash.out();
    top_->sdram_oe = sdram.oe();
    top_->sdram_out = sdram.out();
    return true;
}

// Run six 96MHz clocks.  The 16MHz clock ticks on the first of them.
//
// Usually, most of the design has nothing to do on most clocks, so leave those out.
// See board_top.v for what each part needs.  With verilator_step_, everything gets
// every clock, as on the real board, to check that that makes no difference.
void ElectronSim::step(bool cpu_edge) {
    const bool all = verilator_step_;
    if (!running()) since_reset_ = 0;
    else if (since_reset_ < 16) since_reset_++;
    const bool settled = since_reset_ == 16; // everything has noticed the end of the reset
#ifdef VERILATOR_STEP
    const bool direct = false;
#else
    const bool direct = settled && !all;
    auto *const root = top_->rootp;
#endif
    if (top_->all_clocks != all) {
        top_->all_clocks = all;
        inputs_changed_ = true;
    }
    for (int i = 0; i < 6; i++) {
        clocks96_++;
        if (skipped96_ < 31) skipped96_++;
        int clocks = 0;
        if (i == 0) {
            clocks = kTrig_clk_16M00;
            if (cpu_edge || !settled || all) clocks |= kTrig_clk_cpu;
            if (top_->via_clken || all) clocks |= kTrig_clk_via;
            if (top_->crtc_clken || all) clocks |= kTrig_clk_crtc;
        }
        const int phase = clocks96_ & 7;
        if ((phase == 2 && clocks96_ > 2) || all) clocks |= kTrig_clk_ttxt;
        if (phase == 1 || !settled || all) clocks |= kTrig_clk_ttxt_rom;
        const int quiet = top_->quiet96;
        if (!settled || all || quiet == 0 || (quiet < 31 && skipped96_ >= quiet) || board_->mcu.active()) {
            clocks |= kTrig_clk_96M00;
            if (top_->elapsed96 != skipped96_) {
                top_->elapsed96 = skipped96_;
                inputs_changed_ = true;
            }
            skipped96_ = 0;
        }
#ifndef VERILATOR_STEP
        if (direct) {
            if (clocks) {
                if (inputs_changed_) {
                    inputs_changed_ = false;
                    STEP_EVAL_ICO(root, 0);
                }
                if (i == 0) REPORT();
                root->__VnbaTriggered[0] = clocks;
                STEP_EVAL_NBA(root);
            }
        } else
#endif
        {
            const auto set = [&](int c) {
                top_->clk_16M00 = (c & kTrig_clk_16M00) != 0;
                top_->clk_cpu = (c & kTrig_clk_cpu) != 0;
                top_->clk_via = (c & kTrig_clk_via) != 0;
                top_->clk_crtc = (c & kTrig_clk_crtc) != 0;
                top_->clk_96M00 = (c & kTrig_clk_96M00) != 0;
                top_->clk_ttxt = (c & kTrig_clk_ttxt) != 0;
                top_->clk_ttxt_rom = (c & kTrig_clk_ttxt_rom) != 0;
                top_->eval();
            };
            set(0);
            if (i == 0) REPORT();
            set(clocks);
        }
        if (clocks & kTrig_clk_96M00 && chips96()) inputs_changed_ = true;
        if (board_->mcu.clock(top_->mcu_miso)) {
            top_->mcu_ss = board_->mcu.ss();
            top_->mcu_sck = board_->mcu.sck();
            top_->mcu_mosi = board_->mcu.mosi();
            inputs_changed_ = true;
        }
    }
    const bool miso = board_->sd.pins(top_->sd_ss, top_->sd_clk, top_->sd_mosi);
    if (miso != top_->sd_miso) {
        top_->sd_miso = miso;
        inputs_changed_ = true;
    }
}

std::vector<uint8_t> ElectronSim::mcu_transfer(const std::vector<uint8_t> &tx) {
    board_->mcu.start(tx);
    while (!board_->mcu.idle()) tick();
    return board_->mcu.reply();
}

#endif

// Recover the raster position from composite sync alone, as a monitor would.
// Numbers are the 50Hz non-interlaced timings in ElectronULA.vhd.
void ElectronSim::capture_video() {
    if (++x_ == 1024) {
        x_ = 0;
        if (++line_ == 312) line_ = 0;
        if (line_ == kHeight) {
            frame_ = drawing_;
            frames_++;
        }
    }
    if (!top_->csync) {
        if (sync_low_++ == 0 && line_ != 274) x_ = 768; // hsync leading edge
    } else {
        if (sync_low_ > 200) { // end of vsync
            line_ = 276;
            x_ = 511;
        }
        sync_low_ = 0;
    }
    int x = x_, y = line_;
#ifdef ELECTRON_BOARD
    // The 6845 starts its picture earlier.  Its 250 lines go at the top of the frame,
    // which only shows one field, as the ULA's modes aren't interlaced.
    if (top_->mode7) {
        x += 15;
        y += 6;
        if (x >= 1024) x -= 1024, y++;
        if (y >= 312) y -= 312;
    }
#endif
    if (y < kHeight && x < kWidth)
        drawing_[y * kWidth + x] = top_->red | top_->green << 1 | top_->blue << 2;
}

void ElectronSim::run_clocks(uint64_t n) {
    while (n--) tick();
}

void ElectronSim::run_frames(int n) { run_clocks(uint64_t(n) * kClocksPerFrame); }

uint8_t ElectronSim::peek(uint16_t a) const { return top_->SIM_RAM[a & 0x7fff]; }
void ElectronSim::poke(uint16_t a, uint8_t v) { top_->SIM_RAM[a & 0x7fff] = v; }

void ElectronSim::set_key(int row, int col, bool down) {
    if (down) keys_.at(row) &= ~(1 << col);
    else keys_.at(row) |= 1 << col;
    kbd_addr_ = -1;
}

void ElectronSim::release_all_keys() {
    keys_.fill(0xf);
    kbd_addr_ = -1;
}

void ElectronSim::type(const std::string &text) {
    // Indexed by row * 4 + column, unshifted then shifted.
    static const char *const plain = "\0\0\0 \0\0\n\x7f-\0:\0" "0p;/9ol.8ik,7ujm6yhn5tgb4rfv3edc2wsx1qaz";
    static const char *const shifted = "\0\0\0\0\0\0\0\0=\0*\0@\0+?)\0\0>(\0\0<'\0\0\0&\0\0\0%\0\0\0$\0\0\0#\0\0\0\"\0\0\0!\0\0\0";
    for (char c : text) {
        // Caps Lock is on after a reset, so letters come out in upper case.
        const char want = c >= 'A' && c <= 'Z' ? c + 32 : c;
        int key = -1;
        bool shift = false;
        for (int i = 0; i < 52 && want; i++) {
            if (plain[i] == want) key = i;
            if (shifted[i] == want) key = i, shift = true;
        }
        if (key < 0) throw std::runtime_error(std::string("can't type '") + c + "'");
        set_key(13, 3, shift);
        set_key(key / 4, key % 4, true);
        run_frames(3);
        release_all_keys();
        run_frames(3);
    }
}

// 8-bit palettised PNG data, with lines doubled to give about the right shape
std::string ElectronSim::png_pixels() const {
    std::string raw;
    for (int y = 0; y < kHeight * 2; y++) {
        raw += '\0'; // no filter
        raw.append(reinterpret_cast<const char *>(&frame_[y / 2 * kWidth]), kWidth);
    }
    return raw;
}

static std::string be32(uint32_t v) {
    return {char(v >> 24), char(v >> 16), char(v >> 8), char(v)};
}

void ElectronSim::write_png(const std::string &path) const {
    const std::string raw = png_pixels();
    uLongf n = compressBound(raw.size());
    std::string z(n, 0);
    compress2(reinterpret_cast<Bytef *>(&z[0]), &n, reinterpret_cast<const Bytef *>(raw.data()), raw.size(), 9);
    z.resize(n);
    std::string palette;
    for (int c = 0; c < 8; c++)
        for (int bit = 0; bit < 3; bit++) palette += c >> bit & 1 ? char(255) : '\0';

    std::ofstream f(path, std::ios::binary);
    f << "\x89PNG\r\n\x1a\n";
    const auto chunk = [&](const std::string &type, const std::string &data) {
        const std::string body = type + data;
        f << be32(data.size()) << body
          << be32(crc32(0, reinterpret_cast<const Bytef *>(body.data()), body.size()));
    };
    chunk("IHDR", be32(kWidth) + be32(kHeight * 2) + std::string("\x08\x03\0\0\0", 5));
    chunk("PLTE", palette);
    chunk("IDAT", z);
    chunk("IEND", "");
    if (!f.flush()) throw std::runtime_error("can't write " + path);
}

bool ElectronSim::matches_png(const std::string &path) const {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("can't open " + path);
    const std::string d((std::istreambuf_iterator<char>(f)), {});
    const size_t p = d.find("IDAT"); // write_png() only ever writes one
    const std::string want = png_pixels();
    std::string got(want.size(), 0);
    uLongf n = got.size();
    if (p == std::string::npos ||
        uncompress(reinterpret_cast<Bytef *>(&got[0]), &n, reinterpret_cast<const Bytef *>(&d[p + 4]), d.size() - p - 4) != Z_OK)
        throw std::runtime_error(path + " wasn't written by this program");
    return got == want;
}

std::string ElectronSim::screen_text(int columns, int line_height) const {
    const int cw = kWidth / columns;
    std::string out;
    for (int y = 0; y + 8 <= kHeight; y += line_height) {
        std::string row;
        for (int cx = 0; cx < columns; cx++) {
            uint8_t cell[8];
            for (int l = 0; l < 8; l++) {
                cell[l] = 0;
                for (int b = 0; b < 8; b++)
                    if (frame_[(y + l) * kWidth + cx * cw + b * cw / 8]) cell[l] |= 0x80 >> b;
            }
            char found = '~';
            for (int c = 32; c < 127 && found == '~'; c++) // font is at C000 in the OS
                if (!memcmp(cell, &os_[(c - 32) * 8], 8)) found = char(c);
            row += found;
        }
        row.erase(row.find_last_not_of(' ') + 1);
        out += row + "\n";
    }
    return out;
}

bool ElectronSim::sound() const { return top_->sound; }
bool ElectronSim::motor() const { return top_->motor; }
bool ElectronSim::caps() const { return top_->caps; }
void ElectronSim::set_cassette_in(bool level) {
    if (top_->cas_in == level) return;
    top_->cas_in = level;
    inputs_changed_ = true;
}
void ElectronSim::set_irq(bool a) {
    top_->ext_irq_n = !a;
    inputs_changed_ = true;
}
void ElectronSim::set_nmi(bool a) {
    top_->ext_nmi_n = !a;
    inputs_changed_ = true;
}
bool ElectronSim::cassette_out() const { return top_->cas_out; }

// Some builds of Verilator's runtime expect the application to provide this.
double sc_time_stamp() { return 0; }
