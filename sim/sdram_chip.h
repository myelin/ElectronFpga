// 32MB SDRAM: 4 banks of 8192 rows of 512 16-bit words.  Only does what
// sdram_simple.v needs: single reads and writes, with a CAS latency of 2.
#pragma once

#include <cstdint>
#include <vector>

class SdramChip {
public:
    SdramChip() : data_(1 << 24) {}

    // By the word address that sdram_simple.v is given
    uint16_t peek(uint32_t addr) const { return data_[addr & 0xffffff]; }
    void poke(uint32_t addr, uint16_t v) { data_[addr & 0xffffff] = v; }
    int errors() const { return errors_; } // commands that weren't allowed

    // Call after each edge of the FPGA's 96MHz clock, with the levels it has just put
    // on the pins.  The chip's own clock edge comes 7.4ns later (max10_pll1.vhd).
    void clock(bool cke, uint8_t cmd, uint8_t bank, uint16_t a, uint8_t dqm, uint16_t dq) {
        oe_ = false;
        // Data for a read is there from the second clock after it, for the FPGA to
        // register on the third.
        if (latency_ && !--latency_) oe_ = true;
        if (cke && cmd < 7) command(cmd, bank, a, dqm, dq);
    }
    uint16_t out() const { return out_; }
    bool oe() const { return oe_; }

private:
    void command(uint8_t cmd, uint8_t bank, uint16_t a, uint8_t dqm, uint16_t dq);

    std::vector<uint16_t> data_;
    int errors_ = 0, latency_ = 0;
    int row_[4] = {-1, -1, -1, -1}; // open row, if any
    bool mode_set_ = false, oe_ = false;
    uint16_t out_ = 0;
};
