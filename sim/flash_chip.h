// Winbond W25Q128JV: 16MB of flash with SPI and QPI interfaces.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

class FlashChip {
public:
    static constexpr uint32_t kSize = 16 << 20;

    // Starts out erased, but with the quad enable bit set, which is how
    // tools/program_flash.py leaves a new board.
    FlashChip() : data_(kSize, 0xff) {}

    void load(const std::string &path, uint32_t addr = 0);
    void save(const std::string &path) const; // all 16MB
    uint8_t peek(uint32_t addr) const { return data_[addr % kSize]; }
    void poke(uint32_t addr, uint8_t v) { data_[addr % kSize] = v; }
    bool modified() const { return modified_; } // erased or programmed through its pins
    // Commands that it didn't recognise or couldn't carry out
    int errors() const { return errors_; }

    // Tell it the levels on its pins.
    void pins(bool nce, bool sck, uint8_t io);
    uint8_t out() const { return out_; } // levels on IO3-0,
    uint8_t oe() const { return oe_; }   // for those with a 1 here

private:
    enum Phase { kCommand, kAddress, kMode, kDataIn, kDataOut, kIgnore };
    void rise(uint8_t io);
    void fall();
    void byte(uint8_t b);
    void command(uint8_t b);
    void after_address();
    void finish();
    void erase(uint32_t size);
    uint8_t next_byte();
    int read_dummies() const { return 2 + 2 * (read_params_ >> 4 & 3); }

    std::vector<uint8_t> data_;
    bool modified_ = false;
    int errors_ = 0;

    // Kept between transactions
    bool qpi_ = false, continuous_ = false, write_enabled_ = false, reset_enabled_ = false;
    uint8_t status_[3] = {0, 2, 0}, read_params_ = 0;
    int busy_ = 0; // status reads that will still say it's busy

    // This transaction
    bool nce_ = true, sck_ = false, quad_ = false;
    Phase phase_ = kCommand;
    uint8_t cmd_ = 0, shift_ = 0, out_shift_ = 0;
    int bits_ = 0, out_bits_ = 0, dummies_ = 0;
    uint32_t addr_ = 0, count_ = 0;
    std::vector<uint8_t> in_;
    uint8_t out_ = 0, oe_ = 0;
};
