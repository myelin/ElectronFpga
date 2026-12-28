// The chips on the Ultimate Electron Upgrade board, apart from the FPGA.
#pragma once

#include "flash_chip.h"
#include "microcontroller.h"
#include "sd_card.h"
#include "sdram_chip.h"

struct Board {
    FlashChip flash;
    SdramChip sdram;
    SdCard sd;
    Microcontroller mcu;

    // Where the FPGA looks for things in flash.  Paged ROMs 0, 1 and 12-15 are at the
    // start, in order.  The Mega Games Cartridge has 128 banks for each of ROMs 2 and 3.
    static constexpr uint32_t kRomSize = 0x4000;
    static constexpr uint32_t kMode7Font = 0xffc000; // loaded when it's powered up
    static constexpr uint32_t mgc_address(int bank, int slot) {
        return 0x400000 | (slot & 1) << 21 | (bank & 127) << 14;
    }
    // Paged ROMs 4-7 are RAM.
    uint8_t peek_sideways(int slot, uint16_t a) const {
        return sdram.peek(sdram_address(slot, a)) >> (a & 1) * 8;
    }
    void poke_sideways(int slot, uint16_t a, uint8_t v) {
        const uint32_t w = sdram_address(slot, a);
        const int shift = (a & 1) * 8;
        sdram.poke(w, (sdram.peek(w) & ~(0xff << shift)) | v << shift);
    }

private:
    static uint32_t sdram_address(int slot, uint16_t a) { return slot << 13 | (a & 0x3fff) >> 1; }
};
