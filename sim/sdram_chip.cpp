#include "sdram_chip.h"

void SdramChip::command(uint8_t cmd, uint8_t bank, uint16_t a, uint8_t dqm, uint16_t dq) {
    int &row = row_[bank];
    bool ok = true;
    const auto all_closed = [&] { return row_[0] < 0 && row_[1] < 0 && row_[2] < 0 && row_[3] < 0; };
    switch (cmd) { // CS (low), RAS, CAS, WE
    case 3: // activate
        ok = row < 0 && mode_set_;
        row = a & 0x1fff;
        break;
    case 5: case 4: { // read, write
        ok = row >= 0 && !(a & 0x400); // no auto-precharge
        if (!ok) break;
        uint16_t &word = data_[bank << 22 | row << 9 | (a & 0x1ff)];
        if (cmd == 5) {
            out_ = word;
            latency_ = 2;
        } else {
            const uint16_t mask = (dqm & 1 ? 0 : 0xff) | (dqm & 2 ? 0 : 0xff00);
            word = (word & ~mask) | (dq & mask);
        }
        break;
    }
    case 2: // precharge
        if (a & 0x400) row_[0] = row_[1] = row_[2] = row_[3] = -1;
        else row = -1;
        break;
    case 1: // refresh
        ok = all_closed();
        break;
    case 0: // set mode: insist on a CAS latency of 2 and a burst length of 1
        ok = all_closed() && (a & 0x77) == 0x20;
        mode_set_ = true;
        break;
    default: // burst stop
        ok = false;
    }
    errors_ += !ok;
}
