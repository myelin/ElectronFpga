#include "uef_tape.h"

#include <cstring>
#include <stdexcept>
#include <zlib.h>

#include "electron_sim.h"

void UefTape::add_bit(bool one) {
    // 0 = one cycle at 1200Hz, 1 = two cycles at 2400Hz
    const int halves = one ? 4 : 2;
    for (int i = 0; i < halves; i++) {
        carry_ += 16e6 / baud_ / halves;
        const uint32_t n = uint32_t(carry_);
        carry_ -= n;
        pulses_.push_back(n);
    }
}

void UefTape::add_byte(unsigned v, int bits, char parity, int stop_bits) {
    bool odd = false;
    add_bit(false);
    for (int i = 0; i < bits; i++) {
        add_bit(v >> i & 1);
        odd ^= v >> i & 1;
    }
    if (parity == 'E') add_bit(odd);
    if (parity == 'O') add_bit(!odd);
    while (stop_bits--) add_bit(true);
}

void UefTape::add_tone(unsigned cycles) { // of 2400Hz
    for (unsigned i = 0; i < cycles / 2; i++) add_bit(true);
}

void UefTape::add_gap(double seconds) {
    if (seconds > 0 && seconds < 100) pulses_.push_back(uint32_t(seconds * 16e6) | kGap);
}

void UefTape::load(const std::string &path) {
    std::vector<uint8_t> d;
    gzFile f = gzopen(path.c_str(), "rb");
    if (!f) throw std::runtime_error("can't open " + path);
    uint8_t buf[65536];
    for (int n; (n = gzread(f, buf, sizeof buf)) > 0;) d.insert(d.end(), buf, buf + n);
    gzclose(f);
    if (d.size() < 12 || memcmp(d.data(), "UEF File!", 10))
        throw std::runtime_error(path + " is not a UEF file");

    pulses_.clear();
    rewind();
    carry_ = 0;
    baud_ = 1200;
    for (size_t p = 12; p + 6 <= d.size();) {
        const unsigned id = d[p] | d[p + 1] << 8;
        const size_t len = d[p + 2] | d[p + 3] << 8 | d[p + 4] << 16 | size_t(d[p + 5]) << 24;
        const uint8_t *c = &d[p] + 6;
        if (len > d.size() - p - 6) throw std::runtime_error(path + ": truncated chunk");
        p += 6 + len;
        const auto need = [&](size_t n) {
            if (len < n) throw std::runtime_error(path + ": malformed chunk");
        };
        const auto word = [&](size_t i) { return unsigned(c[i] | c[i + 1] << 8); };
        const auto flt = [&] {
            need(4);
            const uint32_t v = c[0] | c[1] << 8 | c[2] << 16 | uint32_t(c[3]) << 24;
            float r;
            memcpy(&r, &v, 4);
            return double(r);
        };
        switch (id) {
        case 0x100: // data, 8N1
            for (size_t i = 0; i < len; i++) add_byte(c[i], 8, 'N', 1);
            break;
        case 0x104: { // data, format specified
            need(3);
            const int stop = c[2] & 0x80 ? 256 - c[2] : c[2];
            for (size_t i = 3; i < len; i++) add_byte(c[i], c[0], char(c[1]), stop);
            break;
        }
        case 0x110: need(2); add_tone(word(0)); break;
        case 0x111: // tone with a dummy byte in it
            need(4);
            add_tone(word(0));
            add_byte(0xaa, 8, 'N', 1);
            add_tone(word(2));
            break;
        case 0x112: need(2); add_gap(word(0) / (2 * baud_)); break;
        case 0x113: { // change of base frequency
            const double b = flt();
            if (b < 300 || b > 4800) throw std::runtime_error(path + ": bad baud rate");
            baud_ = b;
            break;
        }
        case 0x116: add_gap(flt()); break;
        case 0x114: case 0x102:
            throw std::runtime_error(path + ": security cycles/raw bits are not supported");
        default: break; // titles, instructions, inlay scans, ...
        }
    }
}

void UefTape::tick(ElectronSim &e) {
    if (!e.motor() || finished()) return;
    const uint32_t n = pulses_[pos_];
    if (phase_ == 0) {
        if (n & kGap) level_ = false;
        else level_ = !level_;
        e.set_cassette_in(level_);
    }
    if (++phase_ >= (n & ~kGap)) {
        phase_ = 0;
        pos_++;
    }
}
