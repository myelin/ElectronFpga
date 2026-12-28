#include "flash_chip.h"

#include <fstream>
#include <iterator>
#include <stdexcept>

void FlashChip::load(const std::string &path, uint32_t addr) {
    std::ifstream f(path, std::ios::binary);
    const std::vector<char> d((std::istreambuf_iterator<char>(f)), {});
    if (d.empty() || addr > kSize || d.size() > kSize - addr)
        throw std::runtime_error(path + ": missing, empty or too big for the flash");
    std::copy(d.begin(), d.end(), data_.begin() + addr);
}

void FlashChip::save(const std::string &path) const {
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char *>(data_.data()), data_.size());
    if (!f.flush()) throw std::runtime_error("can't write " + path);
}

void FlashChip::pins(bool nce, bool sck, uint8_t io) {
    if (nce) {
        if (!nce_) finish();
        nce_ = true;
        sck_ = sck;
        return;
    }
    if (nce_) {
        nce_ = false;
        phase_ = continuous_ ? kAddress : kCommand;
        quad_ = qpi_ || continuous_;
        bits_ = dummies_ = out_bits_ = 0;
        addr_ = count_ = 0;
        in_.clear();
        if (continuous_) cmd_ = 0xeb;
    }
    if (sck != sck_) sck ? rise(io) : fall();
    sck_ = sck;
}

void FlashChip::rise(uint8_t io) {
    if (dummies_) {
        dummies_--;
        return;
    }
    if (phase_ == kDataOut || phase_ == kIgnore) return;
    shift_ = quad_ ? shift_ << 4 | (io & 0xf) : shift_ << 1 | (io & 1);
    bits_ += quad_ ? 4 : 1;
    if (bits_ == 8) {
        bits_ = 0;
        byte(shift_);
    }
}

void FlashChip::fall() {
    if (dummies_ || phase_ != kDataOut) return;
    if (!out_bits_) {
        out_shift_ = next_byte();
        out_bits_ = 8;
    }
    if (quad_) {
        out_ = out_shift_ >> 4;
        oe_ = 0xf;
        out_shift_ <<= 4;
        out_bits_ -= 4;
    } else {
        out_ = out_shift_ >> 6 & 2;
        oe_ = 2;
        out_shift_ <<= 1;
        out_bits_--;
    }
}

void FlashChip::byte(uint8_t b) {
    switch (phase_) {
    case kCommand:
        command(b);
        break;
    case kAddress:
        addr_ = addr_ << 8 | b;
        if (++count_ == 3) {
            count_ = 0;
            after_address();
        }
        break;
    case kMode:
        continuous_ = (b & 0x30) == 0x20;
        dummies_ = qpi_ ? read_dummies() - 2 : 4;
        phase_ = kDataOut;
        break;
    case kDataIn:
        in_.push_back(b);
        break;
    default:
        break;
    }
}

void FlashChip::command(uint8_t b) {
    cmd_ = b;
    phase_ = kIgnore;
    const bool reset = reset_enabled_ && b == 0x99;
    reset_enabled_ = b == 0x66;
    if (busy_ && b != 0x05 && b != 0x35 && b != 0x15) {
        errors_++;
        cmd_ = 0;
        return;
    }
    switch (b) {
    case 0x05: case 0x35: case 0x15: // read status 1-3
    case 0x9f:                       // read JEDEC ID
        phase_ = kDataOut;
        break;
    case 0x03: // read; the only one here that isn't available in QPI mode
        if (qpi_) {
            errors_++;
            break;
        }
        phase_ = kAddress;
        break;
    case 0xeb: // fast read quad I/O
        quad_ = true;
        phase_ = kAddress;
        break;
    case 0x0b:                       // fast read
    case 0x90: case 0xab:            // read manufacturer and device ID, or just device ID
    case 0x02:                       // page program
    case 0x20: case 0x52: case 0xd8: // erase 4KB, 32KB, 64KB
        phase_ = kAddress;
        break;
    case 0x01: case 0x31: case 0x11: // write status
    case 0xc0:                       // set read parameters
        phase_ = kDataIn;
        break;
    case 0x06: case 0x50: write_enabled_ = true; break;
    case 0x04: write_enabled_ = false; break;
    case 0x38: // enter QPI, which only works if quad enable is set
        if (status_[1] & 2) qpi_ = true;
        else errors_++;
        break;
    case 0xff: qpi_ = false; break;
    case 0x99: // reset
        if (reset) {
            qpi_ = write_enabled_ = false;
            read_params_ = 0;
        }
        break;
    case 0x66: case 0xc7: case 0x60: // enable reset; erase chip, which finish() does
        break;
    default:
        errors_++;
    }
}

void FlashChip::after_address() {
    switch (cmd_) {
    case 0xeb: phase_ = kMode; break;
    case 0x02: phase_ = kDataIn; break;
    case 0x0b:
        dummies_ = qpi_ ? read_dummies() : 8;
        phase_ = kDataOut;
        break;
    case 0x03: case 0x90: case 0xab: phase_ = kDataOut; break;
    default: phase_ = kIgnore; // erases
    }
}

uint8_t FlashChip::next_byte() {
    static const uint8_t jedec[] = {0xef, 0x40, 0x18}, ids[] = {0xef, 0x17};
    switch (cmd_) {
    case 0x05: {
        // There's no notion of time here, so be busy for a few looks at the status.
        const uint8_t s = (status_[0] & 0xfc) | write_enabled_ << 1 | (busy_ > 0);
        if (busy_) busy_--;
        return s;
    }
    case 0x35: return status_[1];
    case 0x15: return status_[2];
    case 0x9f: return jedec[count_++ % 3];
    case 0x90: return ids[addr_++ & 1];
    case 0xab: return ids[1];
    default: return data_[addr_++ % kSize];
    }
}

void FlashChip::erase(uint32_t size) {
    const uint32_t start = addr_ % kSize & ~(size - 1);
    std::fill_n(data_.begin() + start, size, 0xff);
}

// Chip select has gone high, which is when writing happens.
void FlashChip::finish() {
    oe_ = 0;
    const bool whole = !bits_; // it ignores a transaction that stops part way through a byte
    const bool status = cmd_ == 0x01 || cmd_ == 0x31 || cmd_ == 0x11;
    if (phase_ == kDataIn && whole && cmd_ == 0xc0 && !in_.empty()) read_params_ = in_[0];

    const bool program = cmd_ == 0x02 && phase_ == kDataIn && !in_.empty();
    const bool sector = (cmd_ == 0x20 || cmd_ == 0x52 || cmd_ == 0xd8) && phase_ == kIgnore;
    const bool chip = cmd_ == 0xc7 || cmd_ == 0x60;
    if (!whole || !(program || sector || chip || (status && !in_.empty()))) return;
    if (!write_enabled_) {
        errors_++;
        return;
    }
    if (status) {
        const int first = cmd_ == 0x01 ? 0 : cmd_ == 0x31 ? 1 : 2;
        for (size_t i = 0; i < in_.size() && first + i < 3; i++) status_[first + i] = in_[i];
    } else {
        modified_ = true;
        // Programming can only clear bits, and wraps round within a 256 byte page.
        if (program)
            for (size_t i = 0; i < in_.size(); i++)
                data_[(addr_ & 0xffff00) | ((addr_ + i) & 0xff)] &= in_[i];
        else
            erase(chip ? kSize : cmd_ == 0x20 ? 0x1000 : cmd_ == 0x52 ? 0x8000 : 0x10000);
    }
    write_enabled_ = false;
    busy_ = 3;
}
