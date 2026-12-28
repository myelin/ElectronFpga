#include "sd_card.h"

#include <stdexcept>

void SdCard::insert(const std::string &path) {
    remove();
    writable_ = (file_ = fopen(path.c_str(), "r+b"));
    if (!file_) file_ = fopen(path.c_str(), "rb");
    if (!file_) throw std::runtime_error("can't open " + path);
    opened();
}

void SdCard::insert(const std::vector<uint8_t> &image) {
    remove();
    file_ = tmpfile();
    if (!file_ || fwrite(image.data(), 1, image.size(), file_) != image.size())
        throw std::runtime_error("can't make a temporary file for the SD card");
    writable_ = true;
    opened();
}

void SdCard::opened() {
    fseeko(file_, 0, SEEK_END);
    const auto size = ftello(file_);
    blocks_ = size / 512;
    high_capacity_ = size > int64_t(2) << 30;
    reset();
    if (!blocks_) {
        remove();
        throw std::runtime_error("SD card image is smaller than a block");
    }
}

void SdCard::remove() {
    if (file_) fclose(file_);
    file_ = nullptr;
    miso_ = true;
}

void SdCard::reset() {
    idle_ = true;
    app_command_ = reading_ = have_token_ = false;
    writing_ = kNotWriting;
    init_polls_ = 0;
    bits_ = out_bits_ = 0;
    out_.clear();
    in_.clear();
}

std::vector<uint8_t> SdCard::read_block(uint32_t block) {
    std::vector<uint8_t> d(512);
    if (!file_ || fseeko(file_, int64_t(block) * 512, SEEK_SET) || fread(d.data(), 1, 512, file_) != 512)
        throw std::runtime_error("can't read the SD card image");
    return d;
}

void SdCard::rise(bool mosi) {
    // Data is in bytes counted from the end of the command, but the start of a command
    // has to be recognised, as chip select isn't there to show where it is.
    if (writing_ == kNotWriting) {
        if (bits_ == 0 && mosi) return;
        if (bits_ == 1 && !mosi) return; // commands start with 01
        shift_ = shift_ << 1 | mosi;
        if (++bits_ < 48) return;
        bits_ = 0;
        command(shift_ >> 40 & 63, shift_ >> 8);
    } else {
        shift_ = shift_ << 1 | mosi;
        if (++bits_ < 8) return;
        bits_ = 0;
        data_byte(shift_);
    }
}

void SdCard::fall() {
    if (!out_bits_) {
        if (out_.empty() && reading_) {
            if (block_ < blocks_) send_block(read_block(block_++));
            else reading_ = false;
        }
        out_shift_ = 0xff;
        if (!out_.empty()) {
            out_shift_ = out_.front();
            out_.pop_front();
        }
        out_bits_ = 8;
    }
    miso_ = out_shift_ >> 7;
    out_shift_ <<= 1;
    out_bits_--;
}

static uint16_t crc16(const std::vector<uint8_t> &d) {
    uint16_t crc = 0;
    for (uint8_t b : d) {
        crc ^= b << 8;
        for (int i = 0; i < 8; i++) crc = crc & 0x8000 ? crc << 1 ^ 0x1021 : crc << 1;
    }
    return crc;
}

void SdCard::send_block(const std::vector<uint8_t> &block) {
    const uint16_t crc = crc16(block);
    out_.insert(out_.end(), {0xff, 0xfe});
    out_.insert(out_.end(), block.begin(), block.end());
    out_.insert(out_.end(), {uint8_t(crc >> 8), uint8_t(crc)});
}

bool SdCard::locate(uint32_t arg) {
    block_ = high_capacity_ ? arg : arg / 512;
    return high_capacity_ || arg % 512 == 0;
}

void SdCard::command(int cmd, uint32_t arg) {
    const bool app = app_command_;
    app_command_ = false;
    if (cmd == 0) reset();
    out_.clear();
    out_bits_ = 0;
    reading_ = false;
    out_.push_back(0xff);

    const uint8_t ok = idle_ ? kIdle : 0;
    const auto reply = [&](uint8_t r1, std::initializer_list<uint8_t> more = {}) {
        out_.push_back(r1);
        out_.insert(out_.end(), more);
    };
    if (idle_ && ((cmd >= 9 && cmd <= 25) || cmd == 32)) return reply(ok | kIllegal);

    switch (cmd) {
    case 0: reply(ok); break;
    case 41:
        if (!app) return reply(ok | kIllegal);
        // fall through
    case 1: // initialise: takes a few goes
        if (++init_polls_ > 2) idle_ = false;
        reply(idle_ ? kIdle : 0);
        break;
    case 8: reply(ok, {0, 0, uint8_t(arg >> 8 & 0xf), uint8_t(arg)}); break; // voltage
    case 9: { // read CSD, where the size is
        std::vector<uint8_t> csd = {0x00, 0x26, 0x00, 0x32, 0x5f, 0x59, 0x80, 0x00,
                                    0x00, 0x00, 0x00, 0x00, 0x0a, 0x40, 0x00, 0x01};
        if (high_capacity_) {
            const uint32_t n = blocks_ / 1024 - 1;
            csd[0] = 0x40;
            csd[7] = n >> 16 & 0x3f, csd[8] = n >> 8, csd[9] = n;
        } else { // blocks of 1 << 9, in units of 1 << (7 + 2) of them
            const uint32_t n = blocks_ >= 512 ? blocks_ / 512 - 1 : 0;
            csd[6] |= n >> 10 & 3, csd[7] = n >> 2, csd[8] = n << 6;
            csd[9] = 3, csd[10] = 0x80;
        }
        reply(ok);
        send_block(csd);
        break;
    }
    case 10: // read CID
        reply(ok);
        send_block({0, 'S', 'M', 'S', 'D', 'S', 'I', 'M', 0x10, 0, 0, 0, 1, 1, 0x3a, 1});
        break;
    case 12: // stop reading; the reply comes after a byte of whatever was being sent
        reply(0xff, {ok});
        break;
    case 13: reply(ok, {0}); break;                           // status
    case 16: reply(arg == 512 ? ok : ok | kParameterError); break; // block length
    case 17: case 18: case 24: case 25:
        if (!locate(arg)) return reply(ok | kAddressError);
        if (block_ >= blocks_) return reply(ok | kParameterError);
        reply(ok);
        if (cmd == 17) send_block(read_block(block_));
        reading_ = cmd == 18;
        writing_ = cmd == 24 ? kSingle : cmd == 25 ? kMultiple : kNotWriting;
        have_token_ = false;
        break;
    case 23: reply(app ? ok : ok | kIllegal); break; // blocks to pre-erase
    case 55: app_command_ = true; reply(ok); break;
    case 58: reply(ok, {uint8_t((idle_ ? 0 : 0x80) | (high_capacity_ && !idle_ ? 0x40 : 0)), 0xff, 0x80, 0}); break; // OCR
    case 59: reply(ok); break; // CRC checking, which it doesn't do
    default: reply(ok | kIllegal);
    }
}

void SdCard::data_byte(uint8_t b) {
    if (!have_token_) {
        if (writing_ == kMultiple && b == 0xfd) { // stop
            writing_ = kNotWriting;
            out_.insert(out_.end(), {0xff, 0, 0});
        } else if (b == (writing_ == kMultiple ? 0xfc : 0xfe)) {
            have_token_ = true;
            in_.clear();
        } else if (b >> 6 == 1) { // a command: the Electron must have been reset
            writing_ = kNotWriting;
            shift_ = b;
            bits_ = 8;
        }
        return;
    }
    in_.push_back(b);
    if (in_.size() < 512 + 2) return; // with its CRC
    have_token_ = false;
    const bool ok = writable_ && block_ < blocks_ &&
                    !fseeko(file_, int64_t(block_) * 512, SEEK_SET) &&
                    fwrite(in_.data(), 1, 512, file_) == 512 && !fflush(file_);
    block_++;
    out_.clear();
    out_bits_ = 0;
    // Accepted, or write error, and then busy for a while
    out_.insert(out_.end(), {uint8_t(ok ? 0xe5 : 0xed), 0, 0, 0, 0});
    if (writing_ == kSingle) writing_ = kNotWriting;
}
