// SD card, in SPI mode, with its contents in a file.
#pragma once

#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

class SdCard {
public:
    SdCard() = default;
    SdCard(const SdCard &) = delete;
    ~SdCard() { remove(); }

    // Writes go to the file, unless it can't be written to; then they fail.  Cards over
    // 2GB are SDHC.
    void insert(const std::string &path);
    void insert(const std::vector<uint8_t> &image); // writes don't go anywhere
    void remove();
    bool inserted() const { return file_; }
    std::vector<uint8_t> read_block(uint32_t block);

    // Tell it the levels on its pins, whenever one changes.  Returns MISO.
    bool pins(bool nss, bool sck, bool mosi) {
        if (sck != sck_ && !nss && file_) sck ? rise(mosi) : fall();
        sck_ = sck;
        return miso_;
    }

private:
    enum { kIdle = 1, kIllegal = 4, kAddressError = 0x20, kParameterError = 0x40 }; // R1

    void opened();
    void reset();
    void rise(bool mosi);
    void fall();
    void command(int cmd, uint32_t arg);
    void data_byte(uint8_t b);
    void send_block(const std::vector<uint8_t> &block);
    bool locate(uint32_t arg); // sets block_

    std::FILE *file_ = nullptr;
    bool writable_ = false, high_capacity_ = false;
    uint32_t blocks_ = 0;

    bool sck_ = false, miso_ = true;
    uint64_t shift_ = 0;
    int bits_ = 0;
    std::deque<uint8_t> out_;
    uint8_t out_shift_ = 0;
    int out_bits_ = 0;

    bool idle_ = true, app_command_ = false;
    int init_polls_ = 0;
    uint32_t block_ = 0;
    bool reading_ = false;                             // CMD18
    enum { kNotWriting, kSingle, kMultiple } writing_ = kNotWriting; // CMD24, CMD25
    bool have_token_ = false;
    std::vector<uint8_t> in_;
};
