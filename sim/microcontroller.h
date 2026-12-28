// The board's microcontroller (firmware_d11), as seen by the FPGA: an SPI master, at
// 8MHz, that passes bytes between a USB serial port and the Electron, and can also
// program the flash.
#pragma once

#include <cstdint>
#include <deque>
#include <vector>

class Microcontroller {
public:
    // The other end of the serial port.  Nothing is exchanged with the Electron unless
    // connected is set.
    bool connected = false;
    std::deque<uint8_t> to_electron, from_electron;
    static constexpr size_t kBufferSize = 256;

    // Queue an SPI transaction, e.g. {2, 0x9f, 0, 0, 0} for the flash's ID.  Use
    // ElectronSim::mcu_transfer() to run it as well.
    void start(std::vector<uint8_t> tx) { queued_.push_back(std::move(tx)); }
    bool idle() const { return queued_.empty() && !running_; }
    const std::vector<uint8_t> &reply() const { return rx_; } // to the last one that finished

    // Does the FPGA need to see every 96MHz clock?
    bool active() const { return running_; }
    // Call after every 96MHz clock edge.  Returns whether any pins changed.
    bool clock(bool miso) {
        if (!running_ && queued_.empty() && !connected) return false;
        return run(miso);
    }
    bool ss() const { return ss_; }
    bool sck() const { return sck_; }
    bool mosi() const { return mosi_; }

private:
    enum { kClocksPerBit = 12, kGap = 960 }; // between looks at the serial port: 10us
    bool run(bool miso);
    void received(size_t index);

    std::deque<std::vector<uint8_t>> queued_;
    std::vector<uint8_t> tx_, rx_, partial_;
    bool running_ = false, serial_ = false, stopping_ = false;
    int wait_ = 0, phase_ = 0, bit_ = 0;
    uint8_t shift_ = 0;
    bool ss_ = true, sck_ = false, mosi_ = false;
};
