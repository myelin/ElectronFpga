#include "microcontroller.h"

bool Microcontroller::run(bool miso) {
    if (wait_) {
        wait_--;
        return false;
    }
    if (!running_) {
        serial_ = queued_.empty();
        if (serial_) { // look at the serial port, as loop_serial_forwarder() does
            tx_ = {7, uint8_t(!to_electron.empty() << 1 | (from_electron.size() < kBufferSize)), 0};
        } else {
            tx_ = std::move(queued_.front());
            queued_.pop_front();
        }
        partial_.clear();
        running_ = true;
        stopping_ = tx_.empty();
        phase_ = bit_ = 0;
        wait_ = kClocksPerBit;
        ss_ = false;
        return true;
    }
    if (stopping_) {
        ss_ = true;
        running_ = false;
        wait_ = kGap;
        if (!serial_) rx_ = partial_;
        return true;
    }
    // Both ends sample on the rising edge, half way through a bit.
    if (phase_ == 0) {
        sck_ = false;
        mosi_ = tx_[partial_.size()] << bit_ & 0x80;
    } else if (phase_ == kClocksPerBit / 2) {
        sck_ = true;
        shift_ = shift_ << 1 | miso;
        if (++bit_ == 8) {
            bit_ = 0;
            partial_.push_back(shift_);
            if (serial_) received(partial_.size() - 1);
        }
    }
    if (++phase_ == kClocksPerBit) {
        phase_ = 0;
        if (bit_ == 0 && partial_.size() == tx_.size()) {
            sck_ = false;
            stopping_ = true;
            wait_ = kClocksPerBit;
        }
    }
    return true;
}

void Microcontroller::received(size_t index) {
    const bool have_byte = tx_[1] & 2, have_space = tx_[1] & 1;
    // The queue could have been emptied since then, by a disconnection.
    if (index == 1 && have_byte && (partial_[1] & 1) && !to_electron.empty()) {
        tx_[2] = to_electron.front();
        to_electron.pop_front();
    } else if (index == 2 && have_space && (partial_[1] & 2)) {
        from_electron.push_back(partial_[2]);
    }
}
