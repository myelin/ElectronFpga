// Cassette recorder: plays a UEF file as the square wave seen by the ULA.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

class ElectronSim;

class UefTape {
public:
    void load(const std::string &path); // plain or gzipped UEF
    void rewind() { pos_ = 0; phase_ = 0; }
    bool finished() const { return pos_ >= pulses_.size(); }
    // Fraction of the tape played, 0 to 1
    double position() const { return pulses_.empty() ? 1 : double(pos_) / pulses_.size(); }

    // Call once per 16MHz clock; the tape only moves while the motor is on.
    void tick(ElectronSim &e);

private:
    enum { kGap = 0x80000000u };
    void add_bit(bool one);
    void add_byte(unsigned value, int bits, char parity, int stop_bits);
    void add_tone(unsigned cycles);
    void add_gap(double seconds);

    // Each entry is the length in clocks of a half cycle.  Gaps
    // are silent for their whole length.
    std::vector<uint32_t> pulses_;
    size_t pos_ = 0;
    uint32_t phase_ = 0;
    bool level_ = false;
    double carry_ = 0;
    double baud_ = 1200;
};
