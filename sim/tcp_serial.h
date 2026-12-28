// Connects the board's serial port to a TCP socket, on this computer only.
#pragma once

#include "microcontroller.h"

class TcpSerial {
public:
    TcpSerial() = default;
    TcpSerial(const TcpSerial &) = delete;
    ~TcpSerial();

    int listen(int port); // 0 for any that's free; returns which
    // Exchange data, without waiting for any.  Call this regularly.
    void poll(Microcontroller &mcu);

private:
    void disconnect(Microcontroller &mcu);
    int listener_ = -1, client_ = -1;
};
