#include "tcp_serial.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0 // macOS has a socket option instead
#endif

TcpSerial::~TcpSerial() {
    if (client_ >= 0) close(client_);
    if (listener_ >= 0) close(listener_);
}

int TcpSerial::listen(int port) {
    if (listener_ >= 0) close(listener_);
    listener_ = socket(AF_INET, SOCK_STREAM, 0);
    const int on = 1;
    setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = htons(port);
    socklen_t n = sizeof a;
    if (listener_ < 0 || port < 0 || port > 65535 ||
        bind(listener_, reinterpret_cast<sockaddr *>(&a), n) || ::listen(listener_, 1) ||
        getsockname(listener_, reinterpret_cast<sockaddr *>(&a), &n))
        throw std::runtime_error("serial port: can't listen on port " + std::to_string(port) +
                                 ": " + strerror(errno));
    fcntl(listener_, F_SETFL, O_NONBLOCK);
    return ntohs(a.sin_port);
}

void TcpSerial::disconnect(Microcontroller &mcu) {
    close(client_);
    client_ = -1;
    mcu.connected = false;
    mcu.to_electron.clear();
    mcu.from_electron.clear();
}

void TcpSerial::poll(Microcontroller &mcu) {
    if (client_ < 0) {
        if (listener_ < 0 || (client_ = accept(listener_, nullptr, nullptr)) < 0) return;
        const int on = 1;
        fcntl(client_, F_SETFL, O_NONBLOCK);
        setsockopt(client_, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on);
#ifdef SO_NOSIGPIPE
        setsockopt(client_, SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof on);
#endif
        mcu.connected = true;
    }
    const auto failed = [] { return errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR; };
    uint8_t buf[Microcontroller::kBufferSize];
    if (mcu.to_electron.size() < sizeof buf) {
        const ssize_t n = recv(client_, buf, sizeof buf - mcu.to_electron.size(), 0);
        // If the other end has closed, let the Electron have the rest of what it sent.
        if (n > 0) mcu.to_electron.insert(mcu.to_electron.end(), buf, buf + n);
        else if (n < 0 ? failed() : mcu.to_electron.empty()) return disconnect(mcu);
    }
    size_t n = 0;
    for (; n < mcu.from_electron.size() && n < sizeof buf; n++) buf[n] = mcu.from_electron[n];
    if (!n) return;
    const ssize_t sent = send(client_, buf, n, MSG_NOSIGNAL);
    if (sent > 0) mcu.from_electron.erase(mcu.from_electron.begin(), mcu.from_electron.begin() + sent);
    else if (sent < 0 && failed()) disconnect(mcu);
}
