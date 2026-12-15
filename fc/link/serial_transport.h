// serial_transport.h: MAVLink over a serial port (piece 44). Linux / macOS.
// A USB-serial adapter, a telemetry radio, or on the real board a UART: to the rest of the code it is the same
// Transport as UDP. It never blocks: bytes that do not fit into the port at once wait in a small queue.
#pragma once
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include "transport.h"

class SerialTransport : public Transport {
public:
    // path: e.g. /dev/ttyUSB0. baud: 9600 ... 921600. 8 data bits, no parity, 1 stop bit, no flow control.
    SerialTransport(const std::string& path, int baud) {
        const speed_t sp = speed_for(baud);
        if (sp == 0) { std::fprintf(stderr, "serial: baud rate %d is not supported (use 9600 ... 921600)\n", baud);  return; }
        fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) { std::fprintf(stderr, "serial: cannot open %s: %s\n", path.c_str(), std::strerror(errno));  return; }
        termios t{};
        if (::tcgetattr(fd_, &t) < 0) { std::fprintf(stderr, "serial: %s is not a serial port\n", path.c_str());  ::close(fd_);  fd_ = -1;  return; }
        ::cfmakeraw(&t);                                   // bytes as they are: no echo, no line editing, no 0x0A changes
        t.c_cflag |= CLOCAL | CREAD;                       // no modem lines, receiver on
        t.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
        t.c_cc[VMIN] = 0;  t.c_cc[VTIME] = 0;              // a read returns at once, with whatever is there
        ::cfsetispeed(&t, sp);  ::cfsetospeed(&t, sp);
        if (::tcsetattr(fd_, TCSANOW, &t) < 0) { std::perror("serial: tcsetattr");  ::close(fd_);  fd_ = -1;  return; }
        ::tcflush(fd_, TCIOFLUSH);
    }
    // Take over a file that is already open (the tests use one end of a pretend serial port this way).
    explicit SerialTransport(int fd) : fd_(fd) { if (fd_ >= 0) ::fcntl(fd_, F_SETFL, ::fcntl(fd_, F_GETFL, 0) | O_NONBLOCK); }
    ~SerialTransport() override { if (fd_ >= 0) ::close(fd_); }
    SerialTransport(const SerialTransport&) = delete;  SerialTransport& operator=(const SerialTransport&) = delete;
    bool ok() const { return fd_ >= 0; }
    size_t waiting() const { return tx_.size(); }          // bytes not yet accepted by the port
    size_t dropped() const { return dropped_; }            // bytes thrown away because the port could not keep up

    void send(const uint8_t* d, size_t n) override {
        if (fd_ < 0) return;
        if (tx_.size() + n > MAX_QUEUE) { dropped_ += n;  return; }          // the line is too slow: a lost message is just lost
        tx_.insert(tx_.end(), d, d + n);
        flush();
    }
    size_t recv(uint8_t* b, size_t cap) override {
        if (fd_ < 0) return 0;
        flush();
        const ssize_t k = ::read(fd_, b, cap);
        return k > 0 ? (size_t)k : 0;
    }
    static int parse_baud(const std::string& s, int fallback = 57600) { const int b = std::atoi(s.c_str());  return b > 0 ? b : fallback; }

private:
    static constexpr size_t MAX_QUEUE = 4096;
    void flush() {
        uint8_t chunk[256];
        while (!tx_.empty()) {
            size_t n = 0;  while (n < sizeof chunk && n < tx_.size()) { chunk[n] = tx_[n];  ++n; }
            const ssize_t k = ::write(fd_, chunk, n);
            if (k <= 0) break;                                               // full (or gone): try again at the next call
            tx_.erase(tx_.begin(), tx_.begin() + k);
            if ((size_t)k < n) break;
        }
    }
    static speed_t speed_for(int baud) {
        switch (baud) {
            case 9600: return B9600;     case 19200: return B19200;   case 38400: return B38400;   case 57600: return B57600;
            case 115200: return B115200; case 230400: return B230400; case 460800: return B460800; case 921600: return B921600;
        }
        return 0;
    }
    int fd_ = -1;
    std::deque<uint8_t> tx_;
    size_t dropped_ = 0;
};
