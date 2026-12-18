// tcp_server_transport.h: MAVLink over a TCP server (piece 58). Linux / macOS.
// This is how ArduPilot's own simulator talks to Mission Planner: the drone LISTENS on a TCP port (5760) and the
// ground station connects to it. One ground station at a time; if another one connects, the old one is dropped.
// To the rest of the code it is the same Transport as UDP and serial. It never blocks.
#pragma once
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <deque>
#include "transport.h"

class TcpServerTransport : public Transport {
public:
    explicit TcpServerTransport(int port) : port_(port) {
        lfd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (lfd_ < 0) { std::perror("tcp socket");  return; }
        int on = 1;  ::setsockopt(lfd_, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
        ::fcntl(lfd_, F_SETFL, ::fcntl(lfd_, F_GETFL, 0) | O_NONBLOCK);
        sockaddr_in me{};  me.sin_family = AF_INET;  me.sin_addr.s_addr = htonl(INADDR_ANY);  me.sin_port = htons((uint16_t)port);
        if (::bind(lfd_, (sockaddr*)&me, sizeof me) < 0 || ::listen(lfd_, 1) < 0) {
            std::perror("tcp bind/listen");  ::close(lfd_);  lfd_ = -1;  return;
        }
    }
    ~TcpServerTransport() override { drop_client();  if (lfd_ >= 0) ::close(lfd_); }
    TcpServerTransport(const TcpServerTransport&) = delete;  TcpServerTransport& operator=(const TcpServerTransport&) = delete;
    bool ok() const { return lfd_ >= 0; }
    bool connected() const { return cfd_ >= 0; }
    int port() const { return port_; }
    size_t dropped() const { return dropped_; }            // bytes thrown away: nobody connected, or the client was too slow

    void send(const uint8_t* d, size_t n) override {
        accept_new();
        if (cfd_ < 0) { dropped_ += n;  return; }          // nobody listening: the message is just lost
        if (tx_.size() + n > TX_CAP) { dropped_ += n;  return; }     // whole messages only, so no half message is ever sent
        tx_.insert(tx_.end(), d, d + n);
        flush();
    }
    size_t recv(uint8_t* b, size_t cap) override {
        accept_new();
        flush();
        if (cfd_ < 0) return 0;
        const ssize_t k = ::recv(cfd_, b, cap, 0);
        if (k > 0) return (size_t)k;
        if (k == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) drop_client();     // closed or broken
        return 0;
    }
private:
    static constexpr size_t TX_CAP = 16384;
    void accept_new() {
        if (lfd_ < 0) return;
        const int fd = ::accept(lfd_, nullptr, nullptr);
        if (fd < 0) return;
        drop_client();                                     // a new ground station replaces the old one
        int on = 1;  ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on);
        ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
        cfd_ = fd;
    }
    void flush() {
        while (cfd_ >= 0 && !tx_.empty()) {
            uint8_t chunk[1024];  size_t m = 0;
            while (m < sizeof chunk && m < tx_.size()) { chunk[m] = tx_[m];  ++m; }
            const ssize_t k = ::send(cfd_, chunk, m, MSG_NOSIGNAL);
            if (k > 0) { tx_.erase(tx_.begin(), tx_.begin() + k);  continue; }
            if (k < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) return;        // full: try again later
            drop_client();
        }
    }
    void drop_client() { if (cfd_ >= 0) ::close(cfd_);  cfd_ = -1;  tx_.clear(); }
    int lfd_ = -1, cfd_ = -1, port_ = 0;
    std::deque<uint8_t> tx_;
    size_t dropped_ = 0;
};
