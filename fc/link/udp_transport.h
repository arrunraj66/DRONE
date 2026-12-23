// udp_transport.h: MAVLink over UDP on this computer (or across a network). Linux / macOS.
// Convention used by every MAVLink ground station: the ground station LISTENS on port 14550, the vehicle sends to it.
// So: the vehicle listens on 14540 and sends to 127.0.0.1:14550; our own ground station does the opposite.
#pragma once
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstdio>
#include <cstring>
#include <string>
#include "transport.h"

class UdpTransport : public Transport {
public:
    // listen_port: where we receive. peer_host:peer_port: where we send. Opens nothing that can block.
    // exclusive: no other program may listen on listen_port (the simulator asks for this, so a second one cannot start by mistake)
    UdpTransport(int listen_port, const std::string& peer_host, int peer_port, bool exclusive = false) {
        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0) { std::perror("udp socket");  return; }
        int on = 1;  if (!exclusive) ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
        ::fcntl(fd_, F_SETFL, ::fcntl(fd_, F_GETFL, 0) | O_NONBLOCK);
        sockaddr_in me{};  me.sin_family = AF_INET;  me.sin_addr.s_addr = htonl(INADDR_ANY);  me.sin_port = htons((uint16_t)listen_port);
        if (::bind(fd_, (sockaddr*)&me, sizeof me) < 0) { std::perror("udp bind");  ::close(fd_);  fd_ = -1;  return; }
        peer_.sin_family = AF_INET;  peer_.sin_port = htons((uint16_t)peer_port);
        ::inet_pton(AF_INET, peer_host.c_str(), &peer_.sin_addr);
    }
    ~UdpTransport() override { if (fd_ >= 0) ::close(fd_); }
    UdpTransport(const UdpTransport&) = delete;  UdpTransport& operator=(const UdpTransport&) = delete;
    bool ok() const { return fd_ >= 0; }

    void send(const uint8_t* d, size_t n) override {
        if (fd_ >= 0) (void)::sendto(fd_, d, n, 0, (const sockaddr*)&peer_, sizeof peer_);     // a lost datagram is fine
    }
    size_t recv(uint8_t* b, size_t cap) override {
        if (fd_ < 0) return 0;
        const ssize_t k = ::recv(fd_, b, cap, 0);
        return k > 0 ? (size_t)k : 0;
    }
private:
    int fd_ = -1;
    sockaddr_in peer_{};
};
