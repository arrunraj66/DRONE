// test_tcp: MAVLink over a TCP server, the way Mission Planner reaches ArduPilot's simulator (piece 58).
// The "ground station" here is a plain client socket on this computer. No flight code is needed: only the pipe is tested.
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstring>
#include "check.h"
#include "tcp_server_transport.h"

static int connect_to(int port) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{};  a.sin_family = AF_INET;  a.sin_port = htons((uint16_t)port);  ::inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
    if (::connect(fd, (sockaddr*)&a, sizeof a) < 0) { ::close(fd);  return -1; }
    return fd;
}
static size_t read_some(int fd, uint8_t* b, size_t cap) {
    usleep(20000);
    const ssize_t k = ::recv(fd, b, cap, MSG_DONTWAIT);
    return k > 0 ? (size_t)k : 0;
}

int main() {
    std::puts("MAVLink over a TCP server");
    const int port = 45760;
    TcpServerTransport srv(port);
    CHECK(srv.ok(), "the server opens its port");
    TcpServerTransport twice(port);
    CHECK(!twice.ok(), "a second server on the same port is refused");

    uint8_t msg[8] = {0xFD, 0x0A, 0x0D, 0x03, 0x1A, 0xFF, 0x00, 0x7F}, got[64] = {};
    srv.send(msg, 8);
    CHECK(!srv.connected() && srv.dropped() == 8, "nobody connected: the message is dropped, nothing blocks");
    CHECK(srv.recv(got, sizeof got) == 0, "nobody connected: nothing to receive");

    int c = connect_to(port);
    CHECK(c >= 0, "a ground station connects");
    usleep(20000);
    srv.recv(got, sizeof got);
    CHECK(srv.connected(), "the server notices the connection");
    srv.send(msg, 8);
    size_t n = read_some(c, got, sizeof got);
    CHECK(n == 8 && std::memcmp(got, msg, 8) == 0, "drone to ground: 8 awkward bytes arrive unchanged");
    ::send(c, msg, 8, 0);
    usleep(20000);
    n = srv.recv(got, sizeof got);
    CHECK(n == 8 && std::memcmp(got, msg, 8) == 0, "ground to drone: the same");

    ::close(c);
    usleep(20000);
    srv.recv(got, sizeof got);
    CHECK(!srv.connected(), "the ground station leaves: the server notices");
    const size_t before = srv.dropped();
    srv.send(msg, 8);
    CHECK(srv.dropped() == before + 8, "after it left, messages are dropped again");

    int c2 = connect_to(port);
    usleep(20000);
    srv.recv(got, sizeof got);
    srv.send(msg, 8);
    n = read_some(c2, got, sizeof got);
    CHECK(n == 8, "it can connect again (Mission Planner: Disconnect, Connect)");

    int c3 = connect_to(port);
    usleep(20000);
    srv.recv(got, sizeof got);
    srv.send(msg, 8);
    n = read_some(c3, got, sizeof got);
    CHECK(n == 8, "a newer ground station takes over");
    CHECK(read_some(c2, got, sizeof got) == 0, "the older one gets nothing any more");
    ::close(c2);  ::close(c3);

    // a ground station that never reads must not stall the drone
    int slow = connect_to(port);
    usleep(20000);
    srv.recv(got, sizeof got);
    uint8_t big[256] = {};
    for (int i = 0; i < 4000; ++i) srv.send(big, sizeof big);        // about 1 MB, far more than the pipe holds
    CHECK(srv.dropped() > 0, "a ground station that does not read: the drone drops messages and keeps running");
    ::close(slow);

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
