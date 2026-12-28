// hitl_fake_board: a pretend board on a pretend serial port, to try HITL with no hardware.
#include <fcntl.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>
#include <cstdio>
#include "hitl_app.h"

int main() {
    const int fd = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (fd < 0 || ::grantpt(fd) || ::unlockpt(fd)) { std::perror("pty");  return 1; }
    const char* name = ::ptsname(fd);
    const int keep = ::open(name, O_RDWR | O_NOCTTY);      // held open so the port survives a disconnect
    termios t{};  ::tcgetattr(keep, &t);  ::cfmakeraw(&t);  ::tcsetattr(keep, TCSANOW, &t);
    std::printf("fake board on %s  (Ctrl+C to stop)\n", name);  std::fflush(stdout);
    static HitlApp app;
    uint8_t in[256], out[HitlApp::OUT_MAX];
    for (;;) {
        const ssize_t n = ::read(fd, in, sizeof in);
        if (n <= 0) { ::usleep(1000);  continue; }
        for (ssize_t i = 0; i < n; ++i) {
            const size_t len = app.feed(in[i], out);
            if (len && ::write(fd, out, len) != (ssize_t)len) std::perror("write");
        }
    }
}
