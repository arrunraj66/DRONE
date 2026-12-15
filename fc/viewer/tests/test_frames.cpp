#include "check.h"
#include "frames.h"
int main() {
    std::puts("frame conversion");
    GlPoint n = ned_to_gl({1, 0, 0}), e = ned_to_gl({0, 1, 0}), d = ned_to_gl({0, 0, 1});
    CHECK(n.x == 0 && n.y == 0 && n.z == -1, "1 m north is into the screen (viewer z = -1)");
    CHECK(e.x == 1 && e.y == 0 && e.z == 0,  "1 m east is to the right (viewer x = +1)");
    CHECK(d.x == 0 && d.y == -1 && d.z == 0, "1 m down is down (viewer y = -1)");
    GlPoint hover = ned_to_gl({0, 0, -1.5});
    CHECK(hover.y == 1.5f, "NED z = -1.5 (1.5 m above ground) is viewer height +1.5");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
