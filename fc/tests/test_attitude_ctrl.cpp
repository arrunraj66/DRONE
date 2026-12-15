#include "check.h"
#include "attitude_ctrl.h"

static bool near(double a, double b, double tol = 1e-12) { return std::fabs(a - b) < tol; }
static bool near3(Vec3 v, double x, double y, double z, double tol = 1e-12) { return near(v.x, x, tol) && near(v.y, y, tol) && near(v.z, z, tol); }

int main() {
    std::puts("attitude loop");
    AttitudeController ac;
    const Quat level;

    { // 1) pointing the right way: no turning wanted
        Quat q = from_euler(0.2, -0.1, 0.5);
        CHECK(near3(ac.update(q, q), 0, 0, 0), "already at the target: wanted turning rate is zero");
    }
    { // 2) small errors: rate = gain x error, each axis with its own gain
        CHECK(near3(ac.update(level, from_euler(0.1, 0, 0)), 0.5, 0, 0, 1e-9), "0.1 rad short on roll: wants 0.5 rad/s of roll");
        CHECK(near3(ac.update(level, from_euler(0, 0.1, 0)), 0, 0.5, 0, 1e-9), "0.1 rad short on pitch: wants 0.5 rad/s of pitch");
        CHECK(near3(ac.update(level, from_euler(0, 0, 0.1)), 0, 0, 0.2, 1e-9), "0.1 rad short on yaw: wants 0.2 rad/s of yaw (gentler)");
    }
    { // 3) the sign: drone tilted right, target level: turn back left
        CHECK(near3(ac.update(from_euler(0.1, 0, 0), level), -0.5, 0, 0, 1e-9), "drone rolled right 0.1, target level: wants -0.5 rad/s");
    }
    { // 4) big errors are limited
        Vec3 r = ac.update(level, from_euler(1.0, 0, 0));
        CHECK(near3(r, 3.5, 0, 0, 1e-9), "1.0 rad of roll error: limited to 3.5 rad/s");
        Vec3 y = ac.update(level, from_euler(0, 0, -2.0));
        CHECK(near3(y, 0, 0, -1.5, 1e-9), "-2.0 rad of yaw error: limited to -1.5 rad/s (sign kept)");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
