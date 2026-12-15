#include "check.h"
#include "rate.h"

static bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

int main() {
    std::puts("rate controller");
    { // 1) no gap, no push
        RateController rc;
        Vec3 out = rc.update({0.5, -0.5, 0.2}, {0.5, -0.5, 0.2}, 0.0025);
        CHECK(near(out.x, 0) && near(out.y, 0) && near(out.z, 0), "turning exactly as wanted: no push");
    }
    { // 2) P part: size and direction, each axis with its own gain
        RateController rc;
        Vec3 out = rc.update({1, 1, 1}, {0, 0, 0}, 0.0);     // dt = 0, so there is no I part yet
        CHECK(near(out.x, 0.03) && near(out.y, 0.03) && near(out.z, 0.20), "1 rad/s short: push = gain (roll 0.03, pitch 0.03, yaw 0.20)");
        Vec3 neg = rc.update({-1, 0, 0}, {0, 0, 0}, 0.0);
        CHECK(near(neg.x, -0.03), "turning too fast the other way: the push flips sign");
    }
    { // 3) I part grows while the gap lasts
        RateController rc;
        rc.update({1, 0, 0}, {0, 0, 0}, 0.0);
        Vec3 out = rc.update({1, 0, 0}, {0, 0, 0}, 1.0);     // the gap lasted 1 s
        CHECK(near(out.x, 0.03 + 0.06), "I part grows while the gap lasts (0.06 after 1 s)");
    }
    { // 4) I part is capped
        RateController rc;
        for (int i = 0; i < 100; ++i) rc.update({1, 0, 0}, {0, 0, 0}, 1.0);
        CHECK(near(rc.integrator().x, 0.10), "I part is capped at i_limit (0.10)");
    }
    { // 5) reset forgets the I part
        RateController rc;
        rc.update({1, 1, 1}, {0, 0, 0}, 1.0);
        rc.reset();
        CHECK(rc.integrator().x == 0 && rc.integrator().y == 0 && rc.integrator().z == 0, "reset clears the I part");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
