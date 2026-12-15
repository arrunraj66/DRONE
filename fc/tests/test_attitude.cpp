#include "check.h"
#include "attitude.h"

static bool near(double a, double b, double tol = 1e-12) { return std::fabs(a - b) < tol; }
static bool near3(Vec3 v, double x, double y, double z, double tol = 1e-12) { return near(v.x, x, tol) && near(v.y, y, tol) && near(v.z, z, tol); }

int main() {
    std::puts("attitude error");
    const Quat level;                                        // no rotation

    { // 1) already there: no error
        Quat q = from_euler(0.3, -0.2, 1.0);
        CHECK(near3(attitude_error(q, q), 0, 0, 0), "same attitude: error is zero");
    }
    { // 2) one axis at a time: size and sign
        CHECK(near3(attitude_error(level, from_euler(0.1, 0, 0)), 0.1, 0, 0), "target rolled right 0.1 rad: error is +0.1 on roll");
        CHECK(near3(attitude_error(level, from_euler(0, 0.1, 0)), 0, 0.1, 0), "target nose up 0.1 rad: error is +0.1 on pitch");
        CHECK(near3(attitude_error(level, from_euler(0, 0, 0.1)), 0, 0, 0.1), "target nose right 0.1 rad: error is +0.1 on yaw");
    }
    { // 3) the other way round: the drone is tilted, the target is level
        CHECK(near3(attitude_error(from_euler(0.1, 0, 0), level), -0.1, 0, 0), "drone rolled right 0.1, target level: error is -0.1 (roll back)");
    }
    { // 4) the error is in the drone's own axes, whatever way the drone is facing
        Quat q = from_euler(0.2, -0.3, 1.0);                 // some attitude, yawed about 57 degrees
        Quat target = q * from_euler(0.1, 0, 0);             // 0.1 rad of roll about the drone's own forward axis
        CHECK(near3(attitude_error(q, target), 0.1, 0, 0, 1e-9), "extra roll about the drone's own forward axis shows as pure roll, even when yawed");
    }
    { // 5) the short way round: -q is the same rotation, and big angles stay under 180 degrees
        Quat q = from_euler(0.4, 0.1, -0.2);
        Quat neg{-q.w, -q.x, -q.y, -q.z};
        CHECK(near3(attitude_error(level, neg), attitude_error(level, q).x, attitude_error(level, q).y, attitude_error(level, q).z, 1e-12),
              "q and -q give the same error (same rotation)");
        CHECK(near3(attitude_error(level, from_euler(3.0, 0, 0)), 3.0, 0, 0, 1e-9), "target 3.0 rad of roll: error is 3.0");
        CHECK(near3(attitude_error(level, from_euler(3.3, 0, 0)), 3.3 - 2 * 3.14159265358979323846, 0, 0, 1e-9), "target 3.3 rad of roll: turn the other way (-2.98 rad)");
    }
    { // 6) the length of the error is the angle between the two attitudes
        Quat t = from_euler(0.3, 0.2, 0.1);
        double angle = 2.0 * std::acos(t.w);
        CHECK(near(norm(attitude_error(level, t)), angle, 1e-9), "length of the error equals the angle of the turn");
    }
    { // 7) tiny turns stay finite
        Vec3 e = attitude_error(level, from_euler(1e-10, 0, 0));
        CHECK(std::isfinite(e.x) && near(e.x, 1e-10, 1e-15), "a tiny turn gives a tiny, finite error");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
