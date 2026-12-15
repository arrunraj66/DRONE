#include <random>
#include "check.h"
#include "quat.h"

int main() {
    std::puts("math library");
    std::mt19937 rng(1);
    std::uniform_real_distribution<double> r(-1, 1);

    // 1) rotating then un-rotating must give the vector back
    double worst = 0;
    for (int i = 0; i < 1000; ++i) {
        Quat q = normalized({r(rng), r(rng), r(rng), r(rng)});
        Vec3 v{r(rng)*10, r(rng)*10, r(rng)*10};
        worst = std::fmax(worst, norm(rotate_inverse(q, rotate(q, v)) - v));
    }
    CHECK(worst < 1e-9, "rotate then inverse-rotate returns the same vector (1000 random cases, error < 1e-9)");

    // 2) q * conj(q) = "no rotation"
    Quat q = normalized({0.3, -0.5, 0.7, 0.1}), id = q * conj(q);
    CHECK(std::fabs(id.w - 1) < 1e-12 && std::fabs(id.x) < 1e-12 && std::fabs(id.y) < 1e-12 && std::fabs(id.z) < 1e-12,
          "q times its opposite is the identity");

    // 3) yaw 90 deg turns the nose (x forward = north) to point east (y)
    Vec3 nose = rotate(from_euler(0, 0, M_PI/2), {1, 0, 0});
    CHECK(norm(nose - Vec3{0, 1, 0}) < 1e-12, "yaw +90 deg: nose points east");

    // 4) pitch up 90 deg: nose points UP = -z in NED
    nose = rotate(from_euler(0, M_PI/2, 0), {1, 0, 0});
    CHECK(norm(nose - Vec3{0, 0, -1}) < 1e-12, "pitch +90 deg: nose points up (-z)");

    // 5) roll right 90 deg: body right (y) points DOWN (+z)
    Vec3 right = rotate(from_euler(M_PI/2, 0, 0), {0, 1, 0});
    CHECK(norm(right - Vec3{0, 0, 1}) < 1e-12, "roll +90 deg: right wing points down (+z)");

    // 6) euler -> quaternion -> euler round trip
    Euler e = to_euler(from_euler(0.3, -0.4, 2.0));
    CHECK(std::fabs(e.roll - 0.3) < 1e-12 && std::fabs(e.pitch + 0.4) < 1e-12 && std::fabs(e.yaw - 2.0) < 1e-12,
          "euler round trip (0.3, -0.4, 2.0)");

    // 7) a level, resting accelerometer: gravity pushes up on it, reads (0, 0, -9.81) in FRD
    Vec3 f = rotate_inverse(Quat{}, Vec3{0, 0, -9.80665});
    CHECK(norm(f - Vec3{0, 0, -9.80665}) < 1e-12, "level and still: accelerometer z = -9.81");

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
