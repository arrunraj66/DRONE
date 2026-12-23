// test_arm_lab: the arm formulas against numbers worked out by hand.
#include <cmath>
#include <cstdio>
#include "../libs/arm_lab.h"
#include "check.h"

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
    std::printf("-- round tube 16 x 1 mm, carbon laminate, 0.25 m, 10 N, motor 80 g\n");
    lab::Arm a;                                       // 16 mm, 1 mm wall, 0.25 m
    const lab::Material c{1600, 70, 1035};
    const lab::Result r = lab::arm(a, c, 10, 80);
    CHECK(near(r.area_mm2, 47.12, 0.01) && near(r.I_mm4, 1331.25, 0.1), "area 47.12 mm2 and I 1331 mm4");
    CHECK(near(r.mass_g, 18.85, 0.01), "one arm weighs 18.85 g");
    CHECK(near(r.bend_mm, 0.559, 0.002) && near(r.stress_mpa, 15.02, 0.02) && near(r.safety, 68.9, 0.2), "bends 0.56 mm, 15 MPa, safety 69");
    CHECK(near(r.natural_hz, 73.4, 0.3), "shakes by itself at about 73 Hz");
    std::printf("-- shapes and materials\n");
    lab::Arm sq = a;  sq.shape = lab::SQUARE;
    CHECK(near(lab::arm(sq, c, 10, 80).area_mm2, 60, 1e-9) && lab::arm(sq, c, 10, 80).bend_mm < r.bend_mm, "a square tube of the same side is heavier and stiffer");
    lab::Arm pl = a;  pl.shape = lab::PLATE;  pl.outer_mm = 16;  pl.wall_mm = 3;
    CHECK(near(lab::arm(pl, c, 10, 80).I_mm4, 36, 1e-9) && lab::arm(pl, c, 10, 80).bend_mm > 30 * r.bend_mm, "a 3 mm plate bends more than 30 times as much");
    const lab::Result al = lab::arm(a, {2700, 68.9, 276}, 10, 80);
    CHECK(al.mass_g > 1.6 * r.mass_g && al.safety < r.safety, "aluminium: heavier, and less safety margin");
    const lab::Result unknown = lab::arm(a, {1170, -1, 52.3}, 10, 80);
    CHECK(unknown.bend_mm < 0 && unknown.natural_hz < 0 && unknown.safety > 0, "unknown stiffness stays unknown; strength is still checked");
    std::printf("-- frame mass and shaking\n");
    CHECK(near(lab::frame_mass_g(a, c, 2, 100), 4 * 18.85 + 196 + 100, 0.5), "frame: 4 arms + 2 plates of 2 mm (196 g) + 100 g of the rest");
    CHECK(lab::frame_mass_g(a, {-1, 70, 1035}, 2, 100) < 0, "no density: no frame mass");
    CHECK(lab::shake(73, 70, 2) == lab::AT_HOVER && lab::shake(140, 70, 2) == lab::AT_HOVER, "motor speed or twice it close to the arm: shaking at hover");
    CHECK(lab::shake(300, 70, 2) == lab::FINE && lab::shake(30, 70, 2) == lab::BELOW_HOVER && lab::shake(-1, 70, 2) == lab::UNKNOWN, "stiff arm fine, floppy arm passed on the way up, unknown");
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
