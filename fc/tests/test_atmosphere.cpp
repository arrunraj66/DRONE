#include <cmath>
#include <cstdio>
#include "check.h"
#include "atmosphere.h"

static bool within(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
    std::puts("air pressure and height");
    using namespace atmosphere;
    std::printf("        (pressure at 0, 500, 1000, 2000 m: %.1f %.1f %.1f %.1f Pa)\n",
                pressure_at(0), pressure_at(500), pressure_at(1000), pressure_at(2000));
    CHECK(within(pressure_at(0), 101325.0, 1e-9), "at sea level the pressure is 101325 Pa");
    // Standard-atmosphere table values (rounded to 1 Pa; quoted from memory, so treat them as a sanity check)
    CHECK(within(pressure_at(500),  95461.0, 2.0), "at 500 m: about 95461 Pa");
    CHECK(within(pressure_at(1000), 89875.0, 2.0), "at 1000 m: about 89875 Pa");
    CHECK(within(pressure_at(2000), 79495.0, 2.0), "at 2000 m: about 79495 Pa");
    { // near the ground the pressure falls about 12 Pa for every metre of climb (air density 1.225 kg/m3 times g)
        double slope = pressure_at(0) - pressure_at(1.0);
        std::printf("        (near the ground: %.3f Pa per metre; 1 Pa is %.1f cm)\n", slope, 100.0 / slope);
        CHECK(within(slope, 1.225 * 9.80665, 0.2), "near the ground: about 12 Pa lost per metre of climb");
    }
    { // pressure -> height is the exact opposite
        double worst = 0;
        for (double h = -100; h <= 3000; h += 25) worst = std::fmax(worst, std::fabs(height_from_pressure(pressure_at(h)) - h));
        std::printf("        (round trip, biggest error over -100..3000 m: %.2e m)\n", worst);
        CHECK(worst < 1e-6, "height -> pressure -> height returns the same height (error below 1 micrometre)");
    }
    { // a different weather day: use the pressure on the ground as the reference, and a 10 m climb reads 10 m
        double p_ground = 99800.0;
        double p_up = pressure_at(10.0, p_ground);
        CHECK(within(height_from_pressure(p_up, p_ground), 10.0, 1e-9), "with the ground pressure as reference, a 10 m climb reads 10 m");
        CHECK(p_up < p_ground, "higher means lower pressure");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
