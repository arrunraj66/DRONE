#include <cmath>
#include <cstdio>
#include "check.h"
#include "quadsim.h"

static bool near(double a, double b, double rel) { return std::fabs(a - b) <= rel * std::fabs(b); }

// Copies the real vehicle file, then appends one line that overrides a value (the last line of a key wins).
static bool refused_with(const char* extra_line) {
    FILE* in = std::fopen(VEHICLE_CFG_PATH, "r");  FILE* out = std::fopen("/tmp/test_vehicle_cfg_tmp.cfg", "w");
    int ch;  while ((ch = std::fgetc(in)) != EOF) std::fputc(ch, out);
    std::fputs("\n", out);  std::fputs(extra_line, out);  std::fputs("\n", out);
    std::fclose(in);  std::fclose(out);
    try { QuadParams::from_vehicle_cfg(Cfg("/tmp/test_vehicle_cfg_tmp.cfg")); } catch (const std::exception&) { return true; }
    return false;
}

int main() {
    std::puts("vehicle config drives the simulator");
    QuadParams a = QuadParams::from_vehicle_cfg(Cfg(VEHICLE_CFG_PATH));    // typed by hand
    QuadParams b = QuadParams::from_cfg(Cfg(DERIVED_CFG_PATH));           // calculator
    CHECK(near(a.mass, b.mass, 1e-9) && near(a.inertia.x, b.inertia.x, 1e-4) && near(a.inertia.z, b.inertia.z, 1e-4), "mass and inertia match the calculator");
    bool pos_ok = true, spin_ok = true;
    for (int i = 0; i < 4; ++i) { pos_ok &= near(a.x[i], b.x[i], 1e-4) && near(a.y[i], b.y[i], 1e-4);  spin_ok &= a.spin[i] == b.spin[i]; }
    CHECK(pos_ok, "motor positions match the calculator");
    CHECK(spin_ok, "motor spin directions match the calculator");
    double hv = hover_throttle(a, 3.0);                         // this test hovers at 3 m (piece 32: the air matters)
    std::printf("        (hover throttle from the file: %.4f, calculator: %.4f)\n", hv, Cfg(DERIVED_CFG_PATH).num("hover_throttle"));
    CHECK(near(hv, Cfg(DERIVED_CFG_PATH).num("hover_throttle"), 1e-3), "hover throttle worked out from the file matches the calculator");

    { // the world built from the hand-typed file really hovers
        QuadSim sim(a);  sim.set_motor_speed_to(hv);  sim.s.pos = {0, 0, -3.0};  sim.s.q = {1, 0, 0, 0};
        std::array<double, 4> u{hv, hv, hv, hv};
        for (int k = 0; k < 5000; ++k) sim.step(u, 0.001);              // 5 s
        std::printf("        (height after 5 s: %.4f m, started at 3.0000)\n", -sim.s.pos.z);
        CHECK(std::fabs(-sim.s.pos.z - 3.0) < 0.01, "at the computed hover throttle the drone stays within 1 cm of its height for 5 s");
    }
    CHECK(refused_with("body.mass_kg = 0"),          "zero mass is refused");
    CHECK(refused_with("motor2.spin = 2"),           "a spin value other than +1 or -1 is refused");
    CHECK(refused_with("body.inertia_z_kgm2 = -1"),  "negative inertia is refused");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
