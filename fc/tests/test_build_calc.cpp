// test_build_calc: the build calculator (piece 59c). Every expected number below was worked out by hand first (see the comments).
#include <cmath>
#include <set>
#include <string>
#include "check.h"
#include "build_calc.h"

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
static bool has(const std::vector<std::string>& v, const char* part) { for (auto& s : v) if (s.find(part) != std::string::npos) return true;  return false; }

int main() {
    std::puts("build calculator (mass, thrust, hover, battery, arm strength)");
    parts::Library lib;
    CHECK(lib.load(PARTS_DIR), "motors, sensors, materials and batteries all load");
    if (!lib.error.empty()) std::printf("        %s\n", lib.error.c_str());
    CHECK(lib.materials.rows.size() >= 6 && lib.batteries.rows.size() >= 7, "6 materials and 7 batteries are listed");
    std::set<std::string> ids;  bool dup = false, nosrc = false;
    for (size_t r = 0; r < lib.materials.rows.size(); ++r) { dup |= !ids.insert(lib.materials.rows[r][0]).second;  nosrc |= lib.materials.str(r, "source").empty(); }
    for (size_t r = 0; r < lib.batteries.rows.size(); ++r) { dup |= !ids.insert(lib.batteries.rows[r][0]).second;  nosrc |= lib.batteries.str(r, "source").empty(); }
    CHECK(!dup && !nosrc, "every material and battery has its own id and a source");
    bool energy_ok = true;
    for (size_t r = 0; r < lib.batteries.rows.size(); ++r) {
        double wh = lib.batteries.val(r, "wh");
        if (parts::known(wh)) {
            double calc = lib.batteries.val(r, "cells") * lib.batteries.val(r, "nominal_v") * lib.batteries.val(r, "mah") / 1000.0;
            if (std::fabs(calc - wh) > 0.02 * wh) energy_ok = false;
        }
    }
    CHECK(energy_ok, "listed watt-hours match cells x volts x amp-hours within 2 percent (148, 44.4 and 72 Wh)");

    // tube: OD 16, ID 14 -> I = pi/64 x (16^4 - 14^4) = 1331.25 mm^4 (by hand)
    CHECK(near(parts::tube_inertia_mm4(16, 14), 1331.25, 0.01), "tube 16/14 mm: second moment of area 1331.25 mm^4");

    // the example build: 4 x AIR2216II, Turnigy 5000 4S, frame 512 g -> mass 4x64 + 552 + 512 = 1320 g (by hand)
    parts::BuildIn in;
    in.motor_id = "tmotor_air2216ii_920";  in.battery_id = "turnigy_5000_4s_25c";  in.material_id = "carbon_laminate";
    in.frame_mass_g = 512;  in.prop_mass_g = 0;  in.arm_length_m = 0.25;
    parts::BuildOut o = parts::evaluate(lib, in);
    CHECK(o.ok, "the example build evaluates");
    CHECK(near(o.mass_g, 1320, 1e-9), "mass = 4 motors x 64 g + 552 g battery + 512 g frame = 1320 g");
    CHECK(near(o.thrust_max_n, 4 * 13.0626, 0.01), "max thrust = 4 x 13.06 N = 52.25 N (1332 g bench row per motor)");
    CHECK(near(o.thrust_to_weight, 52.25 / (1.320 * 9.80665), 0.01), "thrust-to-weight = 52.25 / (1.32 x 9.80665) = 4.04");
    CHECK(near(o.hover_percent, 100.0 / std::sqrt(o.thrust_to_weight), 1e-9) && near(o.hover_percent, 49.8, 0.1), "hover throttle = 100 / sqrt(T/W) = about 49.8 percent");
    CHECK(near(o.hover_thrust_per_motor_g, 330, 1e-9), "each motor carries 330 g at hover");
    // power at 330 g between the 30 percent row (210 g, 23 W) and 50 percent row (447 g, 58 W): 23 + 120/237 x 35 = 40.72 W
    CHECK(near(o.hover_power_w, 4 * 40.7215, 0.01), "hover power = 4 x 40.72 W = 162.9 W (read between two real bench rows)");
    // battery 4 x 3.7 V x 5 Ah = 74 Wh, 80 percent usable = 59.2 Wh, 59.2 / 162.9 W x 60 = 21.8 min
    CHECK(near(o.endurance_min, 59.2 / 162.886 * 60.0, 0.05) && near(o.endurance_min, 21.8, 0.1), "hover time = 74 Wh x 0.8 / 162.9 W = 21.8 minutes");
    CHECK(near(o.max_current_a, 4 * 16.37, 1e-6) && near(o.battery_limit_a, 125, 1e-9), "full-throttle current 65.5 A against a 125 A battery limit (25C x 5 Ah)");
    CHECK(near(o.arm_stress_mpa, 19.63, 0.05), "arm stress = 13.06 N x 0.25 m x 8 mm / 1331 mm^4 = 19.6 MPa");
    CHECK(near(o.arm_deflection_mm, 0.73, 0.01), "arm tip bends 0.73 mm (70 GPa carbon laminate)");
    CHECK(near(o.arm_safety, 1035.0 / 19.63, 0.5), "arm safety factor = 1035 / 19.6 = 52.7");
    CHECK(has(o.missing, "propeller mass"), "the missing propeller mass is reported, not hidden");
    CHECK(has(o.warnings, "from memory"), "carbon density is from memory, so the build warns about it");

    // same arm in PLA: weaker and much more flexible
    parts::BuildIn pla = in;  pla.material_id = "pla";
    parts::BuildOut p = parts::evaluate(lib, pla);
    CHECK(p.arm_deflection_mm > 10 * o.arm_deflection_mm, "a PLA arm of the same size bends more than 10 times as much");
    CHECK(p.arm_safety < o.arm_safety / 10 && has(p.warnings, "from memory"), "...has a much lower safety factor and a from-memory warning");
    CHECK(near(p.arm_stress_mpa, o.arm_stress_mpa, 1e-9), "...but the stress itself depends only on the shape and the load");
    // a thin tube must trip the safety warning
    parts::BuildIn thin = in;  thin.material_id = "aluminium";  thin.tube_od_mm = 6;  thin.tube_id_mm = 5;  thin.arm_length_m = 0.4;
    parts::BuildOut t = parts::evaluate(lib, thin);
    CHECK(t.arm_safety < 3 && has(t.warnings, "safety factor"), "a 6/5 mm aluminium tube 0.4 m long fails the safety-factor-3 rule");

    // wrong battery cell count (3S on a 4S-only motor)
    parts::BuildIn wrong = in;  wrong.battery_id = "maxamps_4000_3s";
    parts::BuildOut w = parts::evaluate(lib, wrong);
    CHECK(has(w.warnings, "cell count") && has(w.missing, "battery mass"), "3S battery on a 4S motor warns, and its unknown mass is reported");

    // unknown numbers are never silently zero
    parts::BuildIn unk = in;  unk.motor_id = "holybro_2216_920";
    parts::BuildOut u = parts::evaluate(lib, unk);
    CHECK(has(u.missing, "motor mass") && has(u.missing, "motor thrust") && u.thrust_to_weight < 0, "a motor with no mass and no thrust data is reported as missing, and T/W stays unknown");

    // too weak to fly
    parts::BuildIn heavy = in;  heavy.payload_mass_g = 2500;
    parts::BuildOut h = parts::evaluate(lib, heavy);
    CHECK(h.thrust_to_weight < 2 && has(h.warnings, "under 2"), "with 2.5 kg extra the thrust-to-weight drops below 2 and it warns");

    // ESC pair check flows through
    parts::BuildIn esc = in;  esc.esc_model = "AIR 20A 3-4S";  esc.motor_id = "tmotor_mn3508_700";
    parts::BuildOut e = parts::evaluate(lib, esc);
    CHECK(has(e.warnings, "motor + ESC"), "the motor + ESC warning shows up in the build");

    parts::BuildIn bad;  bad.motor_id = "nope";
    CHECK(!parts::evaluate(lib, bad).ok, "an unknown motor id gives ok = false with a message");

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
