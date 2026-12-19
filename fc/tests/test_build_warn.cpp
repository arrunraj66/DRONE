// test_build_warn: the pack-against-ESC and bench-voltage warnings (piece 63b).
#include <cmath>
#include <string>
#include "build_calc.h"
#include "check.h"

static bool has(const std::vector<std::string>& v, const char* s) { for (auto& x : v) if (x.find(s) != std::string::npos) return true;  return false; }

int main() {
    std::puts("build warnings: pack vs ESC cells, bench voltage");
    parts::Library lib;
    CHECK(lib.load(PARTS_DIR), "the parts load");
    parts::BuildIn in;
    in.motor_id = "tmotor_u8lite_85";  in.battery_id = "tattu_plus_16000_12s_15c_compact";  in.material_id = "carbon_laminate";
    in.frame_mass_g = 2000;  in.arm_length_m = 0.6;  in.tube_od_mm = 40;  in.tube_id_mm = 36;

    in.esc_model = "FLAME 180A 12S V2.0";   // 6-12S ESC (both limits known) on a 12S pack: fits
    parts::BuildOut a = parts::evaluate(lib, in);
    CHECK(a.ok && !has(a.warnings, "ESC's cell range"), "12S pack on a 6-12S ESC: no cell-range warning");
    CHECK(!has(a.warnings, "different voltage"), "12S pack (44.4 V) against the 48 V bench rows: 7.5 percent apart, no voltage warning");

    in.esc_model = "XRotor Micro 20A";   // a 2-4S micro ESC
    parts::BuildOut b = parts::evaluate(lib, in);
    CHECK(has(b.warnings, "ESC's cell range"), "12S pack on a small 3-4S ESC: the cell-range warning appears");

    in.esc_model.clear();  in.battery_id = "tattu_plus_16000_6s_15c";   // 22.2 V against 48 V
    parts::BuildOut c = parts::evaluate(lib, in);
    CHECK(has(c.warnings, "different voltage"), "6S pack (22.2 V) against the 48 V bench rows: the voltage warning appears");
    CHECK(!has(c.warnings, "ESC's cell range"), "no ESC chosen: no cell-range warning");

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
