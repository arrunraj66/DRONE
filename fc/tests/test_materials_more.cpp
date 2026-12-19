// test_materials_more: the sourced materials of piece 63c, and one arm worked out with 6061-T6 aluminium.
#include <cmath>
#include <set>
#include <string>
#include "build_calc.h"
#include "check.h"

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
static bool has(const std::vector<std::string>& v, const char* s) { for (auto& x : v) if (x.find(s) != std::string::npos) return true;  return false; }

int main() {
    std::puts("more materials (6061-T6, printed plastics, nylon-carbon, DragonPlate)");
    parts::Library lib;
    CHECK(lib.load(PARTS_DIR), "the parts load");
    auto mat = [&](const char* id, const char* col) { const int r = lib.materials.find(id);  return r < 0 ? -99.0 : lib.materials.val((size_t)r, col); };
    CHECK(lib.materials.rows.size() >= 12, "at least 12 materials are listed (6 old and 6 new)");
    std::set<std::string> ids;  bool dup = false, nosrc = false;
    for (size_t r = 0; r < lib.materials.rows.size(); ++r) { dup |= !ids.insert(lib.materials.rows[r][0]).second;  nosrc |= lib.materials.str(r, "source").empty(); }
    CHECK(!dup && !nosrc, "every material has its own id and a source");
    CHECK(near(mat("aluminium_6061_t6", "density_kgm3"), 2700, 1e-9) && near(mat("aluminium_6061_t6", "E_gpa"), 68.9, 1e-9) && near(mat("aluminium_6061_t6", "strength_mpa"), 276, 1e-9), "6061-T6: 2700 kg/m3, 68.9 GPa, 276 MPa yield");
    CHECK(near(mat("petg_nanovia", "strength_mpa"), 44, 1e-9) && near(mat("petg_polymax", "strength_mpa"), 37.9, 1e-9) && near(mat("petg_polymax", "E_gpa"), 1.684, 1e-9), "the two PETGs keep their own numbers (44 MPa and 37.9 MPa)");
    CHECK(near(mat("carbon_dragonplate", "density_kgm3"), 0.056 * 27679.9, 0.1), "DragonPlate density 0.056 lb/in3 = 1550 kg/m3");
    const int pc = lib.materials.find("pa6cf_polymaker");
    CHECK(pc >= 0 && lib.materials.str((size_t)pc, "source").find("7453") != std::string::npos, "the older 7453 MPa sheet value stays visible next to 8637 MPa");

    // the example arm with 6061-T6 (tube 16/14 mm, arm 0.25 m): worked out here from the material numbers, not from the calculator's own code
    parts::BuildIn in;
    in.motor_id = "tmotor_air2216ii_920";  in.battery_id = "turnigy_5000_4s_25c";  in.material_id = "aluminium_6061_t6";
    in.frame_mass_g = 512;  in.arm_length_m = 0.25;
    const parts::BuildOut o = parts::evaluate(lib, in);
    const double F = o.thrust_max_n / 4.0, I = 1331.25e-12;
    const double stress = F * 0.25 * 0.008 / I / 1e6, defl = F * std::pow(0.25, 3) / (3 * 68.9e9 * I) * 1000.0;
    CHECK(o.ok && o.arm_stress_mpa > 0 && near(o.arm_stress_mpa, stress, 1e-3), "arm stress equals force x length x radius / I");
    CHECK(near(o.arm_deflection_mm, defl, 1e-3) && near(o.arm_safety, 276.0 / stress, 1e-3), "arm bend and safety factor (276 / stress) match the hand formulas");
    CHECK(!has(o.warnings, "from memory"), "the sourced aluminium row gives no 'from memory' warning");
    in.material_id = "aluminium";
    CHECK(has(parts::evaluate(lib, in).warnings, "from memory"), "the old aluminium row still gives the warning");
    in.material_id = "carbon_dragonplate";
    CHECK(has(parts::evaluate(lib, in).missing, "material strength"), "DragonPlate has no tube strength: named as missing, not guessed");

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
