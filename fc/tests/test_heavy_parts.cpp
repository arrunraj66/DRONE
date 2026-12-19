// test_heavy_parts: heavy-lift batteries (6S and 12S) and big ESCs (piece 63a), plus one heavy build worked out by hand.
#include <cmath>
#include <set>
#include <string>
#include "build_calc.h"
#include "check.h"

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
    std::puts("heavy-lift parts (6S and 12S packs, big ESCs, a heavy build)");
    parts::Library lib;
    CHECK(lib.load(PARTS_DIR), "the parts load");
    auto bat = [&](const char* id, const char* col) { const int r = lib.batteries.find(id);  return r < 0 ? -99.0 : lib.batteries.val((size_t)r, col); };
    CHECK(lib.batteries.rows.size() >= 14, "at least 14 packs are listed (7 small and 7 heavy)");
    CHECK(near(bat("tattu_plus_22000_6s_25c", "mass_g"), 2640, 1e-9) && near(bat("tattu_plus_22000_6s_25c", "cells"), 6, 1e-9), "Tattu Plus 22000 mAh 6S: 2640 g");
    CHECK(near(bat("tattu_plus_16000_12s_15c_compact", "mass_g"), 4250, 1e-9) && near(bat("tattu_plus_16000_12s_15c_compact", "cells"), 12, 1e-9), "Tattu Plus Compact 16000 mAh 12S: 4250 g");
    CHECK(near(bat("tattu_plus_22000_12s_25c", "wh"), 976.8, 1e-9), "Tattu Plus 22000 mAh 12S: 976.8 Wh (12 x 3.7 V x 22 Ah)");
    const int conflict = lib.batteries.find("tattu_plus_22000_6s_25c");
    CHECK(conflict >= 0 && lib.batteries.str((size_t)conflict, "source").find("2063") != std::string::npos, "the odd 2063 g in the maker's table stays visible in the source column");

    std::set<std::string> ids;  bool dup = false, nosrc = false, cells_ok = true;
    for (auto& e : lib.db.escs) { dup |= !ids.insert(e.id).second;  nosrc |= e.source.empty();  cells_ok &= !parts::known(e.cells_max) || e.cells_max >= e.cells_min; }
    CHECK(lib.db.escs.size() >= 29 && !dup && !nosrc && cells_ok, "at least 29 ESCs, unique ids, every one has a source and a sane cell range");
    const parts::Esc* h80 = lib.db.esc_by_model("XRotor Pro H80A 14S FOC");
    const parts::Esc* f180 = lib.db.esc_by_model("FLAME 180A 12S V2.0");
    const parts::Esc* v200 = lib.db.esc_by_model("V200A 14S");
    CHECK(h80 && near(h80->cont_a, 40, 1e-9) && near(h80->peak_a, 100, 1e-9) && near(h80->mass_g, 87, 1e-9), "Hobbywing H80A 14S FOC: 40 A continuous (not 80), 100 A peak, 87 g");
    CHECK(f180 && near(f180->cont_a, 180, 1e-9) && near(f180->mass_g, 280, 1e-9) && v200 && near(v200->peak_a, 200, 1e-9) && near(v200->mass_g, 243, 1e-9), "T-Motor FLAME 180A: 180 A and 280 g; V200A: 200 A peak and 243 g");
    const parts::Esc* f80 = lib.db.esc_by_model("FLAME 80A 12S V2.0");
    CHECK(f80 && !parts::known(f80->peak_a) && !parts::known(f80->mass_g), "FLAME 80A: the peak and mass stay unknown (only the name's 80 is used)");

    // a heavy quad, by hand: 4 x U8 Lite KV85 (243 g) + Tattu 16000 mAh 12S (4250 g) + 2000 g frame = 972 + 4250 + 2000 = 7222 g (prop mass not given: counted as 0)
    //   max thrust: the 100% bench row of the G29*9.5CF prop at 48 V is 7130 g -> 4 x 7.13 kg x 9.80665 = 279.67 N
    //   thrust/weight 279.67 / (7.222 x 9.80665) = 3.949; hover throttle 100 / sqrt(3.949) = 50.32 %
    //   hover thrust per motor 7222 / 4 = 1805.5 g, between the 40% row (1696 g, 101 W) and the 100% row (7130 g, 917 W):
    //   101 + (917 - 101) x (1805.5 - 1696) / (7130 - 1696) = 117.44 W per motor -> 469.77 W
    //   energy 12 x 3.7 x 16 = 710.4 Wh x 0.8 usable = 568.32 Wh -> 568.32 / 469.77 x 60 = 72.59 min
    //   full current 4 x 19.1 A = 76.4 A; the pack allows 15 C x 16 Ah = 240 A
    parts::BuildIn in;
    in.motor_id = "tmotor_u8lite_85";  in.battery_id = "tattu_plus_16000_12s_15c_compact";  in.material_id = "carbon_laminate";
    in.frame_mass_g = 2000;  in.prop_mass_g = 0;  in.arm_length_m = 0.6;  in.tube_od_mm = 40;  in.tube_id_mm = 36;
    const parts::BuildOut o = parts::evaluate(lib, in);
    CHECK(o.ok && near(o.mass_g, 7222, 1e-9), "heavy build: 4 x 243 + 4250 + 2000 = 7222 g");
    CHECK(near(o.thrust_max_n, 279.67, 0.05), "max thrust 279.67 N (4 x 7130 g)");
    CHECK(near(o.thrust_to_weight, 3.949, 0.002) && near(o.hover_percent, 50.32, 0.05), "thrust/weight 3.95, hover throttle 50.3 %");
    CHECK(near(o.hover_power_w, 469.77, 0.5) && near(o.endurance_min, 72.59, 0.1), "hover power 469.8 W, endurance 72.6 minutes");
    CHECK(near(o.max_current_a, 76.4, 0.05) && near(o.battery_limit_a, 240, 1e-9), "full current 76.4 A against a pack limit of 240 A");
    bool prop_missing = false;
    for (auto& m : o.missing) prop_missing |= m.find("propeller mass") != std::string::npos;
    CHECK(prop_missing, "the unknown propeller mass is named, not hidden");

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
