// test_prop_catalogue: the propeller catalogue (piece 62a). Expected numbers worked out by hand (see the comments).
#include <cmath>
#include <set>
#include <string>
#include "check.h"
#include "prop_catalogue.h"

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
    std::puts("propeller catalogue (rows, masses, tip speed, rpm limits)");
    parts::PropDb db;
    CHECK(db.load(PARTS_DIR), "propellers.csv loads");
    CHECK(db.size() >= 16, "at least 16 propellers");
    std::set<std::string> ids;  bool ok_id = true, ok_num = true, ok_tag = true, ok_src = true;
    for (size_t r = 0; r < db.size(); ++r) {
        const parts::Propeller p = db.at(r);
        ok_id = ok_id && ids.insert(p.id).second;
        ok_num = ok_num && p.diameter_in > 0 && p.pitch_in > 0 && (p.mass_g < 0 || p.mass_g > 0) && p.blades >= 2 && p.blades <= 4;
        ok_tag = ok_tag && (p.tag == "maker" || p.tag == "shop" || p.tag == "user" || p.tag == "table" || p.tag == "memory");
        ok_src = ok_src && p.source.size() > 10;
    }
    CHECK(ok_id, "ids are unique");
    CHECK(ok_num, "every size is positive, 2 to 4 blades, and a mass is either empty or above zero");
    CHECK(ok_tag && ok_src, "every row has a known tag and a source");

    auto mass = [&](const char* id) { const int r = db.find(id);  return r < 0 ? -99.0 : db.at((size_t)r).mass_g; };
    CHECK(near(mass("hq_dp_5x43x3_v2s"), 3.8, 1e-9) && near(mass("apc_11x45mr"), 17.01, 1e-9) && near(mass("tmotor_c15x10"), 61.1, 1e-9) && near(mass("tmotor_p15x5"), 21, 1e-9),
          "masses as the pages state them: HQ 3.8 g, APC 11x4.5MR 17.01 g, T-Motor C15x10 61.1 g, P15x5 21 g (maker)");
    CHECK(mass("apc_9x45mr") < mass("apc_10x45mr") && mass("apc_10x45mr") < mass("apc_11x45mr"), "the APC MR series gets heavier with size (11.06, 15.02, 17.01 g)");
    CHECK(mass("apc_11x47sf") < mass("apc_11x45mr"), "a slow-flyer 11 inch is lighter than the MR 11 inch (15.02 against 17.01 g)");
    CHECK(db.at((size_t)db.find("tmotor_p15x5")).source.find("26.5") != std::string::npos, "the conflicting 26.5 g for the P15x5 stays visible in the source");

    // tip speed: 10 inch = 0.254 m, 9857 rpm (the AIR2216II bench row): pi * 0.254 * 9857 / 60 = 131.09 m/s
    CHECK(near(parts::tip_speed_mps(10, 9857), 131.09, 0.05), "a 10 inch propeller at 9857 rpm has its tips at 131.1 m/s");
    CHECK(near(parts::apc_rpm_limit(10), 10500, 1e-9) && near(parts::apc_rpm_limit(9), 11666.7, 0.1) && near(parts::apc_rpm_limit(11), 9545.45, 0.01), "APC limit 105000 / D: 10500, 11667, 9545 rpm");

    const parts::Propeller apc10 = db.at((size_t)db.find("apc_10x45mr")), hq5 = db.at((size_t)db.find("hq_dp_5x43x3_v2s"));
    CHECK(parts::prop_warnings(apc10, 9857).empty(), "APC 10x4.5MR at 9857 rpm: nothing to say");
    auto has = [](const std::vector<std::string>& v, const char* s) { for (auto& x : v) if (x.find(s) != std::string::npos) return true;  return false; };
    CHECK(has(parts::prop_warnings(apc10, 11000), "APC's rpm limit of 10500"), "APC 10x4.5MR at 11000 rpm: above the APC limit");
    CHECK(parts::prop_warnings(hq5, 25000).empty() && has(parts::prop_warnings(hq5, 40000), "m/s"), "HQ 5 inch: 25000 rpm is 166 m/s and fine, 40000 rpm is 266 m/s and flagged");
    parts::Propeller unknown;  unknown.diameter_in = 10;
    CHECK(has(parts::prop_warnings(unknown, 5000), "mass is not known"), "an unknown mass is named");

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
