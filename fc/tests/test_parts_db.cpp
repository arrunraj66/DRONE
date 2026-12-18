// test_parts_db: the parts catalogue (piece 59). Checks the files read cleanly, nothing is invented, and the helper numbers are right.
#include <cmath>
#include <set>
#include <string>
#include "check.h"
#include "parts_db.h"

int main() {
    std::puts("parts catalogue (motors, bench rows, ESCs)");
    parts::Db db;
    CHECK(db.load(PARTS_DIR), "the three files read without an error");
    if (!db.error.empty()) std::printf("        %s\n", db.error.c_str());
    CHECK(db.motors.size() >= 40, "at least 40 motors are listed");
    CHECK(db.tests.size() >= 20, "at least 20 bench-test rows are listed");
    CHECK(db.escs.size() >= 15, "at least 15 ESCs are listed");

    std::set<std::string> ids;  bool dup = false, bad_kv = false, no_source = false, bad_tag = false;
    for (auto& m : db.motors) {
        dup |= !ids.insert(m.id).second;
        bad_kv |= !(m.kv > 0 && m.kv < 10000);
        no_source |= m.source.empty();
        bad_tag |= !(m.tag.rfind("table", 0) == 0 || m.tag == "maker" || m.tag == "shop" || m.tag == "user");
    }
    CHECK(!dup, "every motor id is used once");
    CHECK(!bad_kv, "every motor has a KV between 0 and 10000");
    CHECK(!no_source, "every motor names where its numbers came from");
    CHECK(!bad_tag, "every motor tag is table, maker or shop");

    bool orphan = false, bad_row = false;
    for (auto& t : db.tests) {
        orphan |= (db.motor(t.motor_id) == nullptr);
        bad_row |= !(t.volts > 0 && t.thrust_g > 0 && t.throttle > 0 && t.throttle <= 100);
    }
    CHECK(!orphan, "every bench row belongs to a listed motor");
    CHECK(!bad_row, "every bench row has volts, thrust and a throttle from 0 to 100");

    // physics sanity on every row that has volts, current and power: power = volts x current within 5 percent
    int checked = 0;  bool bad_power = false;
    for (auto& t : db.tests)
        if (parts::known(t.power_w) && parts::known(t.current_a)) { ++checked;  if (std::fabs(t.volts * t.current_a - t.power_w) > 0.05 * t.power_w) bad_power = true; }
    CHECK(checked >= 20 && !bad_power, "volts x amps matches the listed watts within 5 percent on every row that has them");
    // a loaded motor always turns slower than KV x volts
    bool too_fast = false;
    for (auto& t : db.tests) {
        const parts::Motor* m = db.motor(t.motor_id);
        if (m && parts::known(t.rpm) && t.rpm > parts::noload_rpm(*m, t.volts)) too_fast = true;
    }
    CHECK(!too_fast, "no bench row turns faster than KV x volts (loaded is slower than no-load)");

    // the known numbers we read ourselves
    const parts::Motor* air = db.motor("tmotor_air2216ii_920");
    CHECK(air && std::fabs(parts::max_thrust_n(db, *air) - 13.063) < 0.01, "T-Motor AIR2216II: strongest bench row 1332 g = 13.06 N");
    const parts::MotorTest* best = db.strongest_test("tmotor_air2216ii_920");
    CHECK(best && best->rpm == 9857 && best->volts == 16, "...at 9857 rpm and 16 V");
    CHECK(air && std::fabs(parts::noload_rpm(*air, 16) - 14720) < 1e-6, "...while KV x volts says 14720 rpm with nothing on it (so loaded is about 67 percent)");
    const parts::Motor* u8 = db.motor("tmotor_u8lite_85");
    CHECK(u8 && std::fabs(parts::max_thrust_n(db, *u8) - 69.918) < 0.02, "T-Motor U8 Lite KV85: 7130 g = 69.9 N on its best row");
    const parts::Motor* mn3110 = db.motor("tmotor_mn3110_470");
    CHECK(mn3110 && std::fabs(parts::max_thrust_n(db, *mn3110) - 11.768) < 0.01, "a motor with no bench rows falls back to the maker's claim (MN3110: 1.2 kg = 11.77 N)");
    const parts::Motor* holy = db.motor("holybro_2216_920");
    CHECK(holy && parts::max_thrust_n(db, *holy) < 0, "Holybro 2216: no thrust is known, so it says so (-1), not a guess");
    CHECK(holy && !parts::known(holy->mass_g), "...and its mass is unknown too");

    // ESC matching
    int with_esc = 0, resolved = 0;
    for (auto& m : db.motors)
        if (!m.esc.empty() && m.esc != "integrated") { ++with_esc;  if (db.esc_by_model(m.esc)) ++resolved; }
    std::printf("        motors naming an ESC: %d, of them found in escs.csv: %d\n", with_esc, resolved);
    CHECK(with_esc >= 20 && resolved >= 18, "the ESCs named by the motors are almost all in the ESC list");
    int clashes = 0;
    for (auto& m : db.motors)
        if (const parts::Esc* e = db.esc_by_model(m.esc)) clashes += (int)parts::pair_warnings(m, *e).size();
    std::printf("        warnings over all maker-recommended pairs: %d\n", clashes);
    const parts::Esc* a20 = db.esc_by_model("AIR 20A 3-4S");
    const parts::Motor* m35 = db.motor("tmotor_mn3508_700");
    CHECK(a20 && m35 && parts::pair_warnings(*m35, *a20).size() == 1, "MN3508 KV700 + AIR 20A: one warning (the motor's 23 A rating is above the ESC's 20 A)");
    parts::Esc small;  small.cont_a = 10;  small.cells_min = 2;  small.cells_max = 3;
    CHECK(air && parts::pair_warnings(*air, small).size() == 2, "a 2-3S 10 A ESC on a 4S motor that needs 17 A: two warnings (cells and current)");

    // a broken file is reported with its line, not crashed on
    parts::Db bad;
    CHECK(!bad.load("/nonexistent/folder") && !bad.error.empty(), "a missing folder gives an error message");

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
