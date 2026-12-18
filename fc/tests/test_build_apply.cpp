// test_build_apply: from a build to a flyable drone (piece 60a): build files, sensor masses, the FLY THIS numbers, adding a motor.
// Expected numbers were worked out by hand first (see the comments).
#include <cmath>
#include <filesystem>
#include <string>
#include <unistd.h>
#include "check.h"
#include "build_apply.h"

namespace fs = std::filesystem;
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
static bool has(const std::vector<std::string>& v, const char* part) { for (auto& s : v) if (s.find(part) != std::string::npos) return true;  return false; }

int main() {
    std::puts("build to drone (build files, sensor masses, FLY THIS numbers, adding a motor)");
    parts::Library lib;
    parts::SensorDb sens;
    CHECK(lib.load(PARTS_DIR) && sens.load(PARTS_DIR), "the catalogue loads");

    // the max-thrust fix: only a 100 percent bench row counts, otherwise the maker's claim, otherwise unknown
    const parts::Motor* m3510 = lib.db.motor("tmotor_mn3510_700");   // only a 50 percent row (350 g) but a 1900 g claim
    CHECK(m3510 && near(parts::max_thrust_n(lib.db, *m3510), 1900 * 0.00980665, 1e-6), "MN3510: the maker's 1900 g claim is used, not the 350 g part-throttle row");
    const parts::Motor* v2812 = lib.db.motor("tmotor_v2812_925");    // only a 40 percent row and no claim
    CHECK(v2812 && parts::max_thrust_n(lib.db, *v2812) < 0, "V2812 KV925: only a 40 percent row and no claim, so max thrust is unknown (not understated)");
    const parts::Motor* air = lib.db.motor("tmotor_air2216ii_920");
    CHECK(air && near(parts::max_thrust_n(lib.db, *air), 13.0626, 0.001), "AIR2216II: the 100 percent row (1332 g) is still used");

    // a build file round trip
    parts::BuildFile b;
    b.name = "Test quad";  b.note = "for the test";
    b.in.motor_id = "tmotor_air2216ii_920";  b.in.battery_id = "turnigy_5000_4s_25c";  b.in.esc_model = "AIR 20A 3-4S";  b.in.material_id = "carbon_laminate";
    b.in.motors = 4;  b.in.prop_mass_g = 13;  b.in.frame_mass_g = 480;  b.in.payload_mass_g = 100;  b.in.arm_length_m = 0.24;  b.in.tube_od_mm = 16;  b.in.tube_id_mm = 14;
    b.extras = {"benewake_tfmini_plus", "garmin_lidarlite_v3"};
    parts::BuildFile r;  std::string err;
    CHECK(parts::build_from_text(parts::build_to_text(b), &r, &err), "a build written as text reads back");
    CHECK(r.name == b.name && r.note == b.note && r.in.motor_id == b.in.motor_id && r.in.battery_id == b.in.battery_id && r.in.esc_model == b.in.esc_model &&
          r.in.material_id == b.in.material_id && r.in.motors == 4 && near(r.in.prop_mass_g, 13, 1e-12) && near(r.in.frame_mass_g, 480, 1e-12) &&
          near(r.in.payload_mass_g, 100, 1e-12) && near(r.in.arm_length_m, 0.24, 1e-12) && near(r.in.tube_od_mm, 16, 1e-12) && r.extras == b.extras,
          "...with every field the same");
    CHECK(!parts::build_from_text("motor = x\nspeed = 3\n", &r, &err) && err.find("line 2") != std::string::npos && err.find("speed") != std::string::npos, "an unknown word is an error that names the line");
    CHECK(!parts::build_from_text("frame_mass_g = heavy\n", &r, &err) && err.find("needs a number") != std::string::npos, "a number that is not a number is an error");
    CHECK(!parts::build_from_text("just some words\n", &r, &err) && err.find("no '='") != std::string::npos, "a line without '=' is an error");
    CHECK(parts::build_file_name("My Racer #2!") == "my_racer_2.build" && parts::build_file_name("???") == "build.build", "file names are made safe: letters, digits, underscores");
    const fs::path tmp = fs::temp_directory_path() / ("build_apply_test_" + std::to_string((long)getpid()));
    fs::remove_all(tmp);
    CHECK(parts::build_save((tmp / "builds").string(), b, &err) && fs::exists(tmp / "builds" / "test_quad.build"), "a build is saved as config/builds/<name>.build");
    parts::BuildFile r2;
    CHECK(parts::build_load((tmp / "builds" / "test_quad.build").string(), &r2, &err) && r2.in.motor_id == b.in.motor_id && r2.extras.size() == 2, "...and loaded back from the file");

    // sensor masses: TFmini Plus 12 g + LIDAR-Lite v3 22 g = 34 g; the Matek flow board has no mass; a made-up id is reported
    std::vector<std::string> miss;
    double mass = parts::extras_mass(sens.others, {"benewake_tfmini_plus", "garmin_lidarlite_v3"}, &miss);
    CHECK(near(mass, 34, 1e-9) && miss.empty(), "sensor masses add up: 12 g + 22 g = 34 g");
    miss.clear();
    mass = parts::extras_mass(sens.others, {"benewake_tfmini_plus", "matek_3901_l0x", "nonsense"}, &miss);
    CHECK(near(mass, 12, 1e-9) && miss.size() == 2 && has(miss, "3901") && has(miss, "nonsense"), "a sensor with no mass and an unknown id are named, not counted as zero");

    // FLY THIS: the example build from piece 59c (1320 g, thrust 4 x 13.0626 N, hover 162.9 W)
    parts::BuildIn in;
    in.motor_id = "tmotor_air2216ii_920";  in.battery_id = "turnigy_5000_4s_25c";  in.material_id = "carbon_laminate";  in.frame_mass_g = 512;  in.arm_length_m = 0.25;
    parts::BuildOut out = parts::evaluate(lib, in);
    VehicleKnobs base;  base.batt_resistance_ohm = 0.031;  base.drag_body_cda = 0.07;  base.drag_rotor = 0.4;  base.drag_rot = 0.003;  base.batt_watts_per_newton = 99;
    VehicleKnobs k;  std::vector<std::string> notes;
    CHECK(parts::knobs_from_build(lib, in, out, base, &k, &notes), "the example build can be flown");
    CHECK(near(k.arm_m, 0.25, 1e-12) && near(k.mass_kg, 1.32, 1e-9) && near(k.max_thrust_n, 13.0626, 0.001), "arm 0.25 m, mass 1.32 kg, thrust 13.06 N per motor");
    CHECK(near(k.max_rpm, 9857, 1e-9), "max rpm is the real bench rpm (9857), not KV x volts (14720)");
    CHECK(near(k.batt_cells, 4, 1e-12) && near(k.batt_capacity_ah, 5.0, 1e-12), "battery 4S 5.0 Ah");
    CHECK(near(k.batt_watts_per_newton, 162.886 / (1.32 * 9.80665), 0.05) && near(k.batt_watts_per_newton, 12.58, 0.02), "watts per newton = 162.9 W / (1.32 kg x 9.80665) = 12.6, worked out from the bench rows");
    CHECK(near(k.batt_resistance_ohm, 0.031, 1e-12) && near(k.drag_body_cda, 0.07, 1e-12) && near(k.drag_rotor, 0.4, 1e-12) && near(k.drag_rot, 0.003, 1e-12),
          "resistance and the drag numbers stay as they were (the notes say so)");
    CHECK(has(notes, "kept from the drone"), "the notes say what was kept");
    CHECK(near(drone_thrust_weight(k), 4.04, 0.01), "the DESIGN tab's thrust-to-weight on these knobs agrees: 4.04");

    // a motor with no full-throttle row: rpm falls back to KV x pack volts and says so (MN3508 KV580 only has a 50 percent row)
    parts::BuildIn noload = in;  noload.motor_id = "tmotor_mn3508_580";  noload.battery_id = "turnigy_5000_4s_25c";  noload.frame_mass_g = 400;
    parts::BuildOut o2 = parts::evaluate(lib, noload);
    VehicleKnobs k2;  std::vector<std::string> n2;
    CHECK(parts::knobs_from_build(lib, noload, o2, base, &k2, &n2) && near(k2.max_rpm, 580 * 14.8, 1e-6) && has(n2, "no load"), "no full-throttle row: rpm = KV x pack volts (580 x 14.8 = 8584) and the note says it is no-load");
    CHECK(near(k2.max_thrust_n, 1800 * 0.00980665, 1e-6), "...and its thrust is the maker's 1800 g claim");

    // refusals
    parts::BuildIn unk = in;  unk.motor_id = "holybro_2216_920";
    std::vector<std::string> n3;
    CHECK(!parts::knobs_from_build(lib, unk, parts::evaluate(lib, unk), base, &k, &n3) && has(n3, "motor mass"), "a motor with no mass is refused, with the reason");
    parts::BuildIn six = in;  six.motors = 6;
    std::vector<std::string> n4;
    CHECK(!parts::knobs_from_build(lib, six, parts::evaluate(lib, six), base, &k, &n4) && has(n4, "four motors"), "six motors are refused: the simulator flies four");
    parts::BuildIn nobatt = in;  nobatt.battery_id.clear();
    std::vector<std::string> n5;
    CHECK(!parts::knobs_from_build(lib, nobatt, parts::evaluate(lib, nobatt), base, &k, &n5), "no battery chosen is refused");
    parts::BuildIn nof = in;  nof.frame_mass_g = 0;
    std::vector<std::string> n6;
    CHECK(!parts::knobs_from_build(lib, nof, parts::evaluate(lib, nof), base, &k, &n6) && has(n6, "frame mass"), "frame mass 0 is refused (it would fly a drone that weighs almost nothing)");

    // adding your own motor
    fs::create_directories(tmp / "parts");
    for (auto& e : fs::directory_iterator(PARTS_DIR)) if (e.path().extension() == ".csv") fs::copy_file(e.path(), tmp / "parts" / e.path().filename());
    parts::MotorDraft d;  d.maker = "My Maker";  d.model = "X 2306";  d.kv = 1750;  d.mass_g = 33;  d.claim_thrust_g = 1200;  d.cells_min = 4;  d.cells_max = 6;  d.prop = "5 inch";
    CHECK(parts::make_motor_id(d) == "user_my_maker_x_2306_1750", "the new motor's id is made from maker, model and KV");
    CHECK(parts::motor_append((tmp / "parts").string(), d, lib.db, &err), "a new motor is appended to my_motors.csv");
    parts::Library lib2;
    CHECK(lib2.load((tmp / "parts").string()), "the catalogue still loads with the new file");
    const parts::Motor* nm = lib2.db.motor("user_my_maker_x_2306_1750");
    CHECK(nm && nm->kv == 1750 && nm->mass_g == 33 && nm->tag == "user" && !parts::known(nm->r_mohm) && near(parts::max_thrust_n(lib2.db, *nm), 1200 * 0.00980665, 1e-6),
          "...and the new motor is there, tagged user, empty cells unknown, thrust from the claim");
    CHECK(lib2.db.motors.size() == lib.db.motors.size() + 1, "exactly one motor was added");
    CHECK(!parts::motor_append((tmp / "parts").string(), d, lib2.db, &err) && err.find("already") != std::string::npos, "the same motor twice is refused");
    parts::MotorDraft c = d;  c.model = "A,B";  c.kv = 1800;
    CHECK(!parts::motor_append((tmp / "parts").string(), c, lib2.db, &err) && err.find("commas") != std::string::npos, "a comma in a text box is refused");
    parts::MotorDraft z = d;  z.kv = 0;  z.model = "Zero";
    CHECK(!parts::motor_append((tmp / "parts").string(), z, lib2.db, &err) && err.find("KV") != std::string::npos, "KV 0 is refused");
    parts::MotorDraft q = d;  q.model = "Cells";  q.cells_min = 6;  q.cells_max = 4;
    CHECK(!parts::motor_append((tmp / "parts").string(), q, lib2.db, &err), "cells with lowest above highest are refused");
    parts::Library lib3;
    CHECK(lib3.load((tmp / "parts").string()) && lib3.db.motors.size() == lib.db.motors.size() + 1, "...and the refused ones wrote nothing");
    fs::remove_all(tmp);

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
