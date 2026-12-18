// test_drones: the named drones (libs/drones.h). The text of a drone file must read back exactly, bad files must be refused with a plain message,
// and the flight code must fly every built-in drone: take off to 5 m, hold, and stay level.
#include <cmath>
#include <cstdio>
#include <filesystem>
#include "check.h"
#include "drones.h"
#include "flight.h"
#include "lockstep.h"
#include "run_setup.h"

static const double R2D = 180.0 / 3.14159265358979;

struct Result { double height_at_12s = 0, worst_tilt_deg = 0, min_height = 99, wobble = 0; };

// Fly the drone for 14 s with the flight code of the file: it starts on its feet, is told to take off to 5 m and hold there.
static Result fly(const QuadParams& qp, const RunSetup& rs) {
    Params fp;  fp.hover_throttle = hover_throttle(qp, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);  fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;
    HalSim hal(qp, rs);
    hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};      // resting on its feet
    hal.sim().set_motor_speed_to(0);
    Flight f(fp);
    Result r;
    f.takeoff_to(5.0);
    double lo = 99, hi = -99;
    for (int k = 0; k < 14 * 400; ++k) {
        f.set_attitude_target(0, 0, 0, 0);
        hal.tick();  f.step(hal);
        const double h = -hal.sim().s.pos.z;
        const Euler e = to_euler(hal.sim().s.q);
        r.worst_tilt_deg = std::fmax(r.worst_tilt_deg, std::fmax(std::fabs(e.roll), std::fabs(e.pitch)) * R2D);
        if (k > 3 * 400) r.min_height = std::fmin(r.min_height, h);
        if (k == 12 * 400) r.height_at_12s = h;
        if (k > 12 * 400) { lo = std::fmin(lo, h);  hi = std::fmax(hi, h); }
    }
    r.wobble = hi - lo;
    return r;
}

int main() {
    std::puts("named drones");
    Cfg cfg(CFG_PATH);
    const QuadParams base = QuadParams::from_cfg(cfg);
    const RunSetup rs = RunSetup::from_cfgs(cfg, Cfg(SIM_CFG_PATH));
    const VehicleKnobs base_k = knobs_from(base, cfg);
    const std::vector<DroneInfo> presets = drone_presets();

    { // 1) the text of a drone file reads back exactly
        DroneInfo d = presets[1];  d.note = "a note, with commas";
        DroneInfo back;  std::string err;
        CHECK(drone_from_text(drone_to_text(d), &back, &err), "a written drone can be read again");
        CHECK(back.name == d.name && back.note == d.note && back.prop_inch == d.prop_inch, "name, note and propeller come back");
        CHECK(back.k.arm_m == d.k.arm_m && back.k.mass_kg == d.k.mass_kg && back.k.max_rpm == d.k.max_rpm && back.k.max_thrust_n == d.k.max_thrust_n, "arm, weight, rpm and thrust come back exactly");
        CHECK(back.k.batt_cells == d.k.batt_cells && back.k.batt_capacity_ah == d.k.batt_capacity_ah && back.k.batt_watts_per_newton == d.k.batt_watts_per_newton, "the pack comes back exactly");
        CHECK(back.k.drag_body_cda == d.k.drag_body_cda && back.k.drag_rotor == d.k.drag_rotor && back.k.drag_rot == d.k.drag_rot, "the drag numbers come back exactly");
    }
    { // 2) bad files are refused with a message that names the line
        DroneInfo d;  std::string err;
        CHECK(!drone_from_text("name = x\nwheels = 4\n", &d, &err) && err.find("line 2") != std::string::npos && err.find("wheels") != std::string::npos, "an unknown word is refused and named");
        CHECK(!drone_from_text("name = x\narm_m = long\n", &d, &err) && err.find("not a number") != std::string::npos, "a word that is not a number is refused");
        CHECK(!drone_from_text("arm_m = 0.2\n", &d, &err) && err.find("name") != std::string::npos, "a file without a name is refused");
        CHECK(!drone_from_text("name = x\njust some text\n", &d, &err) && err.find("line 2") != std::string::npos, "a line without = is refused");
        CHECK(drone_from_text("# only a comment\nname = ok   # trailing comment\n\narm_m = 0.2\n", &d, &err) && d.name == "ok" && d.k.arm_m == 0.2, "comments and empty lines are fine");
        CHECK(drone_from_text("name = wild\nmass_kg = -5\narm_m = 99\n", &d, &err) && d.k.mass_kg > 0 && d.k.arm_m <= 2.0, "silly numbers are pulled into the range the simulator accepts");
    }
    { // 3) files in a folder
        const std::string dir = (std::filesystem::temp_directory_path() / "drones_test_dir").string();
        std::filesystem::remove_all(dir);
        std::string err;
        CHECK(drone_save(dir, presets[0], &err) && drone_save(dir, presets[2], &err), "two drones are saved");
        { std::ofstream bad(dir + "/broken.drone");  bad << "name = broken\narm_m = ???\n"; }
        { std::ofstream other(dir + "/notes.txt");  other << "not a drone\n"; }
        std::string problems;
        const std::vector<DroneInfo> got = drones_in_folder(dir, &problems);
        CHECK(got.size() == 2 && got[0].from_file, "the folder lists the two good drone files and ignores other files");
        CHECK(problems.find("broken.drone") != std::string::npos, "the broken file is reported, not silently dropped");
        CHECK(drone_file_name("My racer #2!") == "my_racer__2.drone", "a name becomes a safe file name");
        std::filesystem::remove_all(dir);
    }
    { // 4) the built-in drones make sense, and the flight code flies each of them
        std::puts("        (14 s each: starts on its feet, told to take off to 5 m; the height is of the drone's centre, so a hold shows about 5.3 m)");
        std::vector<DroneInfo> all = presets;
        DroneInfo cur;  cur.name = "the file's drone";  cur.k = base_k;  all.insert(all.begin(), cur);
        for (const DroneInfo& d : all) {
            const double tw = drone_thrust_weight(d.k), mins = drone_hover_minutes(d.k);
            QuadParams qp;
            bool ok = true;
            try { qp = params_from(d.k, base, base_k); } catch (const std::exception&) { ok = false; }
            char msg[160];
            std::snprintf(msg, sizeof msg, "%s: the simulator accepts the numbers", d.name.c_str());
            CHECK(ok, msg);
            if (!ok) continue;
            const Result r = fly(qp, rs);
            std::printf("        %-22s T/W %5.2f  hover %2.0f %%  flight time %4.1f min   height at 12 s %.2f m, worst tilt %.1f deg, wobble %.2f m\n",
                        d.name.c_str(), tw, drone_hover_percent(d.k), mins, r.height_at_12s, r.worst_tilt_deg, r.wobble);
            std::snprintf(msg, sizeof msg, "%s: thrust is between 1.5 and 15 times the weight", d.name.c_str());
            CHECK(tw > 1.5 && tw < 15, msg);
            std::snprintf(msg, sizeof msg, "%s: the hover flight time estimate is sensible (2 to 60 min)", d.name.c_str());
            if (d.k.batt_cells > 0) CHECK(mins > 2 && mins < 60, msg);
            std::snprintf(msg, sizeof msg, "%s: takes off and holds 5 m (within 0.35 m after 12 s)", d.name.c_str());
            CHECK(std::fabs(r.height_at_12s - 5.0) < 0.35, msg);
            std::snprintf(msg, sizeof msg, "%s: stays level (tilt under 25 deg) and never sinks back to the ground", d.name.c_str());
            CHECK(r.worst_tilt_deg < 25 && r.min_height > 0.5, msg);
            std::snprintf(msg, sizeof msg, "%s: holds still once there (wobble under 0.35 m)", d.name.c_str());
            CHECK(r.wobble < 0.35, msg);
        }
    }
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
