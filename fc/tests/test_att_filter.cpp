// test_att_filter: a typed attitude filter (a Kalman filter) inside the flight code (piece 64f). The drone's gyro has a bias, so the
// gyro-only estimate drifts; a filter that also uses the accelerometer and compass should hold the real attitude.
#include <chrono>
#include <cstring>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>
#include "cfg.h"
#include "check.h"
#include "flight.h"
#include "guard.h"
#include "hal_sim.h"
#include "run_setup.h"
#include "user_code.h"

struct Run { double tilt_max = 0, yaw_max = 0, tilt_end = 0, roll_max = 0;  const char* fault = nullptr;  bool att_active_end = false;  bool finite = true;  double sig_roll = -1;  int dbg_n = 0; };

static double to_deg(double r) { return r * 180.0 / 3.14159265358979; }
// 12 s of flight at 20 m: hover, then roll and pitch moves of up to 15 degrees. Errors are measured from 3 s on, against the simulator's true attitude.
static Run fly(const QuadParams& qp, const RunSetup& rs, const Params& fp, const Flight::UserHooks* h, double seconds = 20.0) {
    HalSim hal(qp, rs);  hal.sim().s.pos = {0, 0, -20};  hal.sim().set_motor_speed_to(fp.hover_throttle);
    hal.enable_gps(GpsParams::from_cfg(Cfg(SIM_CFG_PATH)), gps_rate_from_cfg(Cfg(CFG_PATH)), rs.seed);
    Flight f(fp);  if (h) f.set_user_hooks(*h);
    Run r;
    const int n = (int)(seconds * 400);
    for (int k = 0; k < n; ++k) {
        const double t = k / 400.0;
        const double roll = (t > 3 && t < 5) ? 0.26 : (t > 7 && t < 9) ? -0.2 : 0.0, pitch = (t > 4 && t < 6) ? -0.17 : (t > 9 && t < 11) ? 0.26 : 0.0;
        f.set_attitude_target(fp.hover_throttle, roll, pitch, 0);
        hal.tick();  f.step(hal);
        const Quat qt = hal.sim().s.q, qe = f.attitude();
        if (!std::isfinite(qt.w + qt.x + qt.y + qt.z + qe.w + qe.x + qe.y + qe.z)) { r.finite = false;  break; }
        const Vec3 ut = rotate_inverse(qt, Vec3{0, 0, -1}), ue = rotate_inverse(qe, Vec3{0, 0, -1});
        const double dot = std::fmax(-1.0, std::fmin(1.0, ut.x * ue.x + ut.y * ue.y + ut.z * ue.z));
        const double tilt = to_deg(std::acos(dot)), yaw = std::fabs(to_deg(std::remainder(to_euler(qe).yaw - to_euler(qt).yaw, 6.283185307179586)));
        r.roll_max = std::fmax(r.roll_max, std::fabs(to_deg(to_euler(qt).roll)));
        if (t >= 3.0) { r.tilt_max = std::fmax(r.tilt_max, tilt);  r.yaw_max = std::fmax(r.yaw_max, yaw); }
        r.tilt_end = tilt;
    }
    r.fault = f.user_fault();  r.att_active_end = f.user_att_active();
    return r;
}
static std::string read_file(const std::string& p) { std::ifstream f(p);  return std::string(std::istreambuf_iterator<char>(f), {}); }
static void show(const char* who, const Run& r) {
    std::printf("        %-14s tilt error: worst %.2f deg, at the end %.2f deg   yaw error worst %.2f deg   biggest real roll %.1f deg   typed filter in use at the end: %s\n",
                who, r.tilt_max, r.tilt_end, r.yaw_max, r.roll_max, r.att_active_end ? "yes" : "no");
}

int main() {
    std::puts("typed attitude filter");
    const Cfg cfg(CFG_PATH);
    const QuadParams qp = QuadParams::from_cfg(cfg);
    RunSetup rs = RunSetup::from_cfgs(cfg, Cfg(SIM_CFG_PATH));
    rs.sensors.gyro_bias_sigma = 0.01;                    // a poor gyro: about 0.6 degrees per second of constant error, picked once per run
    Params fp;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);  fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;   // gyro-only, as the viewer flies
    fp.mag_mount = rs.mag_mount;

    const std::string repo = REPO_DIR, dir = (std::filesystem::temp_directory_path() / "quadfc_att_test").string();
    std::filesystem::remove_all(dir);
    usercode::Editor ed(repo, dir);  ed.load_all();
    CHECK(ed.blocks.size() == 3 && ed.blocks[2].text == read_file(repo + "/config/templates/attitude_filter.cpp") && !ed.blocks[2].text.empty(), "the third block starts from the Kalman starter file");
    auto hooks = [&] { return ed.hooks<Flight::UserHooks>(); };

    const Run base = fly(qp, rs, fp, nullptr);
    show("gyro only", base);
    CHECK(base.finite && base.tilt_max > 2.0, "with a poor gyro the built-in gyro-only estimate drifts by more than 2 degrees");

    CHECK(ed.build(2), "the Kalman starter builds");
    Flight::UserHooks h = hooks();
    const Run kal = fly(qp, rs, fp, &h);
    show("Kalman", kal);
    double d[8] = {0};
    const int dn = plug::Sandbox::instance().debug_numbers(d, 8);
    std::printf("        (the filter's own numbers at the end: roll sigma %.2f deg, pitch sigma %.2f deg, yaw sigma %.2f deg, gyro bias guesses %.4f %.4f %.4f rad/s)\n", d[0], d[1], d[2], d[3], d[4], d[5]);
    CHECK(kal.finite && !kal.fault && kal.att_active_end && kal.roll_max < 40, "the Kalman starter flies the whole run, in charge of the attitude, with no fault");
    CHECK(kal.tilt_end < base.tilt_end && kal.tilt_end < 2.0, "at the end its tilt error is smaller than the gyro-only one and under 2 degrees: the gyro bias has been learned");
    CHECK(dn == 6 && d[0] > 0 && d[0] < 10 && std::fabs(d[3]) < 0.05, "att_debug hands over 6 sensible numbers (the filter's uncertainty and bias guesses)");

    ed.blocks[2].text = read_file(repo + "/config/templates/attitude_complementary.cpp");
    CHECK(ed.build(2), "the complementary-filter example builds");
    h = hooks();
    const Run comp = fly(qp, rs, fp, &h);
    show("complementary", comp);
    CHECK(comp.finite && !comp.fault && comp.att_active_end && comp.roll_max < 40, "...and it flies the whole run too");

    ed.blocks[2].text = read_file(repo + "/config/templates/attitude_filter.cpp");
    const std::string tpl = ed.blocks[2].text;
    auto sub = [&](const char* a, const char* b) { const size_t p = ed.blocks[2].text.find(a);  if (p == std::string::npos) { CHECK(false, "the starter text has the piece I want to change");  return; }  ed.blocks[2].text.replace(p, std::strlen(a), b); };
    sub("ACC_SIGMA  = 0.3;", "ACC_SIGMA  = 0.02;");  sub("ACC_LASTS_S = 2.0;", "ACC_LASTS_S = 0.01;");
    CHECK(ed.build(2), "a Kalman filter that trusts the accelerometer fully builds");
    h = hooks();
    const Run naive = fly(qp, rs, fp, &h);
    show("trusts accel", naive);
    CHECK(naive.tilt_max > 2 * kal.tilt_max || naive.roll_max > 40 || naive.tilt_max > 20, "...and in flight it is much worse: the accelerometer feels only the thrust, so it reads level in every bank");

    ed.blocks[2].text = "#include \"user_api.h\"\nextern \"C\" void att_update(const UserAttIn*, UserAttOut* o) { o->q[0] = 0; o->q[1] = 0; o->q[2] = 0; o->q[3] = 0; }\n";
    CHECK(ed.build(2), "a filter that answers with an empty quaternion builds");
    h = hooks();
    const Run zero = fly(qp, rs, fp, &h);
    show("empty answer", zero);
    CHECK(zero.fault && std::string(zero.fault).find("attitude filter") != std::string::npos && !zero.att_active_end && zero.finite && std::fabs(zero.tilt_end - base.tilt_end) < 1e-6,
          "...is switched off and named, and the built-in estimator carries on exactly as if it had never been there");

    ed.blocks[2].text = "#include \"user_api.h\"\nextern \"C\" void att_update(const UserAttIn*, UserAttOut* o) { o->q[0] = 1; *(volatile int*)0 = 1; }\n";
    CHECK(ed.build(2), "a filter that crashes builds");
    h = hooks();
    const Run crash = fly(qp, rs, fp, &h);
    show("crashing", crash);
    CHECK(crash.fault && plug::Sandbox::instance().faulted() && plug::Sandbox::instance().fault_text().find("att_update") != std::string::npos && crash.finite && std::fabs(crash.tilt_end - base.tilt_end) < 1e-6,
          "...the crash is caught and named, and the flight is the built-in one");
    ed.blocks[2].on = false;  ed.apply();
    h = hooks();
    CHECK(!h.att_update && !h.att_reset, "a switched-off block gives no filter to the flight code");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
