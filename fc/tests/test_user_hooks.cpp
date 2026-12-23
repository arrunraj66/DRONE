// test_user_hooks: typed code inside the flight loop (piece 64b). Same flight, built-in loops against the starter files, step by step.
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>
#include "cfg.h"
#include "check.h"
#include "flight.h"
#include "hal_sim.h"
#include "plugin.h"
#include "run_setup.h"
#include "user_api.h"

struct Run { std::vector<double> trace;  double max_roll = 0;  const char* fault = nullptr;  bool rate_on = false, angle_on = false; };

// 6 s of flight, 400 control steps a second. Starts 20 m up with the motors already turning at the hover command, hovers, and from 2 s to 3.5 s is told to lean 0.2 rad (11 degrees).
static Run fly(const QuadParams& qp, const RunSetup& rs, const Params& fp, const Flight::UserHooks* h) {
    HalSim hal(qp, rs);  hal.sim().s.pos = {0, 0, -20};  hal.sim().set_motor_speed_to(fp.hover_throttle);
    Flight f(fp);  if (h) f.set_user_hooks(*h);
    Run r;
    for (int k = 0; k < 2400; ++k) {
        const double t = k / 400.0;
        f.set_attitude_target(fp.hover_throttle, (t >= 2.0 && t < 3.5) ? 0.2 : 0.0, 0, 0);
        hal.tick();  f.step(hal);
        const auto& s = hal.sim().s;
        for (double v : {s.pos.x, s.pos.y, s.pos.z, s.vel.x, s.vel.y, s.vel.z, s.q.w, s.q.x, s.q.y, s.q.z}) r.trace.push_back(v);
        r.max_roll = std::fmax(r.max_roll, std::fabs(to_euler(s.q).roll));
    }
    r.fault = f.user_fault();  r.rate_on = f.user_rate_active();  r.angle_on = f.user_angle_active();
    return r;
}
static double worst_diff(const Run& a, const Run& b) {
    double w = 0;
    if (a.trace.size() != b.trace.size()) return 1e9;
    for (size_t i = 0; i < a.trace.size(); ++i) w = std::fmax(w, std::fabs(a.trace[i] - b.trace[i]));
    return w;
}
static bool all_finite(const Run& r) { for (double v : r.trace) if (!std::isfinite(v)) return false;  return true; }
static bool says(const char* s, const char* word) { return s && std::string(s).find(word) != std::string::npos; }
static void write_file(const std::string& p, const std::string& t) { std::ofstream(p) << t; }

int main() {
    std::puts("typed code in the flight loop");
    const Cfg cfg(CFG_PATH);
    const QuadParams qp = QuadParams::from_cfg(cfg);
    const RunSetup rs = RunSetup::from_cfgs(cfg, Cfg(SIM_CFG_PATH));
    Params fp;
    fp.hover_throttle = hover_throttle(cfg, 2.0);
    fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;

    const std::string repo = REPO_DIR, inc = repo + "/libs";
    const std::string out = (std::filesystem::temp_directory_path() / "quadfc_hooks_test").string();
    std::filesystem::remove_all(out);
    int serial = 0;
    auto load = [&](const std::string& src, plug::Lib& lib) { plug::BuildResult b = plug::build(src, out, inc, ++serial);  if (!b.ok) std::printf("%s\n", b.log.c_str());  return b.ok && lib.open(b.so_path); };
    plug::Lib rate_lib, angle_lib, zero_lib, nan_lib, big_lib;
    CHECK(load(repo + "/config/templates/rate_loop.cpp", rate_lib) && load(repo + "/config/templates/angle_loop.cpp", angle_lib), "the two starter files compile and load");
    write_file(out + "/zero_rate.cpp", "#include \"user_api.h\"\nextern \"C\" void rate_update(const UserRateIn*, UserRateOut* o) { o->push[0] = o->push[1] = o->push[2] = 0; }\n");
    write_file(out + "/nan_rate.cpp", "#include \"user_api.h\"\nextern \"C\" void rate_update(const UserRateIn*, UserRateOut* o) { o->push[0] = __builtin_nan(\"\"); o->push[1] = 0; o->push[2] = 0; }\n");
    write_file(out + "/big_angle.cpp", "#include \"user_api.h\"\nextern \"C\" void angle_update(const UserAngleIn*, UserAngleOut* o) { o->rate[0] = 100; o->rate[1] = 0; o->rate[2] = 0; }\n");
    CHECK(load(out + "/zero_rate.cpp", zero_lib) && load(out + "/nan_rate.cpp", nan_lib) && load(out + "/big_angle.cpp", big_lib), "three test files compile and load: pushes of zero, a NaN push, and an angle rate of 100 rad/s");

    Flight::UserHooks starter;
    starter.rate_reset = rate_lib.sym<UserResetFn>("rate_reset");  starter.rate_update = rate_lib.sym<UserRateUpdateFn>("rate_update");
    starter.angle_reset = angle_lib.sym<UserResetFn>("angle_reset");  starter.angle_update = angle_lib.sym<UserAngleUpdateFn>("angle_update");
    Flight::UserHooks zero;  zero.rate_update = zero_lib.sym<UserRateUpdateFn>("rate_update");
    Flight::UserHooks nanh;  nanh.rate_update = nan_lib.sym<UserRateUpdateFn>("rate_update");
    Flight::UserHooks big;   big.angle_update = big_lib.sym<UserAngleUpdateFn>("angle_update");

    const Run base = fly(qp, rs, fp, nullptr), again = fly(qp, rs, fp, nullptr);
    std::printf("        (built-in loops: the lean reached %.3f rad of the 0.2 asked for)\n", base.max_roll);
    CHECK(base.max_roll > 0.15 && all_finite(base), "the test flight really leans (over 0.15 rad) and stays finite");
    CHECK(worst_diff(base, again) == 0, "the same flight twice gives exactly the same numbers (so a difference below can only come from the typed code)");

    const Run st = fly(qp, rs, fp, &starter);
    CHECK(st.rate_on && st.angle_on && !st.fault, "with the starter files both typed loops are running and nothing went wrong");
    std::printf("        (starter files against built-in: worst difference %.3g over 2400 steps)\n", worst_diff(base, st));
    CHECK(worst_diff(base, st) < 1e-9, "starter files fly the same path as the built-in loops, 2400 steps, difference under 1e-9");

    const Run zr = fly(qp, rs, fp, &zero);
    CHECK(!zr.fault && worst_diff(base, zr) > 0.01, "a rate loop that pushes nothing makes a clearly different flight (the typed code is really the one running)");

    const Run nr = fly(qp, rs, fp, &nanh);
    CHECK(says(nr.fault, "rate loop") && !nr.rate_on, "a NaN push switches typed code off and says it was the rate loop");
    CHECK(all_finite(nr) && worst_diff(base, nr) < 1e-9, "...and the flight is the built-in flight from then on");
    const Run br = fly(qp, rs, fp, &big);
    CHECK(says(br.fault, "angle loop") && all_finite(br) && worst_diff(base, br) < 1e-9, "an angle rate of 100 rad/s is refused, says it was the angle loop, and the built-in loop flies on");

    { // new functions clear a fault, empty hooks switch typed code off
        HalSim hal(qp, rs);  hal.sim().s.pos = {0, 0, -20};  hal.sim().set_motor_speed_to(fp.hover_throttle);
        Flight f(fp);  f.set_user_hooks(nanh);
        for (int k = 0; k < 20; ++k) { f.set_attitude_target(fp.hover_throttle, 0, 0, 0);  hal.tick();  f.step(hal); }
        CHECK(f.user_fault() != nullptr && f.user_serial() == 1, "after the bad push the fault is set (hooks given once so far)");
        f.set_user_hooks(starter);
        CHECK(f.user_fault() == nullptr && f.user_rate_active() && f.user_angle_active() && f.user_serial() == 2, "giving new functions clears the fault and counts up");
        f.set_user_hooks(Flight::UserHooks{});
        CHECK(!f.user_rate_active() && !f.user_angle_active() && f.user_serial() == 3, "giving none switches typed code off");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
