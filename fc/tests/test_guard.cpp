// test_guard: crashes and endless loops in typed code are caught and the flight goes on (piece 64c).
#include <chrono>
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
#include "plugin.h"
#include "run_setup.h"
#include "user_api.h"

struct Run { std::vector<double> trace;  double max_roll = 0, final_roll = 0;  const char* fault = nullptr;  double wall_s = 0; };

// Same 6 s flight as test_user_hooks: 20 m up, hover, lean 0.2 rad from 2 s to 3.5 s.
static Run fly(const QuadParams& qp, const RunSetup& rs, const Params& fp, const Flight::UserHooks* h) {
    const auto t0 = std::chrono::steady_clock::now();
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
        r.final_roll = to_euler(s.q).roll;
    }
    r.fault = f.user_fault();
    r.wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return r;
}
static double worst_diff(const Run& a, const Run& b) {
    double w = 0;
    if (a.trace.size() != b.trace.size()) return 1e9;
    for (size_t i = 0; i < a.trace.size(); ++i) w = std::fmax(w, std::fabs(a.trace[i] - b.trace[i]));
    return w;
}
static bool all_finite(const Run& r) { for (double v : r.trace) if (!std::isfinite(v)) return false;  return true; }
static bool has(const std::string& s, const char* w) { return s.find(w) != std::string::npos; }
static std::string read_file(const std::string& p) { std::ifstream f(p);  return std::string(std::istreambuf_iterator<char>(f), {}); }
static void write_file(const std::string& p, const std::string& t) { std::ofstream(p) << t; }
static Flight::UserHooks hooks_from(const plug::Sandbox& sb) {
    Flight::UserHooks h;  h.rate_reset = sb.rate_reset();  h.rate_update = sb.rate_update();  h.angle_reset = sb.angle_reset();  h.angle_update = sb.angle_update();
    return h;
}

int main() {
    std::puts("crash and endless-loop guard");
    const Cfg cfg(CFG_PATH);
    const QuadParams qp = QuadParams::from_cfg(cfg);
    const RunSetup rs = RunSetup::from_cfgs(cfg, Cfg(SIM_CFG_PATH));
    Params fp;
    fp.hover_throttle = hover_throttle(cfg, 2.0);
    fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;

    const std::string repo = REPO_DIR, inc = repo + "/libs";
    const std::string out = (std::filesystem::temp_directory_path() / "quadfc_guard_test").string();
    std::filesystem::remove_all(out);  std::filesystem::create_directories(out);
    int serial = 0;
    plug::Lib starter_lib, null_lib, div_lib, spin_lib, rec_lib, late_lib;
    auto load = [&](const std::string& src, plug::Lib& lib) { plug::BuildResult b = plug::build(src, out, inc, ++serial);  if (!b.ok) std::printf("%s\n", b.log.c_str());  return b.ok && lib.open(b.so_path); };
    const std::string head = "#include \"user_api.h\"\nextern \"C\" void rate_update(const UserRateIn*, UserRateOut* o) { o->push[0] = o->push[1] = o->push[2] = 0;\n";
    write_file(out + "/null_rate.cpp", head + "  *(volatile int*)0 = 1; }\n");
    write_file(out + "/div_rate.cpp", head + "  volatile int a = 7, z = 0; volatile int x = a / z; (void)x; }\n");
    write_file(out + "/spin_rate.cpp", head + "  volatile int x = 0; for (;;) x = x + 1; }\n");
    write_file(out + "/rec_rate.cpp", "#include \"user_api.h\"\nstatic int down(int n) { volatile char b[2048]; b[0] = (char)n; return down(n + 1) + b[n & 15]; }\nextern \"C\" void rate_update(const UserRateIn*, UserRateOut* o) { o->push[0] = (double)down(0); }\n");
    std::string late = read_file(repo + "/config/templates/rate_loop.cpp");   // the starter file, but the 800th call (2 s into the flight) crashes
    const std::string sig = "extern \"C\" void rate_update(const UserRateIn* in, UserRateOut* out) {\n";
    CHECK(late.find(sig) != std::string::npos, "the starter file has the line I want to add the crash after");
    late.replace(late.find(sig), sig.size(), sig + "    static int calls = 0;  if (++calls == 800) *(volatile int*)0 = 1;\n");
    write_file(out + "/late_rate.cpp", late);
    CHECK(load(repo + "/config/templates/rate_loop.cpp", starter_lib) && load(out + "/null_rate.cpp", null_lib) && load(out + "/div_rate.cpp", div_lib)
          && load(out + "/spin_rate.cpp", spin_lib) && load(out + "/rec_rate.cpp", rec_lib) && load(out + "/late_rate.cpp", late_lib), "the starter file and five broken files compile (the compiler may warn about the endless recursion; that is fine)");
    if (g_fail) return 1;

    plug::Sandbox& sb = plug::Sandbox::instance();
    auto set_rate = [&](plug::Lib& l) { plug::Sandbox::Fns f;  f.rate_update = l.sym<UserRateUpdateFn>("rate_update");  f.rate_reset = l.sym<UserResetFn>("rate_reset");  sb.set(f); };
    const UserRateIn in{{1, 0, 0}, {0, 0, 0}, 0.01};
    struct Case { plug::Lib* lib;  const char* word;  const char* what; } cases[] = {
        {&null_lib, "segmentation", "a null pointer write"}, {&div_lib, "divided by zero", "an integer divided by zero"},
        {&spin_lib, "endless loop", "an endless loop"}, {&rec_lib, "segmentation", "a runaway recursion (the stack runs full)"}};
    for (const Case& c : cases) {
        set_rate(*c.lib);
        UserRateOut o{{0, 0, 0}};
        const auto t0 = std::chrono::steady_clock::now();
        sb.rate_update()(&in, &o);
        const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("        (%s: stopped after %.3f s, \"%s\")\n", c.what, took, sb.fault_text().c_str());
        CHECK(sb.faulted() && has(sb.fault_text(), c.word) && has(sb.fault_text(), "rate_update") && std::isnan(o.push[0]) && took < 0.5, (std::string(c.what) + ": caught within 0.5 s, named in words, output is NaN").c_str());
        o = UserRateOut{{0, 0, 0}};  sb.rate_update()(&in, &o);
        CHECK(std::isnan(o.push[0]), "...and a second call does not run the broken code again");
    }
    set_rate(starter_lib);
    UserRateOut ok{};  sb.rate_update()(&in, &ok);
    CHECK(!sb.faulted() && std::fabs(ok.push[0] - 0.0306) < 1e-9, "set() clears the fault, and the good starter file works again after four crashes (push 0.0306)");
    int survived = 0;
    for (int k = 0; k < 50; ++k) { set_rate(null_lib);  UserRateOut o{};  sb.rate_update()(&in, &o);  survived += sb.faulted(); }
    CHECK(survived == 50, "50 crashes in a row, all caught, the program is still here");

    // ---- whole flights ----
    const Run base = fly(qp, rs, fp, nullptr);
    set_rate(starter_lib);  Flight::UserHooks h = hooks_from(sb);
    const Run good = fly(qp, rs, fp, &h);
    std::printf("        (flight of 2400 steps: built-in %.3f s, starter file under the guard %.3f s)\n", base.wall_s, good.wall_s);
    CHECK(!sb.faulted() && !good.fault && worst_diff(base, good) < 1e-9, "the guard changes nothing: the starter file under the guard flies exactly the built-in path");

    set_rate(null_lib);  h = hooks_from(sb);
    const Run c1 = fly(qp, rs, fp, &h);
    CHECK(sb.faulted() && c1.fault && all_finite(c1) && worst_diff(base, c1) < 1e-9, "a rate loop that crashes at once: the flight is the built-in flight from the first step");

    set_rate(late_lib);  h = hooks_from(sb);
    const Run c2 = fly(qp, rs, fp, &h);
    std::printf("        (crash at 2.0 s: \"%s\")\n", sb.fault_text().c_str());
    CHECK(sb.faulted() && has(sb.fault_text(), "segmentation") && c2.fault && all_finite(c2), "a crash in the middle of the flight (2.0 s) is caught and named");
    CHECK(c2.max_roll > 0.15 && std::fabs(c2.final_roll) < 0.05, "the drone still makes the lean and levels out again afterwards (final roll under 0.05 rad)");

    set_rate(spin_lib);  h = hooks_from(sb);
    const Run c3 = fly(qp, rs, fp, &h);
    CHECK(sb.faulted() && has(sb.fault_text(), "endless loop") && all_finite(c3) && worst_diff(base, c3) < 1e-9 && c3.wall_s < 2.0, "an endless loop in the first step is stopped, and the whole flight still finishes quickly");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
