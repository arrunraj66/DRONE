// test_plugin: compile and load typed code (piece 64a). The two starter files must behave exactly like the built-in loops.
#include <cmath>
#include <filesystem>
#include <fstream>
#include "attitude.h"
#include "attitude_ctrl.h"
#include "check.h"
#include "plugin.h"
#include "quat.h"
#include "rate.h"
#include "user_api.h"

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
static void write_file(const std::string& path, const std::string& text) { std::ofstream(path) << text; }

int main() {
    std::puts("typed code: compile, load, and match the built-in loops");
    const std::string repo = REPO_DIR, inc = repo + "/libs";
    const std::string out = (std::filesystem::temp_directory_path() / "quadfc_plugin_test").string();
    std::filesystem::remove_all(out);

    // ---- the rate starter file ----
    plug::BuildResult br = plug::build(repo + "/config/templates/rate_loop.cpp", out, inc, 1);
    CHECK(br.ok, "the rate starter file compiles");
    if (!br.ok) std::printf("%s\n", br.log.c_str());
    std::printf("        (g++ took %.2f s)\n", br.seconds);
    plug::Lib rl;  std::string err;
    CHECK(rl.open(br.so_path, &err), "...and loads");
    auto rate_update = rl.sym<UserRateUpdateFn>("rate_update");
    auto rate_reset = rl.sym<UserResetFn>("rate_reset");
    CHECK(rate_update && rate_reset, "both rate functions are found by name");
    if (!rate_update || !rate_reset) return 1;
    rate_reset();
    UserRateIn in{{1, 0, 0}, {0, 0, 0}, 0.01};  UserRateOut o{};
    rate_update(&in, &o);   // by hand: gap 1, I = 0.06 x 1 x 0.01 = 0.0006, push = 0.03 x 1 + 0.0006
    CHECK(near(o.push[0], 0.0306, 1e-12) && near(o.push[1], 0, 1e-12) && near(o.push[2], 0, 1e-12), "by hand: gap 1 rad/s for 0.01 s gives a push of 0.0306 on roll only");

    RateController built_in;  rate_reset();
    double worst = 0;
    for (int k = 0; k < 400; ++k) {              // big, slow-changing gaps, so the I part reaches its cap and stays there
        const double a = 0.05 * k;
        in = UserRateIn{{3 + 2 * std::sin(a), -4 + 2 * std::cos(0.6 * a), std::sin(2 * a)}, {0.5 * std::sin(0.7 * a), 0, 0.3 * std::cos(a)}, 0.01};
        rate_update(&in, &o);
        const Vec3 b = built_in.update(Vec3{in.target[0], in.target[1], in.target[2]}, Vec3{in.gyro[0], in.gyro[1], in.gyro[2]}, in.dt);
        worst = std::fmax(worst, std::fmax(std::fabs(o.push[0] - b.x), std::fmax(std::fabs(o.push[1] - b.y), std::fabs(o.push[2] - b.z))));
    }
    CHECK(near(built_in.integrator().x, 0.10, 1e-12) && near(built_in.integrator().y, -0.10, 1e-12), "the signals were big enough to push the I part to its cap, both up (roll) and down (pitch)");
    CHECK(worst < 1e-12, "400 steps against the built-in rate loop, caps reached: same push, difference under 1e-12");
    rate_reset();  RateController fresh;
    in = UserRateIn{{0.4, -0.2, 0.1}, {0, 0, 0}, 0.01};  rate_update(&in, &o);
    const Vec3 f = fresh.update(Vec3{0.4, -0.2, 0.1}, Vec3{}, 0.01);
    CHECK(near(o.push[0], f.x, 1e-12) && near(o.push[2], f.z, 1e-12), "after rate_reset() it starts again like a fresh controller");

    // ---- the angle starter file ----
    plug::BuildResult ba = plug::build(repo + "/config/templates/angle_loop.cpp", out, inc, 1);
    CHECK(ba.ok, "the angle starter file compiles");
    if (!ba.ok) std::printf("%s\n", ba.log.c_str());
    plug::Lib al;  al.open(ba.so_path, &err);
    auto angle_update = al.sym<UserAngleUpdateFn>("angle_update");
    CHECK(angle_update != nullptr, "angle_update is found by name");
    if (!angle_update) return 1;
    UserAngleIn ai{{0.1, -0.2, 1.0}, 0.01};  UserAngleOut ao{};
    angle_update(&ai, &ao);   // by hand: 5 x 0.1 = 0.5; 5 x -0.2 = -1.0; 2 x 1.0 = 2.0 but the yaw limit is 1.5
    CHECK(near(ao.rate[0], 0.5, 1e-12) && near(ao.rate[1], -1.0, 1e-12) && near(ao.rate[2], 1.5, 1e-12), "by hand: errors 0.1, -0.2, 1.0 give 0.5, -1.0 and 1.5 (yaw is limited)");
    const AttitudeController att;
    worst = 0;
    for (int k = 0; k < 50; ++k) {
        const Quat qe = from_euler(0.03 * k, -0.02 * k, 0.07 * k), qt = from_euler(0.9 - 0.04 * k, 0.5 * std::sin(0.3 * k), -1.0 + 0.1 * k);
        const Vec3 e = attitude_error(qe, qt), b = att.update(qe, qt);
        ai = UserAngleIn{{e.x, e.y, e.z}, 0.01};  angle_update(&ai, &ao);
        worst = std::fmax(worst, std::fmax(std::fabs(ao.rate[0] - b.x), std::fmax(std::fabs(ao.rate[1] - b.y), std::fabs(ao.rate[2] - b.z))));
    }
    CHECK(worst < 1e-12, "50 attitude pairs against the built-in angle loop: same turning rates, difference under 1e-12");

    // ---- files with problems ----
    write_file(out + "/broken.cpp", "#include \"user_api.h\"\nstatic double a;\nint broken = ;\n");
    plug::BuildResult bb = plug::build(out + "/broken.cpp", out, inc, 1);
    CHECK(!bb.ok && !bb.diags.empty() && bb.diags[0].error && bb.diags[0].line == 3 && bb.diags[0].col > 0, "a typo on line 3 fails, and the message names line 3 and a column");
    write_file(out + "/warny.cpp", "#include \"user_api.h\"\nextern \"C\" void rate_reset() { int unused = 5; }\n");
    plug::BuildResult bw = plug::build(out + "/warny.cpp", out, inc, 1);
    bool has_warning = false;  for (auto& d : bw.diags) has_warning |= !d.error;
    CHECK(bw.ok && has_warning, "an unused variable compiles but is reported as a warning, not an error");
    plug::Lib wl;  wl.open(bw.so_path);
    CHECK(wl.sym<UserResetFn>("rate_reset") != nullptr && wl.sym<UserRateUpdateFn>("rate_update") == nullptr, "a function the file does not have is not found (so the built-in one would keep running)");
    plug::BuildResult b2 = plug::build(repo + "/config/templates/rate_loop.cpp", out, inc, 2);
    CHECK(b2.ok && b2.so_path != br.so_path, "a second build gets its own file name (the system would hand back the old code under the old name)");
    CHECK(!plug::Lib().open(out + "/missing.so"), "opening a library that is not there fails cleanly");

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
