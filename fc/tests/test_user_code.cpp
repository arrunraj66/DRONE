// test_user_code: the manager behind the editor page (piece 64d): files, build, failed build, switching a block off.
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>
#include "cfg.h"
#include "check.h"
#include "flight.h"
#include "hal_sim.h"
#include "run_setup.h"
#include "user_code.h"

static std::vector<double> fly(const QuadParams& qp, const RunSetup& rs, const Params& fp, const Flight::UserHooks* h) {
    HalSim hal(qp, rs);  hal.sim().s.pos = {0, 0, -20};  hal.sim().set_motor_speed_to(fp.hover_throttle);
    Flight f(fp);  if (h) f.set_user_hooks(*h);
    std::vector<double> tr;
    for (int k = 0; k < 1600; ++k) {                      // 4 s, a lean of 0.2 rad from 1 s to 2.5 s
        const double t = k / 400.0;
        f.set_attitude_target(fp.hover_throttle, (t >= 1.0 && t < 2.5) ? 0.2 : 0.0, 0, 0);
        hal.tick();  f.step(hal);
        const auto& s = hal.sim().s;
        for (double v : {s.pos.z, s.q.w, s.q.x, s.q.y}) tr.push_back(v);
    }
    return tr;
}
static double diff(const std::vector<double>& a, const std::vector<double>& b) {
    double w = 0;  for (size_t i = 0; i < a.size() && i < b.size(); ++i) w = std::fmax(w, std::fabs(a[i] - b[i]));  return w;
}
static bool has(const std::string& s, const char* w) { return s.find(w) != std::string::npos; }
static std::string read_file(const std::string& p) { std::ifstream f(p);  return std::string(std::istreambuf_iterator<char>(f), {}); }

int main() {
    std::puts("code editor manager");
    const Cfg cfg(CFG_PATH);
    const QuadParams qp = QuadParams::from_cfg(cfg);
    const RunSetup rs = RunSetup::from_cfgs(cfg, Cfg(SIM_CFG_PATH));
    Params fp;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);  fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;
    const std::string repo = REPO_DIR, dir = (std::filesystem::temp_directory_path() / "quadfc_usercode_test").string();
    std::filesystem::remove_all(dir);

    usercode::Editor ed(repo, dir);
    ed.load_all();
    const std::string tpl = read_file(repo + "/config/templates/rate_loop.cpp");
    CHECK(!tpl.empty() && ed.blocks[0].text == tpl && read_file(dir + "/rate_loop.cpp") == tpl && ed.blocks[1].text == read_file(repo + "/config/templates/angle_loop.cpp"),
          "the first start copies both starter files into the user folder");
    CHECK(ed.build(0) && ed.build(1) && has(ed.blocks[0].status, "built in") && !ed.edited_since_build(0), "both starter files build");
    const std::vector<double> base = fly(qp, rs, fp, nullptr);
    Flight::UserHooks h = ed.hooks<Flight::UserHooks>();
    CHECK(h.rate_update && h.angle_update && diff(base, fly(qp, rs, fp, &h)) < 1e-9, "flying them gives exactly the built-in flight");

    std::string& t = ed.blocks[0].text;                    // a typing mistake on line 4 + 1
    const size_t at = t.find("#include \"user_api.h\"\n") + 22;
    t.insert(at, "int broken = ;\n");
    int bad_line = 1;  for (size_t k = 0; k < at; ++k) bad_line += t[k] == '\n';
    CHECK(ed.edited_since_build(0), "typing marks the block as edited since the build");
    CHECK(!ed.build(0) && !ed.blocks[0].last_ok && !ed.blocks[0].diags.empty() && ed.blocks[0].diags[0].error && ed.blocks[0].diags[0].line == bad_line, "a syntax error: the build fails and names the right line");
    std::printf("        (%s)\n", ed.blocks[0].status.c_str());
    h = ed.hooks<Flight::UserHooks>();
    CHECK(has(ed.blocks[0].status, "still flying") && h.rate_update && diff(base, fly(qp, rs, fp, &h)) < 1e-9, "...and the last good build keeps flying");

    t = tpl;
    const std::string head = "extern \"C\" void rate_update(const UserRateIn* in, UserRateOut* out) {\n";
    t.replace(t.find(head), head.size(), head + "    out->push[0] = out->push[1] = out->push[2] = 0;  if (in) return;\n");
    CHECK(ed.build(0) && ed.blocks[0].last_ok, "a fixed file builds again");
    h = ed.hooks<Flight::UserHooks>();
    CHECK(diff(base, fly(qp, rs, fp, &h)) > 1e-3, "and now the drone flies the new code (a loop that pushes nothing is not the built-in flight)");

    CHECK(ed.save(0), "save writes the file");
    usercode::Editor ed2(repo, dir);  ed2.load_all();
    CHECK(ed2.blocks[0].text == t && ed2.blocks[0].text != tpl, "a new start finds your edited file again, not the starter");
    ed2.reset_to_template(0);
    CHECK(ed2.blocks[0].text == tpl && read_file(dir + "/rate_loop.cpp") == t, "reset-to-starter changes the box only; the saved file stays until you save");

    ed.set_on(0, false);
    h = ed.hooks<Flight::UserHooks>();
    CHECK(!h.rate_update && h.angle_update && diff(base, fly(qp, rs, fp, &h)) < 1e-9, "a block switched off flies the built-in loop (the other block stays on)");
    ed.set_on(0, true);

    ed.blocks[1].text = "#include \"user_api.h\"\n";
    CHECK(ed.build(1) && has(ed.blocks[1].status, "no angle_update"), "a file without the function builds, and the page can say the built-in loop stays in use");
    CHECK(!ed.hooks<Flight::UserHooks>().angle_update, "...no angle hook is given to the flight");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
