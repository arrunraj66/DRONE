// test_score: the three graded tests (piece 64e): a good loop passes, a useless one, a shaky one and a crashing one do not.
#include <chrono>
#include <cstring>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include "cfg.h"
#include "check.h"
#include "score.h"
#include "user_code.h"

static bool has(const std::string& s, const char* w) { return s.find(w) != std::string::npos; }
static void show(const char* who, const score::One& o, const score::Verdict& v) {
    std::printf("        %-10s step: rise %.2f s, over %.1f %%, settle %.2f s, end err %.2f deg [%s]   kick: peak %.1f deg, back in %.2f s [%s]   noise: tilt %.2f deg, twitch %.5f [%s]\n",
                who, o.step.rise_s, o.step.overshoot_pct, o.step.settle_s, o.step.final_err, v.step ? "PASS" : "fail", o.kick_peak_deg, o.kick_back_s, v.kick ? "PASS" : "fail",
                o.noise_rms_deg, o.noise_jitter, v.noise ? "PASS" : "fail");
}

int main() {
    std::puts("scored tests");
    const Cfg cfg(CFG_PATH);
    const QuadParams qp = QuadParams::from_cfg(cfg);
    RunSetup noisy = RunSetup::from_cfgs(cfg, Cfg(SIM_CFG_PATH));
    RunSetup clean = noisy;  clean.sensors = SensorParams{};
    Params fp;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);  fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;
    const score::Limits L;

    const auto t0 = std::chrono::steady_clock::now();
    const score::One ref = score::evaluate(qp, clean, noisy, fp, nullptr);
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const score::Verdict vref = score::judge(ref, ref, L);
    show("built-in", ref, vref);
    CHECK(ref.finite && !ref.any_fault() && ref.step.ok && ref.step_tr.t.size() > 300 && ref.kick_tr.t.size() > 300, "the built-in loops run all three tests and record graphs");
    CHECK(vref.all(), "the built-in loops pass every test (so the limits are not set impossibly hard)");
    CHECK(took < 2.0, "all three tests take under 2 s");
    const score::One again = score::evaluate(qp, clean, noisy, fp, nullptr);
    CHECK(again.step.overshoot_pct == ref.step.overshoot_pct && again.kick_peak_deg == ref.kick_peak_deg && again.noise_rms_deg == ref.noise_rms_deg, "the same run twice gives the same numbers (same random seed)");

    const std::string dir = (std::filesystem::temp_directory_path() / "quadfc_score_test").string(), repo = REPO_DIR;
    std::filesystem::remove_all(dir);
    usercode::Editor ed(repo, dir);  ed.load_all();
    CHECK(ed.build(0) && ed.build(1), "the starter files build");
    auto run = [&](const char* who) {
        const Flight::UserHooks h = ed.hooks<Flight::UserHooks>();
        const score::One o = score::evaluate(qp, clean, noisy, fp, &h, [&] { ed.apply(); });
        const score::Verdict v = score::judge(o, ref, L);
        show(who, o, v);
        return std::make_pair(o, v);
    };
    auto [st, vst] = run("starter");
    CHECK(vst.all() && st.step.overshoot_pct == ref.step.overshoot_pct && st.kick_peak_deg == ref.kick_peak_deg && st.noise_rms_deg == ref.noise_rms_deg && st.noise_jitter == ref.noise_jitter,
          "the starter files score exactly like the built-in loops");

    auto with = [&](const char* from, const char* to) {       // the rate loop with one piece of its text changed
        std::string t = ed.blocks[0].text;  const size_t at = t.find(from);
        if (at == std::string::npos) { CHECK(false, "the starter text has the piece I want to change");  return; }
        t.replace(at, std::strlen(from), to);  ed.blocks[0].text = t;
    };
    const std::string tpl = ed.blocks[0].text;
    with("{0.03, 0.03, 0.20}", "{0, 0, 0}");  with("{0.06, 0.06, 0.20}", "{0, 0, 0}");
    CHECK(ed.build(0), "a rate loop with all gains zero builds");
    auto [zero, vz] = run("no gains");
    CHECK(!vz.step && !vz.kick && !vz.all(), "...and fails the step and the kick (a loop that does nothing cannot hold the drone)");

    ed.blocks[0].text = tpl;  with("{0.03, 0.03, 0.20}", "{0.3, 0.3, 0.20}");
    CHECK(ed.build(0), "a rate loop with 10 times the roll and pitch P builds");
    auto [mid, vm] = run("10 x P");
    CHECK(vm.all() && !mid.any_fault(), "...and still passes: this drone is not sensitive to the rate P");
    ed.blocks[0].text = tpl;  with("{0.03, 0.03, 0.20}", "{1.0, 1.0, 0.20}");
    CHECK(ed.build(0), "a rate loop with 33 times the roll and pitch P builds");
    auto [hot, vh] = run("33 x P");
    std::printf("        (33 x P: \"%s\")\n", hot.fault[1].c_str());
    CHECK(hot.any_fault() && !vh.all(), "...and its pushes get so big that the safety limit switches it off: a fault in at least one test, so no clean pass");

    ed.blocks[0].text = "#include \"user_api.h\"\nextern \"C\" void rate_update(const UserRateIn*, UserRateOut* o) { o->push[0] = 0; *(volatile int*)0 = 1; }\n";
    CHECK(ed.build(0), "a crashing rate loop builds");
    auto [bad, vb] = run("crashing");
    CHECK(bad.finite && bad.any_fault() && has(bad.fault[0], "bad memory access") && has(bad.fault[1], "bad memory access") && has(bad.fault[2], "bad memory access"), "the crash is caught and named in every test");
    CHECK(!vb.step && !vb.kick && !vb.noise, "a crash is a fail in every test, even though the built-in loops caught the drone");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
