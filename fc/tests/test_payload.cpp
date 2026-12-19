// test_payload: package drop (piece 61a). Expected numbers were worked out by hand first (see the comments).
#include <cmath>
#include <set>
#include <string>
#include "check.h"
#include "payload.h"

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
static bool has(const std::vector<std::string>& v, const char* part) { for (auto& s : v) if (s.find(part) != std::string::npos) return true;  return false; }

int main() {
    std::puts("payload drop (release catalogue, balance, falling load, release point, warnings)");
    payload::ReleaseDb db;
    CHECK(db.load(PARTS_DIR), "payload_release.csv loads");
    CHECK(db.size() >= 8, "at least 8 release rows");
    std::set<std::string> ids;  bool ok_rows = true, ok_tags = true, ok_src = true, ok_ctl = true;
    for (size_t r = 0; r < db.size(); ++r) {
        const payload::Release x = db.at(r);
        ok_rows = ok_rows && ids.insert(x.id).second && (x.rated_g < 0 || x.rated_g > 0) && (x.mass_g < 0 || x.mass_g > 0);
        ok_tags = ok_tags && (x.tag == "table" || x.tag == "maker" || x.tag == "shop" || x.tag == "user" || x.tag == "memory");
        ok_src = ok_src && x.source.size() > 10;
        ok_ctl = ok_ctl && (x.control == "pwm" || x.control == "aux_light" || x.control == "unknown");
    }
    CHECK(ok_rows, "ids are unique and no rating or mass is zero (empty means unknown)");
    CHECK(ok_tags && ok_src && ok_ctl, "every row has a known tag, a source and a control kind");
    const int da = db.find("drone_amplified_dropper_mini");
    CHECK(da >= 0 && near(db.at((size_t)da).rated_g, 9070, 1e-9) && near(db.at((size_t)da).volts_max, 8.4, 1e-9), "DA Dropper Mini: 9070 g, up to 8.4 V (datasheet)");
    CHECK(da >= 0 && db.at((size_t)da).mass_g < 0, "...and its mass is unknown, not guessed");

    // balance: bare 1.3 kg, load 0.5 kg, load 0.06 m forward of the bare centre, 52.2 N total thrust
    //   cg shift = 0.5*0.06/1.8 = 0.016667 m;  jolt = 0.5*9.80665*0.06*1.3/1.8 = 0.21248 N m
    //   T/W with load 52.2/(1.8*9.80665) = 2.957 -> hover 58.15 %;  without 52.2/(1.3*9.80665) = 4.095 -> hover 49.42 %
    const payload::Balance b = payload::balance(1.3, 0.5, 0.06, 0.0, 52.2);
    CHECK(near(b.cg_shift_m, 0.016667, 1e-5), "the load moves the centre of gravity 16.7 mm");
    CHECK(near(b.jolt_nm, 0.21248, 1e-4), "the weight's moment about the combined centre is 0.2125 N m (it disappears at release)");
    CHECK(near(b.tw_before, 2.957, 0.002) && near(b.tw_after, 4.095, 0.002), "thrust/weight 2.96 with the load, 4.09 without");
    CHECK(near(b.hover_before, 58.15, 0.05) && near(b.hover_after, 49.42, 0.05), "hover throttle 58.15% with the load, 49.42% after the drop");
    CHECK(near(payload::balance(1.3, 0.5, 0.03, 0.04, 52.2).cg_shift_m, 0.5 * 0.05 / 1.8, 1e-9), "a sideways offset counts by its length (3-4-5)");
    CHECK(payload::balance(0, 0.5, 0, 0, 52).tw_before == 0, "a bare mass of zero gives an empty result, not a division by zero");

    // free fall, no drag: 20 m, 10 m/s north: t = sqrt(2*20/9.80665) = 2.0196 s, north 20.196 m, vertical speed g*t = 19.806, with the 10 m/s along: 22.19
    payload::Fall f = payload::fall(20, 10, 0, 0, 0, 0, 0.5, 0.0);
    CHECK(f.ok && near(f.time_s, 2.0196, 0.002) && near(f.north_m, 20.196, 0.03) && near(f.east_m, 0, 1e-9), "no drag: 2.02 s and 20.2 m forward");
    CHECK(near(f.impact_mps, 22.19, 0.03), "no drag: lands at 22.19 m/s");

    // with drag, still air, straight down from 100 m: mass 0.5 kg, CdA 0.05 m^2 -> terminal speed sqrt(2*0.5*9.80665/(1.225*0.05)) = 12.65 m/s
    //   closed form for quadratic drag: t = (vt/g) * acosh(exp(g*s/vt^2))
    const double vt = payload::terminal_mps(0.5, 0.05);
    CHECK(near(vt, 12.65, 0.01), "terminal speed of a 0.5 kg parcel with CdA 0.05 is 12.65 m/s");
    f = payload::fall(100, 0, 0, 0, 0, 0, 0.5, 0.05);
    const double t_closed = (vt / payload::kG) * std::acosh(std::exp(payload::kG * 100 / (vt * vt)));
    CHECK(f.ok && near(f.time_s, t_closed, 0.01), "100 m with drag takes the time the closed formula gives (about 8.8 s)");
    CHECK(near(f.impact_mps, vt, 0.02), "...and it lands at the terminal speed");
    // a parachute: 0.5 kg, CdA 2.5 -> terminal 1.79 m/s
    f = payload::fall(50, 0, 0, 0, 0, 0, 0.5, 2.5);
    CHECK(f.ok && near(f.impact_mps, payload::terminal_mps(0.5, 2.5), 0.02) && near(payload::terminal_mps(0.5, 2.5), 1.79, 0.01), "with a parachute it lands at 1.79 m/s");

    // wind: 5 m/s from the west blows it east; the same wind from the south pushes it north by the same amount
    const payload::Fall we = payload::fall(50, 0, 0, 0, 0, 5, 0.5, 0.05), wn = payload::fall(50, 0, 0, 0, 5, 0, 0.5, 0.05);
    CHECK(we.east_m > 1 && we.east_m < 5 * we.time_s && near(we.north_m, 0, 1e-9), "a 5 m/s east wind blows it east, but less than the wind itself travels");
    CHECK(near(wn.north_m, we.east_m, 1e-9) && near(wn.east_m, 0, 1e-9), "a north wind pushes it north by the same amount");
    CHECK(!payload::fall(0, 0, 0, 0, 0, 0, 0.5, 0.05).ok && !payload::fall(10, 0, 0, 0, 0, 0, 0, 0.05).ok, "no height or no mass gives ok = false");

    // release point: target 100 N, 50 E; the load travels 20.196 m north -> let go at 79.804 N, 50 E
    f = payload::fall(20, 10, 0, 0, 0, 0, 0.5, 0.0);
    const payload::Point p = payload::release_point(100, 50, f);
    CHECK(near(p.north_m, 79.804, 0.03) && near(p.east_m, 50, 1e-9), "release point is 20.2 m before the target");

    // the rig: mass drops once
    payload::Rig rig;  rig.bare_kg = 1.3;  rig.payload_kg = 0.5;
    CHECK(near(rig.mass_kg(), 1.8, 1e-12), "held: 1.8 kg");
    CHECK(rig.release() && near(rig.mass_kg(), 1.3, 1e-12), "released: 1.3 kg");
    CHECK(!rig.release(), "it cannot be released twice");
    rig.reload();
    CHECK(near(rig.mass_kg(), 1.8, 1e-12), "reload puts the load back");

    // warnings
    payload::Release r;  r.rated_g = 500;  r.mass_g = 50;  r.control = "pwm";
    payload::Check c = payload::check(r, 600, 0.25, payload::balance(1.3, 0.6, 0, 0, 52.2));
    CHECK(has(c.warnings, "more than the release holds"), "600 g on a 500 g release is a warning");
    c = payload::check(r, 450, 0.25, payload::balance(1.3, 0.45, 0, 0, 52.2));
    CHECK(has(c.warnings, "less than 20% margin") && !has(c.warnings, "more than"), "450 g on a 500 g release: margin warning only");
    c = payload::check(r, 100, 0.25, payload::balance(1.3, 0.1, 0, 0, 52.2));
    CHECK(c.warnings.empty() && c.missing.empty(), "100 g on a 500 g release: nothing to say");
    r.rated_g = -1;  r.mass_g = -1;  r.control = "aux_light";
    c = payload::check(r, 100, 0.25, payload::balance(1.3, 0.1, 0, 0, 52.2));
    CHECK(has(c.missing, "rated load") && has(c.missing, "own mass") && has(c.warnings, "another maker"), "unknown rating, unknown mass and a light trigger are all named");
    r.rated_g = 5000;  r.control = "pwm";
    c = payload::check(r, 500, 0.25, payload::balance(1.3, 0.5, 0.3, 0, 52.2));
    CHECK(has(c.warnings, "centre of gravity"), "a load 0.3 m off-centre is flagged");

    // the stepping version lands where fall() says: 20 m, 10 m/s north, CdA 0.05, then again with a 5 m/s east wind
    {   payload::Drop d;
        d.step(0.0025, 0, 0);
        CHECK(!d.active && d.n == 0, "a drop that was never started does not move");
        d.start(100, 50, 20, 10, 0, 0, 0.5, 0.05);
        int guard = 0;
        while (!d.landed && guard++ < 100000) d.step(0.0025, 0, 0);
        const payload::Fall g = payload::fall(20, 10, 0, 0, 0, 0, 0.5, 0.05);
        CHECK(d.landed && near(d.n - 100, g.north_m, 0.005) && near(d.e, 50, 1e-9) && near(d.t, g.time_s, 0.005), "stepped fall lands where fall() says (same time, same place)");
        const double n_done = d.n;  d.step(0.0025, 0, 0);
        CHECK(d.n == n_done && d.h == 0, "once landed it stays put");
        d.start(0, 0, 20, 10, 0, 0, 0.5, 0.05);
        guard = 0;
        while (!d.landed && guard++ < 100000) d.step(0.0025, 0, 5);
        const payload::Fall gw = payload::fall(20, 10, 0, 0, 0, 5, 0.5, 0.05);
        CHECK(d.landed && near(d.n, gw.north_m, 0.005) && near(d.e, gw.east_m, 0.005), "...and with a wind");
    }

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
