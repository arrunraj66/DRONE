#include "check.h"
#include "mixer.h"
#include "quadsim.h"

static bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

int main() {
    std::puts("mixer");
    MixerTable t;                                   // the default X-quad table
    const double th = 0.5, d = 0.05, mn = 0.05;

    { // 1) the table built from the example vehicle's motor positions equals the default; every row adds to zero
        Cfg cfg(CFG_PATH);  QuadParams qp = QuadParams::from_cfg(cfg);
        MixerTable m = make_mixer(qp.x, qp.y, qp.spin);
        bool same = true;
        for (int i = 0; i < 4; ++i) same = same && near(m.roll[i], t.roll[i]) && near(m.pitch[i], t.pitch[i]) && near(m.yaw[i], t.yaw[i]);
        CHECK(same, "table built from the vehicle's motor positions equals the default X-quad table");
        double sr = 0, sp = 0, sy = 0;
        for (int i = 0; i < 4; ++i) { sr += t.roll[i]; sp += t.pitch[i]; sy += t.yaw[i]; }
        CHECK(near(sr, 0) && near(sp, 0) && near(sy, 0), "each row adds to zero");
    }
    { // 2) throttle alone: all four motors equal
        MixResult r = mix(t, th, 0, 0, 0, mn);
        CHECK(r.u[0] == th && r.u[1] == th && r.u[2] == th && r.u[3] == th && !r.limited, "throttle only: all motors equal throttle");
    }
    { // 3) roll push: right motors (0 front_right, 3 rear_right) slow, left motors speed up
        MixResult r = mix(t, th, d, 0, 0, mn);
        CHECK(near(r.u[0], th - d) && near(r.u[3], th - d) && near(r.u[1], th + d) && near(r.u[2], th + d), "positive roll: right motors slow, left motors speed up");
    }
    { // 4) pitch push: front motors (0, 2) speed up
        MixResult r = mix(t, th, 0, d, 0, mn);
        CHECK(near(r.u[0], th + d) && near(r.u[2], th + d) && near(r.u[1], th - d) && near(r.u[3], th - d), "positive pitch: front motors speed up, rear slow");
    }
    { // 5) yaw push: counter-clockwise motors (0, 1) speed up
        MixResult r = mix(t, th, 0, 0, d, mn);
        CHECK(near(r.u[0], th + d) && near(r.u[1], th + d) && near(r.u[2], th - d) && near(r.u[3], th - d), "positive yaw: counter-clockwise motors speed up");
    }
    { // 6) not too big: roll, pitch and yaw never change the total (the average stays at throttle)
        MixResult r = mix(t, th, 0.03, -0.04, 0.02, mn);
        CHECK(near((r.u[0] + r.u[1] + r.u[2] + r.u[3]) / 4, th) && !r.limited, "mixed pushes: average of the motors stays at throttle");
    }
    { // 7) too big: everything is cut back to fit, flagged, balance kept
        MixResult r = mix(t, 0.95, 0.3, 0, 0, mn);
        bool inside = true;  for (double v : r.u) inside = inside && v >= mn - 1e-12 && v <= 1 + 1e-12;
        CHECK(inside && r.limited, "oversized push: all motors inside [motor_min, 1] and flagged as limited");
        CHECK(r.u[1] > r.u[0] && near(r.u[1], r.u[2]) && near(r.u[0], r.u[3]), "...and the roll direction is still right");
    }
    { // 8) a broken layout is refused
        std::array<double, 4> x{0.1, -0.1, 0.1, 0.1}, y{0.1, -0.1, -0.1, 0.1}, s{1, 1, -1, -1};
        bool refused = false;
        try { make_mixer(x, y, s); } catch (const std::exception&) { refused = true; }
        CHECK(refused, "unbalanced motor layout is refused");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
