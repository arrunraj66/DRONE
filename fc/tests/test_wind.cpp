// test_wind: moving air (piece 34). Drag, the propellers, everything, works on the speed through the AIR.
#include <cmath>
#include <cstdio>
#include "check.h"
#include "quadsim.h"

static const double DT = 0.0005, G = 9.80665, RHO = 1.225;

int main() {
    std::puts("wind checks");
    Cfg cfg(CFG_PATH);
    QuadParams base = QuadParams::from_cfg(cfg);
    base.leg_drop_m = 0;                               // these checks fly in free space
    const double uh = hover_throttle(cfg);

    { // 1) no wind set means nothing at all changes
        QuadSim sim(base);
        sim.set_motor_speed_to(uh);
        for (int i = 0; i < 1000; ++i) sim.step({uh, uh, uh, uh}, DT);
        std::printf("        (no wind: hovering accelerometer z %.9f)\n", sim.accel_body().z);
        CHECK(std::fabs(sim.accel_body().z + G) < 1e-6, "with no wind a hover is exactly as steady as before");
        CHECK(sim.wind_now().x == 0 && sim.wind_now().y == 0 && sim.wind_now().z == 0, "and the air is not moving");
    }
    { // 2) a wind FROM the north blows TOWARDS the south, the way a weather report means it
        QuadSim sim(base);
        sim.wind.speed_mps = 7;  sim.wind.from_deg = 0;              // from the north
        const Vec3 w = sim.wind_now();
        std::printf("        (7 m/s from the north: air goes x %.2f, y %.2f m/s)\n", w.x, w.y);
        CHECK(std::fabs(w.x + 7) < 1e-9 && std::fabs(w.y) < 1e-9, "a northerly pushes the air southwards (x = -7)");
        sim.wind.from_deg = 90;                                       // from the east
        const Vec3 e = sim.wind_now();
        CHECK(std::fabs(e.y + 7) < 1e-9 && std::fabs(e.x) < 1e-9, "an easterly pushes the air westwards (y = -7)");
    }
    { // 3) a drone drifting WITH the wind feels no air at all, so no drag: it just keeps going
        QuadParams p = base;  p.drag_body_cda = 0.05;
        QuadSim sim(p);
        sim.wind.speed_mps = 6;  sim.wind.from_deg = 0;               // air heading south at 6 m/s
        sim.s.vel = {-6, 0, 0};                                       // and so is the drone
        sim.set_motor_speed_to(uh);
        for (int i = 0; i < 2000; ++i) sim.step({uh, uh, uh, uh}, DT);
        std::printf("        (drifting with a 6 m/s wind for 1 s: speed is now %.4f m/s)\n", -sim.s.vel.x);
        CHECK(std::fabs(sim.s.vel.x + 6) < 1e-6, "a drone drifting with the wind feels no air, so nothing slows it");
    }
    { // 4) standing still in a wind feels exactly like flying at that speed in still air
        QuadParams p = base;  p.drag_body_cda = 0.05;
        QuadSim windy(p);
        windy.wind.speed_mps = 8;  windy.wind.from_deg = 180;         // air heading north at 8 m/s
        windy.set_motor_speed_to(uh);
        QuadSim still(p);
        still.s.vel = {8, 0, 0};                                      // flying north at 8 m/s, no wind
        still.set_motor_speed_to(uh);
        for (int i = 0; i < 400; ++i) { windy.step({uh, uh, uh, uh}, DT);  still.step({uh, uh, uh, uh}, DT); }
        const double push = windy.s.vel.x, slow = 8 - still.s.vel.x;
        std::printf("        (0.2 s: the wind pushed the standing drone to %.4f m/s; the flying one lost %.4f m/s)\n", push, slow);
        CHECK(std::fabs(push - slow) / slow < 0.02, "being blown at 8 m/s and flying at 8 m/s are the same thing to the air");
        const double expect = 0.5 * RHO * p.drag_body_cda * 8 * 8 / p.mass * 0.2;   // force / mass x time
        CHECK(std::fabs(push - expect) / expect < 0.05, "and the push matches 1/2 rho CdA v^2 worked out by hand");
    }
    { // 5) left alone in a wind the drone is carried away, closing on the wind speed but never quite reaching it.
        //    Drag grows with the SQUARE of the air speed, so the last fraction of a m/s takes a very long time.
        QuadParams p = base;  p.drag_body_cda = 0.05;
        QuadSim sim(p);
        sim.wind.speed_mps = 5;  sim.wind.from_deg = 270;             // air heading east at 5 m/s
        sim.set_motor_speed_to(uh);
        for (int i = 0; i < 120000; ++i) sim.step({uh, uh, uh, uh}, DT);   // 60 s
        const double at60 = sim.s.vel.y;
        for (int i = 0; i < 120000; ++i) sim.step({uh, uh, uh, uh}, DT);   // another 60 s
        const double at120 = sim.s.vel.y;
        std::printf("        (in a 5 m/s easterly the drone drifts east at %.3f m/s after 60 s, %.3f after 120 s)\n", at60, at120);
        CHECK(at60 > 4.3, "after a minute the wind has carried the drone away at most of its own speed");
        CHECK(at120 > at60 && at120 < 5.0, "it keeps creeping closer to the wind speed without ever passing it");
    }
    { // 6) gusts wander about the steady wind, and the wandering is as big as we asked for
        QuadSim sim(base);
        sim.wind.speed_mps = 0;  sim.wind.gust_mps = 3;  sim.wind.gust_time_s = 2.0;
        double sum = 0, sum2 = 0;  int n = 0;  double biggest = 0;
        for (int i = 0; i < 400000; ++i) {                            // 200 s
            sim.step({0, 0, 0, 0}, DT);
            const double g = sim.wind_now().x;
            sum += g;  sum2 += g * g;  ++n;  biggest = std::fmax(biggest, std::fabs(g));
        }
        const double mean = sum / n, spread = std::sqrt(sum2 / n - mean * mean);
        std::printf("        (200 s of gusts asked for a spread of 3.0: got mean %.3f, spread %.3f, worst %.2f m/s)\n",
                    mean, spread, biggest);
        CHECK(std::fabs(spread - 3.0) < 0.5, "the gusts wander by about as much as we asked for");
        CHECK(std::fabs(mean) < 0.5, "and they wander either side of the steady wind, not off in one direction");
        CHECK(biggest > 3.0 && biggest < 20.0, "the worst gust is bigger than the usual one, but not silly");
    }
    { // 7) gusts are repeatable: the same simulator run twice gives exactly the same weather
        QuadSim a(base), b(base);
        a.wind.gust_mps = b.wind.gust_mps = 2;
        for (int i = 0; i < 20000; ++i) { a.step({0, 0, 0, 0}, DT);  b.step({0, 0, 0, 0}, DT); }
        CHECK(a.wind_now().x == b.wind_now().x && a.wind_now().y == b.wind_now().y,
              "two runs of the same drone get exactly the same gusts (lockstep stays repeatable)");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
