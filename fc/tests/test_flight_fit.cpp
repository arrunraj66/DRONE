// test_flight_fit: turning one measured flight into simulator numbers (piece 35).
#include <cmath>
#include <cstdio>
#include "check.h"
#include "flight_fit.h"
#include "quadsim.h"

static const double G = 9.80665, DT = 0.0005;

int main() {
    std::puts("flight fit checks");

    { // 1) the three formulas, each worked out by hand on numbers chosen to be easy
        FlightMeasured m;
        m.mass_kg = 2.0;  m.hover_throttle = 0.5;      // weight 19.61 N, hover at half throttle
        m.speed_mps = 10;  m.lean_deg = 15;
        m.volts = 15.0;  m.amps = 10.0;                // 150 W
        const FlightFit f = fit_flight(m);
        const double weight = 2.0 * G;
        std::printf("        (2 kg hovering at 0.5: each motor can give %.3f N, thrust/weight %.2f)\n", f.max_thrust_n, f.thrust_to_weight);
        CHECK(std::fabs(f.max_thrust_n - weight / (4 * 0.25)) < 1e-9, "max thrust = weight / (4 x hover throttle squared)");
        CHECK(std::fabs(f.thrust_to_weight - 4.0) < 1e-9, "hovering at half throttle means a thrust to weight of exactly 4");
        const double cda = weight * std::tan(15 * 3.14159265358979 / 180) / (0.5 * 1.225 * 100);
        std::printf("        (leaning 15 deg at 10 m/s: drag area %.4f m2)\n", f.body_cda_m2);
        CHECK(std::fabs(f.body_cda_m2 - cda) < 1e-9, "drag area = weight x tan(lean) / (1/2 rho v squared)");
        CHECK(std::fabs(f.watts_per_newton - 150.0 / weight) < 1e-9, "watts per newton = volts x amps / weight");
        CHECK(f.has_drag && f.has_power, "it knows which parts it was able to work out");
    }
    { // 2) leave the optional measurements out and it just does the part it can
        FlightMeasured m;  m.mass_kg = 1.2;  m.hover_throttle = 0.45;
        const FlightFit f = fit_flight(m);
        CHECK(f.max_thrust_n > 0 && !f.has_drag && !f.has_power, "with only a weight and a hover throttle it still gives the thrust");
        CHECK(f.body_cda_m2 == 0 && f.watts_per_newton == 0, "and leaves the rest at zero rather than inventing it");
    }
    { // 3) nonsense in, a clear complaint out
        auto refused = [](FlightMeasured m) { try { fit_flight(m); return false; } catch (const std::exception&) { return true; } };
        FlightMeasured bad;  bad.mass_kg = 0;  bad.hover_throttle = 0.4;
        CHECK(refused(bad), "a weight of zero is refused");
        bad.mass_kg = 1.2;  bad.hover_throttle = 43;                   // someone typed a percentage
        CHECK(refused(bad), "a hover throttle of 43 is refused: it is a stick position, not a percentage");
        bad.hover_throttle = 0.4;  bad.speed_mps = 10;  bad.lean_deg = 85;
        CHECK(refused(bad), "an 85 degree lean is refused: that is not steady level flight");
    }
    { // 4) round trip: feed the fitted numbers back in and the simulator really does hover there
        FlightMeasured m;
        m.mass_kg = 1.6;  m.hover_throttle = 0.40;
        const FlightFit f = fit_flight(m);
        Cfg cfg(CFG_PATH);
        QuadParams p = QuadParams::from_cfg(cfg);
        p.leg_drop_m = 0;  p.prop_area_m2 = 0;         // the plain thrust model, so this is a clean check of the formula
        p.mass = m.mass_kg;
        p.kT = f.max_thrust_n / (p.w_max * p.w_max);   // what motor.max_thrust_n means
        QuadSim sim(p);
        sim.set_motor_speed_to(m.hover_throttle);
        for (int i = 0; i < 10000; ++i) sim.step({m.hover_throttle, m.hover_throttle, m.hover_throttle, m.hover_throttle}, DT);
        std::printf("        (fitted from a 0.40 hover: after 5 s the simulated drone has moved %.6f m)\n", -sim.s.pos.z);
        CHECK(std::fabs(sim.s.pos.z) < 1e-6, "a drone built from the fit hovers at exactly the throttle it was measured at");
    }
    { // 5) the warnings speak up about unlikely numbers, and stay quiet about sensible ones
        FlightMeasured sane;  sane.mass_kg = 1.25;  sane.hover_throttle = 0.43;  sane.volts = 15.5;  sane.amps = 9.5;
        CHECK(fit_warnings(fit_flight(sane)).empty(), "an ordinary flight raises no warnings");
        FlightMeasured racer;  racer.mass_kg = 0.6;  racer.hover_throttle = 0.2;      // thrust/weight 25
        CHECK(!fit_warnings(fit_flight(racer)).empty(), "a wildly low hover throttle is questioned");
        FlightMeasured heavy;  heavy.mass_kg = 5.0;  heavy.hover_throttle = 0.9;      // thrust/weight 1.23
        CHECK(!fit_warnings(fit_flight(heavy)).empty(), "a drone that can barely lift itself is flagged");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
