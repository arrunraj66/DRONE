// test_battery: the pack (piece 33). Voltage, sag under load, draining, and the drone slowly losing its lift.
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "quadsim.h"

static const double DT = 0.0005, G = 9.80665;

// The shipped file has the battery switched OFF (battery.cells = 0). This test writes a copy with a pack in it.
static std::string with_battery(const char* src) {
    const char* out_path = "/tmp/test_battery_on.cfg";
    FILE* in = std::fopen(src, "r");  FILE* out = std::fopen(out_path, "w");
    int ch;  while ((ch = std::fgetc(in)) != EOF) std::fputc(ch, out);
    std::fputs("\nbattery.cells = 4\n", out);          // a later line wins, so this switches the pack on
    std::fclose(in);  std::fclose(out);
    return out_path;
}

static QuadSim hover(const QuadParams& in, double seconds, double u, double start_charge = -1) {
    QuadParams p = in;  p.leg_drop_m = 0;
    QuadSim sim(p);
    sim.s.pos = {0, 0, 0};
    if (start_charge >= 0) sim.s.charge_ah = start_charge;
    sim.set_motor_speed_to(u);
    const int steps = (int)(seconds / DT);
    for (int i = 0; i < steps; ++i) sim.step({u, u, u, u}, DT);
    return sim;
}

int main() {
    std::puts("battery checks");
    Cfg cfg(with_battery(CFG_PATH));
    const QuadParams base = QuadParams::from_cfg(cfg);
    const BatteryParams& b = base.battery;
    const double uh = hover_throttle(cfg);                      // at sea level, with a full pack
    const double weight = base.mass * G;
    std::printf("        (file: %.0f cells, %.1f Ah, %.3f ohm, %.0f W per newton. Full pack %.1f V)\n",
                b.cells, b.capacity_ah, b.resistance_ohm, b.watts_per_newton, b.full_volts());

    { // 1) the four numbers are read, and a file with no pack fitted behaves exactly as it did before
        CHECK(b.on() && b.watts_per_newton > 0, "setting battery.cells switches a pack on");
        QuadParams none = QuadParams::from_cfg(Cfg(CFG_PATH));
        CHECK(!none.battery.on(), "the shipped file has no pack fitted (battery.cells = 0)");
        QuadSim sim = hover(none, 0.5, hover_throttle(none));
        std::printf("        (no battery: hovering accelerometer z %.9f)\n", sim.accel_body().z);
        CHECK(std::fabs(sim.accel_body().z + G) < 1e-6, "with no pack fitted a hover is exactly as steady as before");
    }
    { // 2) a resting full pack reads 4.2 V per cell, and an empty one much less
        CHECK(std::fabs(battery::resting_volts(b, b.capacity_ah) - b.full_volts()) < 1e-9, "a full pack rests at 4.2 V per cell");
        const double empty = battery::resting_volts(b, 0);
        std::printf("        (empty pack rests at %.2f V, %.2f V per cell)\n", empty, empty / b.cells);
        CHECK(empty < b.full_volts() * 0.8, "an empty pack rests far lower than a full one");
        CHECK(battery::resting_volts(b, b.capacity_ah * 0.5) < battery::resting_volts(b, b.capacity_ah * 0.9),
              "the more it is used the lower it rests");
    }
    { // 3) sag under load: watts = volts x amps and volts = resting - amps x resistance, both must hold
        const double watts = b.watts_per_newton * weight;
        double v = 0, a = 0;
        battery::draw(b, b.capacity_ah, watts, &v, &a);
        std::printf("        (hovering needs %.0f W: %.2f V at %.2f A, sagging %.2f V)\n", watts, v, a, b.full_volts() - v);
        CHECK(std::fabs(v * a - watts) < 1e-6, "volts x amps really is the power asked for");
        CHECK(std::fabs(v - (b.full_volts() - a * b.resistance_ohm)) < 1e-9, "the sag is exactly amps x the pack resistance");
        CHECK(v < b.full_volts() && v > b.full_volts() * 0.9, "a healthy pack sags a little under a hover, not a lot");
    }
    { // 4) hovering drains the pack at the current it is drawing
        const double watts = b.watts_per_newton * weight;
        double v = 0, a = 0;
        battery::draw(b, b.capacity_ah, watts, &v, &a);
        QuadSim sim = hover(base, 60.0, uh);
        const double used = b.capacity_ah - sim.s.charge_ah;
        std::printf("        (60 s of hover used %.4f Ah; %.2f A for a minute is %.4f Ah. Whole pack lasts about %.0f min)\n",
                    used, a, a / 60.0, 60 * b.capacity_ah / a);
        CHECK(std::fabs(used - a / 60.0) / (a / 60.0) < 0.05, "a minute of hover takes away the charge the current says it should");
        CHECK(sim.s.charge_ah < b.capacity_ah && sim.s.charge_ah > 0, "the pack goes down, and is nowhere near empty after a minute");
    }
    { // 5) the throttle it asks for really is the trim throttle: the drone is left neither climbing nor diving.
        //    It still sinks slowly, because the pack IS draining the whole time. That is the real thing happening.
        QuadSim full = hover(base, 2.0, hover_throttle(base, 0, b.capacity_ah));
        std::printf("        (2 s on a full pack: climbing at %.4f m/s, height %.4f m)\n", -full.s.vel.z, -full.s.pos.z);
        CHECK(std::fabs(full.s.vel.z) < 0.05, "on a full pack the hover throttle leaves the drone neither climbing nor diving");
        const double u_half = hover_throttle(base, 0, b.capacity_ah * 0.5);
        QuadSim half = hover(base, 2.0, u_half, b.capacity_ah * 0.5);
        std::printf("        (2 s on a half-empty pack: climbing at %.4f m/s, and it asks for %.3f instead of %.3f throttle)\n",
                    -half.s.vel.z, u_half, hover_throttle(base, 0, b.capacity_ah));
        CHECK(std::fabs(half.s.vel.z) < 0.05, "on a half-empty pack it is in trim too, at a higher throttle");
        CHECK(u_half > hover_throttle(base, 0, b.capacity_ah), "a tireder pack needs more throttle for the same hover");
        QuadSim wrong = hover(base, 2.0, hover_throttle(base, 0, b.capacity_ah), b.capacity_ah * 0.5);
        std::printf("        (same half-empty pack but given the FULL-pack throttle: diving at %.3f m/s)\n", wrong.s.vel.z);
        CHECK(wrong.s.vel.z > 0.5, "give a half-empty pack the full-pack throttle and the drone sinks");
    }
    { // 6) the readouts: volts() and amps() say what the pack is doing while it flies
        QuadSim sim = hover(base, 1.0, uh);
        const double watts = sim.volts() * sim.amps();
        std::printf("        (while hovering the pack reads %.2f V at %.2f A = %.0f W)\n", sim.volts(), sim.amps(), watts);
        CHECK(sim.volts() > b.full_volts() * 0.9 && sim.volts() < b.full_volts(), "volts() reads a sensible sagging voltage");
        CHECK(std::fabs(watts - b.watts_per_newton * weight) / watts < 0.02, "volts x amps is the power a hover really needs");
        QuadSim off(base);
        off.s.charge_ah = b.capacity_ah;
        off.step({0, 0, 0, 0}, DT);
        std::printf("        (motors off: %.2f V at %.2f A)\n", off.volts(), off.amps());
        CHECK(off.amps() < 1e-6 && std::fabs(off.volts() - b.full_volts()) < 1e-9, "with the motors stopped it draws nothing and does not sag");
    }
    { // 7) leave the throttle alone as the pack empties and the drone sinks, which is what a real one does
        QuadSim sim = hover(base, 20.0, uh, b.capacity_ah * 0.12);       // nearly empty: it goes downhill fast
        std::printf("        (20 s at the full-pack throttle starting at 12%% charge: height %.2f m)\n", -sim.s.pos.z);
        CHECK(-sim.s.pos.z < -0.5, "a nearly empty pack cannot hold the hover any more and the drone sinks");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
