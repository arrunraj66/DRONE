// test_battery_idle: a drone with NO battery must keep its (unused) charge number still. It used to drain by 1 Ah every second
// and refill when it hit zero, which fooled anything that read the number (the viewer's battery warning).
#include <array>
#include <cstdio>
#include <cmath>
#include "quadsim.h"
#include "check.h"

int main() {
    QuadParams p{};
    p.mass = 1;  p.kT = 1e-5;  p.kQ = 1e-7;  p.w_max = 1000;  p.tau = 0.03;  p.inertia = {0.01, 0.01, 0.02};
    p.x = {0.15, -0.15, 0.15, -0.15};  p.y = {0.15, -0.15, -0.15, 0.15};  p.spin = {1, 1, -1, -1};
    p.leg_drop_m = 0.1;  p.ground_k = 2000;  p.ground_c = 60;  p.ground_mu = 0.8;
    p.battery.cells = 0;  p.battery.capacity_ah = 5.0;           // no pack, but a capacity written in the file (as vehicle.cfg ships)
    QuadSim sim(p);  sim.s.pos = {0, 0, -50};
    const double hover = std::sqrt(1 * 9.80665 / 4 / 1e-5) / 1000;
    std::array<double, 4> u{hover, hover, hover, hover};
    sim.set_motor_speed_to(hover);
    for (int i = 0; i < 2000; ++i) sim.step(u, 0.0025);          // 5 s
    CHECK(std::fabs(sim.s.charge_ah - 5.0) < 1e-9, "no battery: the charge number stays at the full value");

    QuadParams q = p;
    q.battery.cells = 4;  q.battery.resistance_ohm = 0.03;  q.battery.watts_per_newton = 12;
    QuadSim sim2(q);  sim2.s.pos = {0, 0, -50};  sim2.set_motor_speed_to(hover);
    for (int i = 0; i < 2000; ++i) sim2.step(u, 0.0025);
    CHECK(sim2.s.charge_ah < 5.0 && sim2.s.charge_ah > 4.9, "a real pack drains, slowly (a few mAh in 5 s)");
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
