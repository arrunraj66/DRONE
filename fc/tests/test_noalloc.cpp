// test_noalloc: the flight code never asks for memory while it flies (piece 45).
// A flight controller has no room for surprises: asking the heap for memory takes an unknown time and can fail.
// Here every request for memory in the whole program is counted, and the count is read around the flight code only.
#include <cstdio>
#include <cstdlib>
#include <new>
#include "check.h"
#include "cfg.h"
#include "flight.h"
#include "hal_sim.h"
#include "run_setup.h"

static bool   g_counting = false;
static long   g_allocs = 0;
// We replace new and delete on purpose (to count allocations); newer compilers misread the malloc/free pair as a mismatch.
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
void* operator new(std::size_t n) {
    if (g_counting) ++g_allocs;
    if (void* p = std::malloc(n ? n : 1)) return p;
    std::abort();
}
void* operator new[](std::size_t n) { return operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

int main() {
    std::puts("the flight code and memory");
    const Cfg cfg(CFG_PATH), sim_cfg(SIM_CFG_PATH);
    const QuadParams qp = QuadParams::from_cfg(cfg);  const RunSetup rs = RunSetup::from_cfgs(cfg, sim_cfg);
    HalSim hal(qp, rs);
    hal.enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);
    hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
    hal.sim().set_motor_speed_to(0);
    Params p;  p.hover_throttle = hover_throttle(cfg, 2.0);  p.mixer = make_mixer(qp.x, qp.y, qp.spin);
    p.mag_mount = rs.mag_mount;  p.est.tilt_gain = 0;  p.est.bias_gain = 0;  p.start_armed = false;

    g_counting = true;  g_allocs = 0;
    Flight* fp = new Flight(p);                                  // (this one is the test's own request: it is counted and removed below)
    g_counting = false;
    const long own = g_allocs;
    Flight& f = *fp;

    auto run = [&](double seconds) {
        for (int k = 0, n = (int)(seconds * 400); k < n; ++k) {
            f.set_attitude_target(0, 0, 0, 0);
            hal.tick();                                          // the simulator may use memory; it is not counted
            g_counting = true;  f.step(hal);  g_counting = false;
        }
    };
    g_allocs = 0;
    run(15.0);
    g_counting = true;  f.arm();  f.takeoff_to(5.0);  g_counting = false;
    run(14.0);
    // the commands, and a mission, all counted
    g_counting = true;
    f.hold_position();  f.go_to(20, 10);
    Waypoint a, b;  a.lat_deg = f.nav().origin().lat_deg + 20.0 / 111320.0;  a.lon_deg = f.nav().origin().lon_deg;  a.height_m = 6;  a.hold_s = 1;
    b = a;  b.lat_deg += 20.0 / 111320.0;  b.land = true;
    const bool stored = f.set_mission({a, b});
    g_counting = false;
    run(10.0);
    g_counting = true;  const auto st = f.start_mission();  g_counting = false;
    run(30.0);
    g_counting = true;  f.return_home();  f.report_battery_pct(50);  f.report_link_age_s(0.2);  (void)f.check_arm();  f.land();  g_counting = false;
    run(30.0);

    std::printf("        (own request for the Flight object: %ld; during 100 s of flight, commands and a mission: %ld)\n", own, g_allocs);
    CHECK(stored && st == Flight::MissionStart::Ok, "(the mission was stored and started)");
    CHECK(g_allocs == 0, "takeoff, go-to, a mission, return-home and landing: the flight code asked for memory 0 times");
    CHECK(!f.armed(), "(and it landed)");
    std::printf("        (the Flight object is %zu bytes)\n", sizeof(Flight));
    CHECK(sizeof(Flight) < 100 * 1024, "the whole flight state fits easily in the board's memory (under 100 KB)");
    delete fp;
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
