#include <cmath>
#include <cstdio>
#include "check.h"
#include "mag_heading.h"
#include "hal_sim.h"

static const double R2D = 180.0 / 3.14159265358979, D2R = 3.14159265358979 / 180.0;
static double wrap(double a) { while (a > 3.14159265358979) a -= 6.283185307179586; while (a < -3.14159265358979) a += 6.283185307179586; return a; }

// A HAL that has no compass at all (like the ones the older tests use).
struct NoMagHal : Hal {
    uint64_t now_us() const override { return 0; }
    ImuSample read_imu() override { return ImuSample{}; }
    void write_motors(const MotorCommand&) override {}
};

// Holds the drone high up at the given attitude (motors at hover so it stays put), runs a short while, and returns the
// worst heading error in degrees over a sweep of 12 headings. Also measures the same without tilt correction.
struct Sweep { double worst_deg = 0, worst_naive_deg = 0; };
static Sweep sweep(const QuadParams& qp, const RunSetup& rs, const MagMount& flight_mount, double roll, double pitch, double uh) {
    Sweep out;
    for (int k = 0; k < 12; ++k) {
        const double yaw = (k * 30.0 - 165.0) * D2R;
        HalSim hal(qp, rs);
        hal.sim().set_motor_speed_to(uh);
        hal.sim().s.pos = {0, 0, -100.0};
        hal.sim().s.q = from_euler(roll, pitch, yaw);
        MotorCommand m;  for (auto& u : m.u) u = uh;  hal.write_motors(m);
        MagHeading mh(flight_mount);
        for (int i = 0; i < 20; ++i) { hal.tick();  mh.update(hal.read_mag()); }        // 50 ms: a few readings
        const Euler e = to_euler(hal.sim().s.q);                                          // the TRUE attitude (an estimator comes later)
        out.worst_deg = std::fmax(out.worst_deg, std::fabs(wrap(mh.heading_rad(e.roll, e.pitch) - e.yaw)) * R2D);
        const Vec3 b = mh.field_body_ut();
        out.worst_naive_deg = std::fmax(out.worst_naive_deg, std::fabs(wrap(std::atan2(-b.y, b.x) - e.yaw)) * R2D);
    }
    return out;
}

int main() {
    std::puts("compass through the HAL, and heading on the flight side");
    Cfg vc(CFG_PATH), sc(SIM_SENSORS_PATH);
    QuadParams qp = QuadParams::from_cfg(vc);
    RunSetup rs = RunSetup::from_cfgs(vc, sc);
    const double uh = hover_throttle(vc);

    { // a HAL without a compass says so
        NoMagHal h;
        CHECK(!h.read_mag().valid, "a HAL with no compass returns valid = false (older code keeps working)");
    }
    { // the simulated HAL: nothing before the first reading, then 100 new readings per second
        HalSim hal(qp, rs);
        hal.sim().set_motor_speed_to(uh);  hal.sim().s.pos = {0, 0, -100.0};
        MotorCommand m;  for (auto& u : m.u) u = uh;  hal.write_motors(m);
        hal.tick();
        CHECK(!hal.read_mag().valid, "right after the first tick there is no compass reading yet");
        int news = 0;  uint64_t last = 0;
        for (int k = 1; k < 400; ++k) { hal.tick();  MagSample s = hal.read_mag();  if (s.valid && s.t_us != last) { ++news; last = s.t_us; } }
        std::printf("        (new compass readings seen in 1 s of 400 Hz ticks: %d)\n", news);
        CHECK(news == 100, "exactly 100 new readings in one second");
        HalSim old_way(qp, 400, 0.0005);  old_way.tick();
        CHECK(!old_way.read_mag().valid, "a HalSim built the old way gives no compass readings");
    }
    { // heading, level, with the metal offset known to the flight side (as calibration would find it)
        MagMount calibrated = rs.mag_mount;  calibrated.offset = rs.mag.hard_iron_ut;
        Sweep s = sweep(qp, rs, calibrated, 0, 0, uh);
        std::printf("        (level, calibrated: worst heading error over 12 headings %.2f deg)\n", s.worst_deg);
        CHECK(s.worst_deg < 1.5, "level and calibrated: the heading is right within 1.5 degrees at all 12 headings");
    }
    { // the same without calibration: the metal pulls the needle
        Sweep s = sweep(qp, rs, rs.mag_mount, 0, 0, uh);                 // flight mount has offset 0
        std::printf("        (level, NOT calibrated: worst heading error %.2f deg)\n", s.worst_deg);
        CHECK(s.worst_deg > 2.5, "without the calibration offset the metal on the drone gives a clear heading error (over 2.5 degrees)");
    }
    { // tilted: tilt correction is needed
        MagMount calibrated = rs.mag_mount;  calibrated.offset = rs.mag.hard_iron_ut;
        Sweep s = sweep(qp, rs, calibrated, 20 * D2R, -15 * D2R, uh);
        std::printf("        (tilted roll 20, pitch -15: with tilt correction %.2f deg, without %.2f deg)\n", s.worst_deg, s.worst_naive_deg);
        CHECK(s.worst_deg < 1.5, "tilted 20 and -15 degrees: with tilt correction the heading is still right within 1.5 degrees");
        CHECK(s.worst_naive_deg > 5.0, "...but ignoring the tilt gives an error over 5 degrees (the dip of the field leaks in)");
    }
    { // a chip turned on the board: the mount from RunSetup reaches the simulated chip, the same mount on the flight side undoes it
        RunSetup rt = rs;
        rt.mag_mount.q_body_from_sensor = from_euler(0, 0, 90 * D2R);
        MagMount flight = rt.mag_mount;  flight.offset = rt.mag.hard_iron_ut;
        Sweep s = sweep(qp, rt, flight, 0, 0, uh);
        std::printf("        (chip turned 90 deg, calibrated: worst heading error %.2f deg)\n", s.worst_deg);
        CHECK(s.worst_deg < 1.5, "chip turned 90 degrees on the board: the heading is still right within 1.5 degrees");
        MagMount forgot = rt.mag_mount;  forgot.q_body_from_sensor = Quat{1, 0, 0, 0};  forgot.offset = rt.mag.hard_iron_ut;
        Sweep w = sweep(qp, rt, forgot, 0, 0, uh);
        CHECK(w.worst_deg > 45, "if the flight side forgets the mount turn, the heading is far off (over 45 degrees)");
    }
    { // a repeated reading is not used twice; before the first reading nothing is ready
        MagHeading mh{MagMount{}};
        CHECK(!mh.ready(), "before the first reading the heading is not ready");
        MagSample s;  s.valid = true;  s.t_us = 10000;  s.field_ut = {30, 0, 17};
        mh.update(s);
        CHECK(mh.ready() && std::fabs(mh.heading_rad(0, 0)) < 1e-12, "a compass reading of (30, 0, 17) with the drone level means heading north");
    }
    { // the loop rate must not be below the chip rate
        bool refused = false;
        try {
            FILE* f = std::fopen("/tmp/test_mag_hal_v.cfg", "w");
            FILE* in = std::fopen(CFG_PATH, "r");  int ch;  while ((ch = std::fgetc(in)) != EOF) std::fputc(ch, f);
            std::fputs("\nloop.rate_hz = 80\nbaro.rate_hz = 50\nmag.rate_hz = 100\n", f);  std::fclose(in);  std::fclose(f);
            RunSetup::from_cfgs(Cfg("/tmp/test_mag_hal_v.cfg"), sc);
        } catch (const std::exception&) { refused = true; }
        CHECK(refused, "a compass faster than the flight loop is refused");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
