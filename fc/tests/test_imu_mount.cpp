#include <cmath>
#include <cstdio>
#include "check.h"
#include "flight.h"
#include "hal_sim.h"
#include "mount_cfg.h"

static const double R2D = 180.0 / 3.14159265358979;
static bool near3(Vec3 a, Vec3 b, double tol) { return std::fabs(a.x - b.x) < tol && std::fabs(a.y - b.y) < tol && std::fabs(a.z - b.z) < tol; }

// A mount made from three angles in degrees and nothing else (offsets zero).
static ImuMount mount_deg(double r, double p, double y) {
    ImuMount m;  const double D = 3.14159265358979 / 180.0;  m.q_body_from_sensor = from_euler(r * D, p * D, y * D);  return m;
}
// The real vehicle file, plus extra lines that override values (the last line of a key wins).
static Cfg vehicle_plus(const char* extra) {
    FILE* in = std::fopen(CFG_PATH, "r");  FILE* out = std::fopen("/tmp/test_imu_mount_tmp.cfg", "w");
    int ch;  while ((ch = std::fgetc(in)) != EOF) std::fputc(ch, out);
    std::fputs("\n", out);  std::fputs(extra, out);  std::fputs("\n", out);
    std::fclose(in);  std::fclose(out);
    return Cfg("/tmp/test_imu_mount_tmp.cfg");
}

// Flies a 10 degree roll step with the chip turned the given way; returns the TRUE roll after 2 s (radians).
static double fly_roll(const QuadParams& qp, const Params& fp, const ImuMount& mount, Vec3* accel_at_end = nullptr) {
    HalSim hal(qp, 400, 0.0005);
    hal.set_imu_mount(mount);
    hal.sim().set_motor_speed_to(fp.hover_throttle);  hal.sim().s.pos = {0, 0, -3.0};
    MotorCommand m;  for (auto& u : m.u) u = fp.hover_throttle;  hal.write_motors(m);
    Flight f(fp);
    for (int k = 0; k < 800; ++k) { f.set_attitude_target(fp.hover_throttle, 10 / R2D, 0, 0);  hal.tick();  f.step(hal); }
    if (accel_at_end) *accel_at_end = hal.read_imu().accel;
    return to_euler(hal.sim().s.q).roll;
}

int main() {
    std::puts("IMU mounting and calibration offsets");

    { // 1) which way each turn sends an axis: yaw +90 sends the chip's x (forward on the chip) to the drone's right
        Vec3 a = mount_deg(0, 0, 90).gyro_to_body({1, 0, 0});
        Vec3 b = mount_deg(90, 0, 0).gyro_to_body({0, 1, 0});
        Vec3 c = mount_deg(0, 90, 0).gyro_to_body({0, 0, 1});
        std::printf("        (yaw 90: chip x -> body %.3f %.3f %.3f)\n", a.x, a.y, a.z);
        CHECK(near3(a, {0, 1, 0}, 1e-12), "yaw 90: chip x axis becomes body y (right)");
        CHECK(near3(b, {0, 0, 1}, 1e-12), "roll 90: chip y axis becomes body z (down)");
        CHECK(near3(c, {1, 0, 0}, 1e-12), "pitch 90: chip z axis becomes body x (forward)");
    }
    { // 2) turning there and back is the identity
        ImuMount m = mount_deg(30, -20, 110);
        Vec3 v{0.3, -1.2, 2.5};
        CHECK(near3(m.gyro_to_body(m.to_sensor(v)), v, 1e-12), "body -> chip -> body gives the same vector back");
    }
    { // 3) calibration offset: chip reads truth + offset, the correction gives truth
        ImuMount m = mount_deg(0, 0, 0);  m.gyro_offset = {0.01, -0.02, 0.005};  m.accel_offset = {0.1, 0.0, -0.2};
        Vec3 truth{0.4, 0.1, -0.3}, accel{0.0, 0.0, -9.80665};
        CHECK(near3(m.gyro_to_body(truth + m.gyro_offset), truth, 1e-12), "gyro: chip reading minus calibration offset equals the truth");
        CHECK(near3(m.accel_to_body(accel + m.accel_offset), accel, 1e-12), "accelerometer: same");
    }
    { // 4) the file: default is not turned; angles are read; silly angles and missing lines are refused
        ImuMount d = imu_mount_from_cfg(Cfg(CFG_PATH));
        CHECK(near3(d.gyro_to_body({1, 2, 3}), {1, 2, 3}, 1e-12), "the vehicle file as shipped: chip axes equal body axes");
        ImuMount t = imu_mount_from_cfg(vehicle_plus("imu.mount_yaw_deg = 90"));
        CHECK(near3(t.gyro_to_body({1, 0, 0}), {0, 1, 0}, 1e-12), "yaw 90 written in the file is read as a turn");
        bool refused = false;  try { imu_mount_from_cfg(vehicle_plus("imu.mount_roll_deg = 999")); } catch (const std::exception&) { refused = true; }
        CHECK(refused, "an angle of 999 degrees is refused");
    }
    // 5) the simulated chip, turned, still gives the flight code body axes
    Cfg cfg(CFG_PATH);
    QuadParams qp = QuadParams::from_cfg(cfg);
    Params fp;  fp.hover_throttle = hover_throttle(cfg);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;
    Vec3 a0, a1;
    double r0 = fly_roll(qp, fp, ImuMount{}, &a0);
    double r1 = fly_roll(qp, fp, mount_deg(30, -20, 110), &a1);
    std::printf("        (roll after 2 s: chip not turned %.4f deg, chip turned (30,-20,110) %.4f deg)\n", r0 * R2D, r1 * R2D);
    CHECK(std::fabs(r0 * R2D - 10) < 0.5, "chip not turned: the drone reaches 10 degrees of roll");
    CHECK(std::fabs(r1 - r0) < 1e-9, "chip turned: the very same flight, to 1e-9 radians");
    CHECK(near3(a0, a1, 1e-9), "chip turned: the accelerometer the flight code sees is identical (body axes)");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
