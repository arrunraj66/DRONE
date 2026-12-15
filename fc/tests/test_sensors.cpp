#include <cstring>
#include <vector>
#include "check.h"
#include "hal_sim.h"

static bool same_bits(double a, double b) { return std::memcmp(&a, &b, sizeof a) == 0; }
static void mean_std(const std::vector<double>& v, double& mean, double& sd) {
    double s = 0;  for (double x : v) s += x;
    mean = s / v.size();
    double q = 0;  for (double x : v) q += (x - mean) * (x - mean);
    sd = std::sqrt(q / (v.size() - 1));
}

int main() {
    std::puts("sensor models");
    Cfg cfg(CFG_PATH);
    QuadParams qp = QuadParams::from_cfg(cfg);
    qp.leg_drop_m = 0;                              // this test flies in free space: no feet, no ground (piece 31)
    const double uh = hover_throttle(cfg);

    { // 1) all-zero parameters = perfect sensor
        ImuModel m(SensorParams{}, 1);
        Vec3 g = m.gyro({0.1, -0.2, 0.3}), a = m.accel({1, 2, 3});
        CHECK(g.x == 0.1 && g.y == -0.2 && g.z == 0.3 && a.x == 1 && a.y == 2 && a.z == 3,
              "zero parameters: output equals the true value exactly");
    }
    { // 2) same seed = same numbers, different seed = different numbers
        SensorParams sp;  sp.gyro_noise = 0.002;  sp.gyro_bias_sigma = 0.005;
        ImuModel a(sp, 7), b(sp, 7), c(sp, 8);
        bool same = true, differ = false;
        for (int i = 0; i < 100; ++i) {
            double ga = a.gyro({0, 0, 0}).x, gb = b.gyro({0, 0, 0}).x, gc = c.gyro({0, 0, 0}).x;
            same = same && same_bits(ga, gb);  differ = differ || (ga != gc);
        }
        CHECK(same, "same seed: 100 samples identical bit for bit");
        CHECK(differ, "different seed: different samples");
    }
    { // 3) noise size: mean about 0, spread about the requested value
        SensorParams sp;  sp.gyro_noise = 0.002;
        ImuModel m(sp, 3);
        std::vector<double> v;  for (int i = 0; i < 100000; ++i) v.push_back(m.gyro({0, 0, 0}).x);
        double mean, sd;  mean_std(v, mean, sd);
        CHECK(std::fabs(mean) < 5e-5, "gyro noise averages to about zero (100000 samples)");
        CHECK(std::fabs(sd - 0.002) < 0.00004, "gyro noise spread is 0.002 rad/s within 2%");
    }
    { // 4) bias: with no noise, the error is the same on every sample, and not zero
        SensorParams sp;  sp.accel_bias_sigma = 0.05;
        ImuModel m(sp, 1);
        Vec3 e1 = m.accel({0, 0, -9.80665}) - Vec3{0, 0, -9.80665};
        Vec3 e2 = m.accel({0, 0, -9.80665}) - Vec3{0, 0, -9.80665};
        CHECK(same_bits(e1.x, e2.x) && same_bits(e1.z, e2.z) && norm(e1) > 1e-6,
              "bias: same offset on every sample, and it is not zero");
        CHECK(norm(e1 - m.accel_bias()) < 1e-12, "the offset equals the stored bias");
    }
    { // 5) inside the simulator: a hovering drone reads noisy values around the right answer
        SensorParams sp;  sp.gyro_noise = 0.002;  sp.accel_noise = 0.03;
        HalSim hal(qp, 400, 0.0005, sp, 5);
        hal.sim().set_motor_speed_to(uh);
        MotorCommand m;  for (auto& u : m.u) u = uh;  hal.write_motors(m);
        std::vector<double> gx, az;
        for (int i = 0; i < 2000; ++i) { hal.tick(); gx.push_back(hal.read_imu().gyro.x); az.push_back(hal.read_imu().accel.z); }
        double gm, gs, am, as;  mean_std(gx, gm, gs);  mean_std(az, am, as);
        CHECK(std::fabs(gs - 0.002) < 0.0002, "hover: gyro x spread is about 0.002 rad/s (2000 samples)");
        CHECK(std::fabs(am + 9.80665) < 0.005 && std::fabs(as - 0.03) < 0.003, "hover: accel z centres on -9.81 with spread about 0.03");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
