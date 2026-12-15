#include <vector>
#include "check.h"
#include "flight.h"
#include "lockstep.h"

static const double D2R = 3.14159265358979 / 180.0, G = 9.80665;

// Truth for a "carried by hand" test: the drone is rocked and turned, with NO linear acceleration,
// so the accelerometer feels only gravity.
static Quat truth_attitude(double t) {
    return from_euler(15 * D2R * std::sin(6.2832 * 0.5 * t), 10 * D2R * std::sin(6.2832 * 0.3 * t + 1.0), 10 * D2R * t);
}
// Make a sensor sample from the truth: gyro from the change of attitude, accel from gravity.
static ImuSample sample_from_truth(Quat q0, Quat q1, double dt, uint64_t t_us) {
    ImuSample s;  s.t_us = t_us;  s.valid = true;
    Quat d = conj(q0) * q1;                                    // the turn between two instants, in the body frame
    s.gyro = Vec3{d.x, d.y, d.z} * (2.0 / dt);                 // small-angle: angle ~ 2 * vector part
    s.accel = rotate_inverse(q1, Vec3{0, 0, -G});              // gravity pushes up on the accelerometer
    return s;
}
static double deg_err_tilt(Quat a, Quat b) {                   // worst of roll error and pitch error, degrees
    Euler ea = to_euler(a), eb = to_euler(b);
    return std::fmax(std::fabs(ea.roll - eb.roll), std::fabs(ea.pitch - eb.pitch)) / D2R;
}

int main() {
    std::puts("attitude estimator");
    const double DT = 0.0025;                                  // 400 Hz

    { // 1) first sample: roll and pitch come straight from the accelerometer
        AttitudeEstimator est;
        Quat truth = from_euler(20 * D2R, -15 * D2R, 0.7);
        ImuSample s;  s.valid = true;  s.t_us = 2500;  s.accel = rotate_inverse(truth, Vec3{0, 0, -G});
        est.update(s);
        CHECK(deg_err_tilt(est.attitude(), truth) < 0.01, "start-up: roll 20 / pitch -15 recovered from one accelerometer sample");
    }
    { // 2) perfect sensors, wrong start: the estimate must walk to the truth
        AttitudeEstimator est;  est.set_attitude(from_euler(30 * D2R, 0, 0));
        Quat truth = Quat{};                                   // really level
        uint64_t t = 0;
        for (int i = 0; i < 4000; ++i) {                       // 10 s
            t += 2500;
            ImuSample s = sample_from_truth(truth, truth, DT, t);
            est.update(s);
        }
        CHECK(deg_err_tilt(est.attitude(), truth) < 0.5, "30 deg wrong at the start: within 0.5 deg after 10 s");
    }
    { // 3) moving drone + noise + bias: the estimate keeps following the truth
        SensorParams sp;  sp.gyro_noise = 0.002;  sp.accel_noise = 0.03;  sp.gyro_bias_sigma = 0.005;  sp.accel_bias_sigma = 0.05;
        ImuModel imu_model(sp, 1);
        AttitudeEstimator est;
        double worst = 0;  uint64_t t = 0;  Quat prev = truth_attitude(0);
        for (int i = 1; i <= 24000; ++i) {                     // 60 s
            double tt = i * DT;  t += 2500;
            Quat cur = truth_attitude(tt);
            ImuSample s = sample_from_truth(prev, cur, DT, t);
            s.gyro = imu_model.gyro(s.gyro);  s.accel = imu_model.accel(s.accel);
            est.update(s);
            if (tt > 20) worst = std::fmax(worst, deg_err_tilt(est.attitude(), cur));
            prev = cur;
        }
        std::printf("        (worst tilt error between 20 s and 60 s: %.2f deg)\n", worst);
        CHECK(worst < 2.0, "rocking drone, noisy and biased sensors: tilt error stays under 2 deg");
    }
    { // 4) the filter learns the gyro's constant offset (roll and pitch axes)
        SensorParams sp;  sp.gyro_noise = 0.002;  sp.accel_noise = 0.03;  sp.gyro_bias_sigma = 0.005;
        ImuModel imu_model(sp, 1);
        AttitudeEstimator est;  uint64_t t = 0;
        for (int i = 0; i < 24000; ++i) {                      // 60 s, drone sitting level
            t += 2500;
            ImuSample s = sample_from_truth(Quat{}, Quat{}, DT, t);
            s.gyro = imu_model.gyro(s.gyro);  s.accel = imu_model.accel(s.accel);
            est.update(s);
        }
        Vec3 b = imu_model.gyro_bias(), e = est.gyro_bias();
        std::printf("        (true bias %.4f %.4f %.4f   learned %.4f %.4f %.4f)\n", b.x, b.y, b.z, e.x, e.y, e.z);
        CHECK(std::fabs(e.x - b.x) < 0.0015 && std::fabs(e.y - b.y) < 0.0015, "learned gyro offset on x and y within 0.0015 rad/s");
        CHECK(std::fabs(e.z) < 1e-6, "z (yaw axis) offset is NOT learned: gravity cannot see yaw");
    }
    { // 5) accelerometer ignored when it feels far from 1 g (a violent shake)
        AttitudeEstimator est;  est.set_attitude(Quat{});
        uint64_t t = 0;
        for (int i = 0; i < 800; ++i) {                        // 2 s of a big sideways push: accel = 2 g along x
            t += 2500;
            ImuSample s;  s.valid = true;  s.t_us = t;  s.accel = {2 * G, 0, 0};
            est.update(s);
        }
        CHECK(deg_err_tilt(est.attitude(), Quat{}) < 0.01, "2 g sideways shake: estimate not pulled (gated)");
    }
    { // 6) the whole chain: simulator -> noisy sensors -> flight code -> estimator, drone hovering
        Cfg cfg(CFG_PATH);
        QuadParams qp = QuadParams::from_cfg(cfg);
        Params fp;  fp.hover_throttle = hover_throttle(cfg);
        // This test checks the estimator alone, so the rate controller is switched off (all gains 0: motors stay at plain hover).
        // With it on, the drone really drifts, because it holds the BIASED gyro reading at zero.
        fp.rate = RateParams{};  fp.rate.roll_rate_p = fp.rate.roll_rate_i = fp.rate.pitch_rate_p = fp.rate.pitch_rate_i = 0;
        fp.rate.yaw_rate_p = fp.rate.yaw_rate_i = 0;
        SensorParams sp;  sp.gyro_noise = 0.002;  sp.accel_noise = 0.03;  sp.gyro_bias_sigma = 0.005;  sp.accel_bias_sigma = 0.05;
        HalSim hal(qp, 400, 0.0005, sp, 1);
        hal.sim().set_motor_speed_to(fp.hover_throttle);  hal.sim().s.pos = {0, 0, -1.0};
        MotorCommand m;  for (auto& u : m.u) u = fp.hover_throttle;  hal.write_motors(m);
        Flight f(fp);
        double worst = 0;
        for (int k = 0; k < 8000; ++k) {                       // 20 s
            hal.tick();  f.step(hal);
            if (k > 2000) worst = std::fmax(worst, deg_err_tilt(f.estimator().attitude(), hal.sim().s.q));
        }
        std::printf("        (worst tilt error in hover, 5 s to 20 s: %.2f deg)\n", worst);
        CHECK(f.estimator().ready() && worst < 1.0, "hover with noisy, biased sensors: estimated tilt within 1 deg of the simulator's truth");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
