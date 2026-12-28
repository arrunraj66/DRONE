#include "hal_sim.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

HalSim::HalSim(const QuadParams& p, double loop_hz, double physics_dt, const SensorParams& sp, uint64_t seed)
    : sim_(p), frame_(p), physics_dt_(physics_dt), imu_model_(sp, seed) {
    double exact = 1.0 / (loop_hz * physics_dt);                 // physics steps in one flight-loop period
    steps_per_tick_ = (int)std::lround(exact);
    if (steps_per_tick_ < 1 || std::fabs(exact - steps_per_tick_) > 1e-9)
        throw std::runtime_error("loop rate must be a whole number of physics steps");
    period_us_ = (uint64_t)std::llround(1e6 / loop_hz);
}

void HalSim::tick() {
    Vec3 rate, acc;                                                             // the true values ...
    if (bench_) bench_tick(period_us_ * 1e-6, rate, acc);                       // held in the hand: the world stands still
    else {
        for (int i = 0; i < steps_per_tick_; ++i) sim_.step(cmd_.u, physics_dt_);   // world moves using the LAST command
        rate = sim_.s.omega;  acc = sim_.accel_body();
    }
    t_us_ += period_us_;                                                        // whole microseconds: no rounding drift
    imu_.t_us  = t_us_;
    // the chip measures in ITS axes (noise and bias are added there); the HAL then turns the reading into body axes
    // (not in the first half second: a real board lines itself up with gravity before its motors spin)
    if (t_us_ > 500000) shaker_.add(vib, frame_, sim_.s.motor_w, period_us_ * 1e-6, acc, rate);     // ... plus the shaking the chip also feels
    imu_.gyro  = mount_.gyro_to_body(imu_model_.gyro(mount_.to_sensor(rate))) + faults.gyro_off;
    const Vec3 a = mount_.accel_to_body(imu_model_.accel(mount_.to_sensor(acc)));
    imu_.accel = Vec3{a.x * faults.acc_scale.x, a.y * faults.acc_scale.y, a.z * faults.acc_scale.z} + faults.acc_off;
    imu_.valid = true;
    // barometer: the TRUE height above the ground (z points down, so height = -z); new readings only at the chip rate
    if (baro_ && baro_->update(t_us_, -sim_.s.pos.z)) baro_sample_ = baro_->sample();
    // compass: needs the TRUE attitude; new readings only at the chip rate
    if (mag_ && mag_->update(t_us_, sim_.s.q)) { mag_sample_ = mag_->sample();  mag_sample_.field_ut = mag_sample_.field_ut + faults.mag_off; }
    // GPS: needs the TRUE position and speed (north, east, down from the start point); new fixes only at the receiver rate
    if (gps_ && gps_->update(t_us_, sim_.s.pos, sim_.s.vel)) gps_sample_ = gps_->sample();
}

void HalSim::bench(int what, double roll, double pitch) {
    if (what == 0) {                                          // let go: turn back to level first
        if (bench_) { bench_ = 1;  bench_leaving_ = true;  bench_target_ = from_euler(0, 0, bench_yaw_); }
        return;
    }
    if (!bench_) bench_yaw_ = to_euler(sim_.s.q).yaw;         // remember which way the nose pointed
    bench_leaving_ = false;  bench_t_ = 0;  bench_ = what == 2 ? 2 : 1;
    bench_target_ = from_euler(roll, pitch, bench_yaw_);
}

void HalSim::bench_tick(double dt, Vec3& rate, Vec3& acc) {
    Quat want = bench_target_;
    if (bench_ == 2) {                                        // a slow tumble that points every side everywhere
        bench_t_ += dt;
        want = from_euler(0.9 * bench_t_, 1.4 * std::sin(0.37 * bench_t_), bench_yaw_ + 0.55 * bench_t_);
    }
    // turn towards it at no more than 2 rad/s, so the gyro sees every bit of the movement, like a hand would do it
    Quat d = conj(sim_.s.q) * want;
    if (d.w < 0) d = {-d.w, -d.x, -d.y, -d.z};
    const double s = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z), angle = 2 * std::atan2(s, d.w);
    const double step = std::min(angle, 2.0 * dt);
    rate = {0, 0, 0};
    if (s > 1e-12 && step > 0) {
        const Vec3 axis{d.x / s, d.y / s, d.z / s};
        sim_.s.q = normalized(sim_.s.q * Quat{std::cos(step / 2), axis.x * std::sin(step / 2), axis.y * std::sin(step / 2), axis.z * std::sin(step / 2)});
        rate = axis * (step / dt);
    }
    sim_.s.vel = {0, 0, 0};  sim_.s.omega = {0, 0, 0};
    acc = rotate_inverse(sim_.s.q, Vec3{0, 0, -9.80665});     // only gravity: nothing is accelerating
    if (bench_leaving_ && angle < 0.002) { bench_ = 0;  bench_leaving_ = false;  sim_.s.q = bench_target_; }
}
