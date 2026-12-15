#include "hal_sim.h"
#include <cmath>
#include <stdexcept>

HalSim::HalSim(const QuadParams& p, double loop_hz, double physics_dt, const SensorParams& sp, uint64_t seed)
    : sim_(p), physics_dt_(physics_dt), imu_model_(sp, seed) {
    double exact = 1.0 / (loop_hz * physics_dt);                 // physics steps in one flight-loop period
    steps_per_tick_ = (int)std::lround(exact);
    if (steps_per_tick_ < 1 || std::fabs(exact - steps_per_tick_) > 1e-9)
        throw std::runtime_error("loop rate must be a whole number of physics steps");
    period_us_ = (uint64_t)std::llround(1e6 / loop_hz);
}

void HalSim::tick() {
    for (int i = 0; i < steps_per_tick_; ++i) sim_.step(cmd_.u, physics_dt_);   // world moves using the LAST command
    t_us_ += period_us_;                                                        // whole microseconds: no rounding drift
    imu_.t_us  = t_us_;
    // the chip measures in ITS axes (noise and bias are added there); the HAL then turns the reading into body axes
    imu_.gyro  = mount_.gyro_to_body(imu_model_.gyro(mount_.to_sensor(sim_.s.omega)));
    imu_.accel = mount_.accel_to_body(imu_model_.accel(mount_.to_sensor(sim_.accel_body())));
    imu_.valid = true;
    // barometer: the TRUE height above the ground (z points down, so height = -z); new readings only at the chip rate
    if (baro_ && baro_->update(t_us_, -sim_.s.pos.z)) baro_sample_ = baro_->sample();
    // compass: needs the TRUE attitude; new readings only at the chip rate
    if (mag_ && mag_->update(t_us_, sim_.s.q)) mag_sample_ = mag_->sample();
    // GPS: needs the TRUE position and speed (north, east, down from the start point); new fixes only at the receiver rate
    if (gps_ && gps_->update(t_us_, sim_.s.pos, sim_.s.vel)) gps_sample_ = gps_->sample();
}
