// hal_sim.h: the simulator's side of the HAL. Flight code plugs in here instead of real hardware.
#pragma once
#include "hal.h"
#include "quadsim.h"
#include "sensors.h"
#include "imu_mount.h"
#include <optional>
#include "baro_model.h"
#include "mag_model.h"
#include "gps_model.h"
#include "run_setup.h"
#include "vibration.h"

class HalSim : public Hal {
public:
    // loop_hz = how often the flight code runs, physics_dt = simulator step (seconds)
    // sp = how imperfect the sensors are (default: perfect), seed = which random numbers to use
    VibParams vib;                                   // out-of-balance motors (0 = none, as before)
    HalSim(const QuadParams& p, double loop_hz, double physics_dt,
           const SensorParams& sp = SensorParams{}, uint64_t seed = 1);

    // Everything from the config files in one go: loop rate, physics step, sensor noise, seed, IMU mounting.
    HalSim(const QuadParams& p, const RunSetup& rs) : HalSim(p, rs.loop_hz, rs.physics_dt, rs.sensors, rs.seed) {
        mount_ = rs.mount;
        baro_.emplace(rs.baro, rs.baro_rate_hz, rs.seed);
        mag_.emplace(rs.mag, rs.mag_mount, rs.mag_rate_hz, rs.seed);
    }

    void tick();                                     // advance the simulated world by ONE flight-loop period

    uint64_t  now_us() const override { return t_us_; }
    ImuSample read_imu() override { return imu_; }
    BaroSample read_baro() override { return baro_sample_; }
    MagSample  read_mag() override { return mag_sample_; }
    GpsSample  read_gps() override { return gps_sample_; }
    // Fit a simulated GPS receiver (off until asked: older tests have none).
    void enable_gps(const GpsParams& p, double rate_hz, uint64_t seed) { gps_.emplace(p, rate_hz, seed); }
    void disable_gps() { gps_.reset();  gps_sample_ = GpsSample{}; }       // the receiver dies: no more fixes
    void      write_motors(const MotorCommand& m) override { cmd_ = m; }

    QuadSim& sim() { return sim_; }
    // Errors a cheap sensor has, added on top of the noise (to have something to calibrate). All zero / one = none.
    struct Faults { Vec3 acc_off{0, 0, 0}, acc_scale{1, 1, 1}, gyro_off{0, 0, 0}, mag_off{0, 0, 0}; } faults;
    // The bench: the drone is held in the hand. 0 = let go (it goes back to level first), 1 = hold this roll and pitch
    // (radians), 2 = turn every way, for compass calibration. The physics stands still while it is held.
    void bench(int what, double roll = 0, double pitch = 0);
    bool on_bench() const { return bench_ != 0; }
    // How the simulated chip is turned on the frame. Default: not turned. read_imu() always returns BODY axes.
    void set_imu_mount(const ImuMount& m) { mount_ = m; }
    uint64_t period_us() const { return period_us_; }
private:
    QuadSim      sim_;
    QuadParams   frame_;              // mass, inertia and motor places, for the shaking
    Vibration    shaker_;
    double       physics_dt_;
    int          steps_per_tick_;
    uint64_t     period_us_, t_us_ = 0;
    MotorCommand cmd_;
    ImuSample    imu_;
    ImuModel     imu_model_;
    ImuMount     mount_;
    std::optional<BaroModel> baro_;     // only when built from a RunSetup
    BaroSample   baro_sample_;
    std::optional<MagModel> mag_;       // only when built from a RunSetup
    MagSample    mag_sample_;
    std::optional<GpsModel> gps_;       // only after enable_gps()
    void bench_tick(double dt, Vec3& rate, Vec3& acc);
    int    bench_ = 0;  bool bench_leaving_ = false;  Quat bench_target_;  double bench_yaw_ = 0, bench_t_ = 0;
    GpsSample    gps_sample_;
};
