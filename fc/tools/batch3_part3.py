# tools/batch3_part3.py: changes for batch 3 (data only; tools/batch3.py applies them)
H = []
H.append(('link/hitl_host.h', r'''        }
        if (!exchange(hitl::SENSORS, &m, sizeof m, 100)) {
''', r'''        }
    }
    bool send_sensors(HalSim& hal, const hitl::SensorMsg& m) {
        if (!exchange(hitl::SENSORS, &m, sizeof m, 100)) {
'''))
H.append(('link/hitl_host.h', r'''    }
private:
    bool exchange(uint8_t type, const void* p, size_t n, int timeout_ms) {
''', r'''    }
    bool exchange(uint8_t type, const void* p, size_t n, int timeout_ms) {
'''))
H.append(('link/hitl_host.h', r'''            bool done = false;
            for (size_t k = 0; k < got; ++k)
                if (dec_.feed(in[k]) && dec_.type == hitl::ACT && dec_.seq == seq && dec_.len == sizeof act) { memcpy(&act, dec_.payload(), sizeof act);  done = true; }
            if (done) {
''', r'''            bool done = false;
            for (size_t k = 0; k < got; ++k) {
                if (!dec_.feed(in[k])) continue;
                if (dec_.type == hitl::MAV_DOWN) {
                    mav_down.insert(mav_down.end(), dec_.payload(), dec_.payload() + dec_.len);
                    if (type == hitl::MAV_UP && dec_.seq == seq) done = true;
                } else if (dec_.type == hitl::ACT && type != hitl::MAV_UP && dec_.seq == seq && dec_.len == sizeof act) { memcpy(&act, dec_.payload(), sizeof act);  done = true; }
            }
            if (done) {
'''))
H.append(('link/hitl_host.h', r'''    }
    std::unique_ptr<SerialTransport> port_;
    hitl::Decoder dec_;
''', r'''    }
    std::unique_ptr<Transport> port_;
    hitl::Decoder dec_;
'''))
H.append(('vehicle/quad/flight.h', r'''    MagMount        mag_mount;              // how the compass chip sits on the drone, and its calibration (vehicle.cfg)
    double          yaw_gain = 0.5;         // 1/s: how hard the compass pulls the heading estimate (0 = ignore the compass)
''', r'''    MagMount        mag_mount;              // how the compass chip sits on the drone, and its calibration (vehicle.cfg)
    Vec3            acc_off{0, 0, 0};       // accelerometer calibration: corrected = (raw - off) * scale, m/s^2
    Vec3            acc_scale{1, 1, 1};
    Vec3            gyro_off{0, 0, 0};      // gyro calibration: corrected = raw - off, rad/s
    double          yaw_gain = 0.5;         // 1/s: how hard the compass pulls the heading estimate (0 = ignore the compass)
'''))
H.append(('vehicle/quad/flight.h', r'''    const Params& params() const { return p_; }
    void set_params(const Params& p) { p_ = p;  rate_.set_params(p.rate);  att_.set_params(p.att);  height_.set_params(p.height);  nav_.set_params(p.nav);  pos_ctrl_.set_params(p.pos); }
private:
''', r'''    const Params& params() const { return p_; }
    void set_params(const Params& p) { p_ = p;  rate_.set_params(p.rate);  att_.set_params(p.att);  height_.set_params(p.height);  nav_.set_params(p.nav);  pos_ctrl_.set_params(p.pos);  mag_.set_mount(p.mag_mount); }
private:
'''))
H.append(('vehicle/quad/flight.cpp', r'''    ImuSample imu = hal.read_imu();
    // Resting: motors off or only idling, and not being turned. (In the air the accelerometer is fooled by thrust.)
''', r'''    ImuSample imu = hal.read_imu();
    // calibration (all zero and one until the ground station has measured something)
    imu.gyro = imu.gyro - p_.gyro_off;
    imu.accel = {(imu.accel.x - p_.acc_off.x) * p_.acc_scale.x, (imu.accel.y - p_.acc_off.y) * p_.acc_scale.y, (imu.accel.z - p_.acc_off.z) * p_.acc_scale.z};
    // Resting: motors off or only idling, and not being turned. (In the air the accelerometer is fooled by thrust.)
'''))
H.append(('vehicle/quad/mag_heading.h', r'''    explicit MagHeading(const MagMount& mount) : mount_(mount) {}

''', r'''    explicit MagHeading(const MagMount& mount) : mount_(mount) {}

    void set_mount(const MagMount& m) { mount_ = m; }   // a new calibration: used from the next reading on

'''))
H.append(('hal/hal_sim.h', r'''    QuadSim& sim() { return sim_; }
    // How the simulated chip is turned on the frame. Default: not turned. read_imu() always returns BODY axes.
''', r'''    QuadSim& sim() { return sim_; }
    // Errors a cheap sensor has, added on top of the noise (to have something to calibrate). All zero / one = none.
    struct Faults { Vec3 acc_off{0, 0, 0}, acc_scale{1, 1, 1}, gyro_off{0, 0, 0}, mag_off{0, 0, 0}; } faults;
    // The bench: the drone is held in the hand. 0 = let go (it goes back to level first), 1 = hold this roll and pitch
    // (radians), 2 = turn every way, for compass calibration. The physics stands still while it is held.
    void bench(int what, double roll = 0, double pitch = 0);
    bool on_bench() const { return bench_ != 0; }
    // How the simulated chip is turned on the frame. Default: not turned. read_imu() always returns BODY axes.
'''))
H.append(('hal/hal_sim.h', r'''    std::optional<GpsModel> gps_;       // only after enable_gps()
    GpsSample    gps_sample_;
''', r'''    std::optional<GpsModel> gps_;       // only after enable_gps()
    void bench_tick(double dt, Vec3& rate, Vec3& acc);
    int    bench_ = 0;  bool bench_leaving_ = false;  Quat bench_target_;  double bench_yaw_ = 0, bench_t_ = 0;
    GpsSample    gps_sample_;
'''))
H.append(('hal/hal_sim.cpp', r'''#include "hal_sim.h"
#include <cmath>
''', r'''#include "hal_sim.h"
#include <algorithm>
#include <cmath>
'''))
H.append(('hal/hal_sim.cpp', r'''void HalSim::tick() {
    for (int i = 0; i < steps_per_tick_; ++i) sim_.step(cmd_.u, physics_dt_);   // world moves using the LAST command
    t_us_ += period_us_;                                                        // whole microseconds: no rounding drift
''', r'''void HalSim::tick() {
    Vec3 rate, acc;                                                             // the true values ...
    if (bench_) bench_tick(period_us_ * 1e-6, rate, acc);                       // held in the hand: the world stands still
    else {
        for (int i = 0; i < steps_per_tick_; ++i) sim_.step(cmd_.u, physics_dt_);   // world moves using the LAST command
        rate = sim_.s.omega;  acc = sim_.accel_body();
    }
    t_us_ += period_us_;                                                        // whole microseconds: no rounding drift
'''))
H.append(('hal/hal_sim.cpp', r'''    // the chip measures in ITS axes (noise and bias are added there); the HAL then turns the reading into body axes
    Vec3 rate = sim_.s.omega, acc = sim_.accel_body();                          // the true values ...
    // (not in the first half second: a real board lines itself up with gravity before its motors spin)
    if (t_us_ > 500000) shaker_.add(vib, frame_, sim_.s.motor_w, period_us_ * 1e-6, acc, rate);     // ... plus the shaking the chip also feels
    imu_.gyro  = mount_.gyro_to_body(imu_model_.gyro(mount_.to_sensor(rate)));
    imu_.accel = mount_.accel_to_body(imu_model_.accel(mount_.to_sensor(acc)));
    imu_.valid = true;
''', r'''    // the chip measures in ITS axes (noise and bias are added there); the HAL then turns the reading into body axes
    // (not in the first half second: a real board lines itself up with gravity before its motors spin)
    if (t_us_ > 500000) shaker_.add(vib, frame_, sim_.s.motor_w, period_us_ * 1e-6, acc, rate);     // ... plus the shaking the chip also feels
    imu_.gyro  = mount_.gyro_to_body(imu_model_.gyro(mount_.to_sensor(rate))) + faults.gyro_off;
    const Vec3 a = mount_.accel_to_body(imu_model_.accel(mount_.to_sensor(acc)));
    imu_.accel = Vec3{a.x * faults.acc_scale.x, a.y * faults.acc_scale.y, a.z * faults.acc_scale.z} + faults.acc_off;
    imu_.valid = true;
'''))
H.append(('hal/hal_sim.cpp', r'''    // compass: needs the TRUE attitude; new readings only at the chip rate
    if (mag_ && mag_->update(t_us_, sim_.s.q)) mag_sample_ = mag_->sample();
    // GPS: needs the TRUE position and speed (north, east, down from the start point); new fixes only at the receiver rate
    if (gps_ && gps_->update(t_us_, sim_.s.pos, sim_.s.vel)) gps_sample_ = gps_->sample();
}
''', r'''    // compass: needs the TRUE attitude; new readings only at the chip rate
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
'''))
H.append(('firmware/hitl_app.h', r'''#include "hitl_proto.h"

''', r'''#include "hitl_proto.h"
#include "mav_vehicle.h"

// The board's MAVLink "radio": bytes that came in frames from the PC, and bytes waiting to go back. Fixed size.
class BoardWire : public Transport {
public:
    void send(const uint8_t* d, size_t n) override { if (n <= sizeof tx_ - tx_n_) for (size_t i = 0; i < n; ++i) tx_[(tx_at_ + tx_n_++) % sizeof tx_] = d[i]; }   // no room: the whole message is dropped
    size_t recv(uint8_t* b, size_t cap) override { size_t k = 0;  while (k < cap && rx_n_) { b[k++] = rx_[rx_at_];  rx_at_ = (rx_at_ + 1) % sizeof rx_;  --rx_n_; }  return k; }
    void put(const uint8_t* d, size_t n) { for (size_t i = 0; i < n && rx_n_ < sizeof rx_; ++i) rx_[(rx_at_ + rx_n_++) % sizeof rx_] = d[i]; }
    size_t take(uint8_t* b, size_t cap) { size_t k = 0;  while (k < cap && tx_n_) { b[k++] = tx_[tx_at_];  tx_at_ = (tx_at_ + 1) % sizeof tx_;  --tx_n_; }  return k; }
    void clear() { tx_n_ = rx_n_ = tx_at_ = rx_at_ = 0; }
private:
    uint8_t tx_[4096], rx_[1024];  size_t tx_n_ = 0, tx_at_ = 0, rx_n_ = 0, rx_at_ = 0;
};

'''))
H.append(('firmware/hitl_app.h', r'''
    // Feed one received byte. Returns the number of reply bytes written to out (hitl::MAX_WIRE), or 0.
    size_t feed(uint8_t byte, uint8_t* out) {
''', r'''
    static constexpr size_t OUT_MAX = 2 * hitl::MAX_WIRE, MAV_PER_TICK = 48, MAV_PER_ASK = 160;

    // Feed one received byte. Returns the number of reply bytes written to out (OUT_MAX), or 0.
    size_t feed(uint8_t byte, uint8_t* out) {
'''))
H.append(('firmware/hitl_app.h', r'''            memcpy(&cfg_, dec_.payload(), sizeof cfg_);  have_cfg_ = true;  rebuild();
        } else if (dec_.type == hitl::SENSORS && dec_.len == sizeof(hitl::SensorMsg) && have_cfg_) {
''', r'''            memcpy(&cfg_, dec_.payload(), sizeof cfg_);  have_cfg_ = true;  rebuild();
        } else if (dec_.type == hitl::MAV_UP && mav_) {          // ground station bytes: keep them for the next flight step
            wire_.put(dec_.payload(), dec_.len);
            return send_mav(MAV_PER_ASK, out, true);             // always answered, so the PC knows it can send on
        } else if (dec_.type == hitl::SENSORS && dec_.len == sizeof(hitl::SensorMsg) && have_cfg_) {
'''))
H.append(('firmware/hitl_app.h', r'''            if (m.t_us <= t_us_) rebuild();              // the simulator was restarted
            take(m);  command(m);
            const uint32_t c0 = cycles ? cycles() : 0;
            f_->step(*this);
            a.cycles = cycles ? cycles() - c0 : 0;
''', r'''            if (m.t_us <= t_us_) rebuild();              // the simulator was restarted
            take(m);
            if (mav_) f_->set_attitude_target(0, 0, 0, 0);       // level: the orders come over MAVLink
            else command(m);
            const uint32_t c0 = cycles ? cycles() : 0;
            f_->step(*this);
            if (mav_) {
                LinkExtras x;  x.lat_deg = m.lat;  x.lon_deg = m.lon;  x.alt_msl_m = m.alt;  x.vel_ned = {m.vel[0], m.vel[1], m.vel[2]};
                x.volts = m.volts;  x.amps = m.amps;  x.remaining_pct = m.batt_pct;
                mav_->service(*f_, *this, x);
            }
            a.cycles = cycles ? cycles() - c0 : 0;
'''))
H.append(('firmware/hitl_app.h', r'''        a.armed = f_->armed();  a.waiting = f_->waiting();  a.mode = (uint8_t)f_->mode();  a.bad = dec_.bad;
        return hitl::encode(hitl::ACT, dec_.seq, &a, sizeof a, out);
    }
''', r'''        a.armed = f_->armed();  a.waiting = f_->waiting();  a.mode = (uint8_t)f_->mode();  a.bad = dec_.bad;
        const size_t extra = mav_ ? send_mav(MAV_PER_TICK, out, false) : 0;      // telemetry first, the answer last
        return extra + hitl::encode(hitl::ACT, dec_.seq, &a, sizeof a, out + extra);
    }
'''))
H.append(('firmware/hitl_app.h', r'''private:
    void rebuild() {
''', r'''private:
    size_t send_mav(size_t most, uint8_t* out, bool even_if_empty) {
        uint8_t chunk[MAV_PER_ASK];
        const size_t n = wire_.take(chunk, most);
        return n || even_if_empty ? hitl::encode(hitl::MAV_DOWN, dec_.seq, chunk, n, out) : 0;
    }
    void rebuild() {
'''))
