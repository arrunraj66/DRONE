// hitl_app.h: the board's side of HITL. Sensors come from the link, motor numbers go back. No hardware in here,
// so the same code runs on the board (hitl_main.cpp) and on the PC (tools/hitl_fake_board.cpp, tests).
#pragma once
#include <new>
#include "flight.h"
#include "hal.h"
#include "hitl_proto.h"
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

class HitlApp : public Hal {
public:
    uint32_t (*cycles)() = nullptr;                      // optional: the processor's cycle counter

    static constexpr size_t OUT_MAX = 2 * hitl::MAX_WIRE, MAV_PER_TICK = 48, MAV_PER_ASK = 160;

    // Feed one received byte. Returns the number of reply bytes written to out (OUT_MAX), or 0.
    size_t feed(uint8_t byte, uint8_t* out) {
        if (!dec_.feed(byte)) return 0;
        hitl::ActMsg a{};
        if (dec_.type == hitl::CFG && dec_.len == sizeof cfg_) {
            memcpy(&cfg_, dec_.payload(), sizeof cfg_);  have_cfg_ = true;  rebuild();
        } else if (dec_.type == hitl::MAV_UP && mav_) {          // ground station bytes: keep them for the next flight step
            wire_.put(dec_.payload(), dec_.len);
            return send_mav(MAV_PER_ASK, out, true);             // always answered, so the PC knows it can send on
        } else if (dec_.type == hitl::SENSORS && dec_.len == sizeof(hitl::SensorMsg) && have_cfg_) {
            hitl::SensorMsg m;  memcpy(&m, dec_.payload(), sizeof m);
            if (m.t_us <= t_us_) rebuild();              // the simulator was restarted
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
            a.t_us = m.t_us;
        } else return 0;
        for (int i = 0; i < 4; ++i) a.motor[i] = (float)motors_.u[i];
        const Euler e = to_euler(f_->attitude());
        a.roll = (float)e.roll;  a.pitch = (float)e.pitch;  a.yaw = (float)e.yaw;  a.height = (float)f_->height_m();
        a.armed = f_->armed();  a.waiting = f_->waiting();  a.mode = (uint8_t)f_->mode();  a.bad = dec_.bad;
        const size_t extra = mav_ ? send_mav(MAV_PER_TICK, out, false) : 0;      // telemetry first, the answer last
        return extra + hitl::encode(hitl::ACT, dec_.seq, &a, sizeof a, out + extra);
    }
    void link_lost() { if (f_) rebuild(); }              // no data: forget everything, disarmed
    bool armed() const { return f_ && f_->armed(); }

    uint64_t   now_us() const override { return t_us_; }
    ImuSample  read_imu() override { return imu_; }
    BaroSample read_baro() override { return baro_; }
    MagSample  read_mag() override { return mag_; }
    GpsSample  read_gps() override { return gps_; }
    void       write_motors(const MotorCommand& m) override { motors_ = m; }

private:
    size_t send_mav(size_t most, uint8_t* out, bool even_if_empty) {
        uint8_t chunk[MAV_PER_ASK];
        const size_t n = wire_.take(chunk, most);
        return n || even_if_empty ? hitl::encode(hitl::MAV_DOWN, dec_.seq, chunk, n, out) : 0;
    }
    void rebuild() {
        Params p;
        p.hover_throttle = cfg_.hover;  p.takeoff_climb = cfg_.climb;
        for (int i = 0; i < 4; ++i) { p.mixer.roll[i] = cfg_.mix[i];  p.mixer.pitch[i] = cfg_.mix[4 + i];  p.mixer.yaw[i] = cfg_.mix[8 + i]; }
        p.mag_mount.q_body_from_sensor = {cfg_.mag_q[0], cfg_.mag_q[1], cfg_.mag_q[2], cfg_.mag_q[3]};
        p.mag_mount.offset = {cfg_.mag_off[0], cfg_.mag_off[1], cfg_.mag_off[2]};
        p.est.tilt_gain = 0;  p.est.bias_gain = 0;       // the same as the viewer
        p.start_armed = false;  p.idle_until_takeoff = !cfg_.autopilot;      // as an autopilot: the same as sitl
        f_ = new (mem_) Flight(p);
        if (mav_) { mav_->~MavVehicle();  mav_ = nullptr; }
        wire_.clear();
        if (cfg_.autopilot) mav_ = new (mav_mem_) MavVehicle(wire_, 1, "");
        t_us_ = 0;  imu_ = ImuSample{};  baro_ = BaroSample{};  mag_ = MagSample{};  gps_ = GpsSample{};  motors_ = MotorCommand{};
        armed_ = waiting_ = false;  group_ = 0;  target_ = 0;
    }
    void take(const hitl::SensorMsg& m) {
        t_us_ = m.t_us;
        imu_.t_us = t_us_;  imu_.valid = true;
        imu_.gyro = {m.gyro[0], m.gyro[1], m.gyro[2]};  imu_.accel = {m.accel[0], m.accel[1], m.accel[2]};
        if (m.flags & hitl::NEW_BARO) { baro_.t_us = t_us_;  baro_.pressure_pa = m.baro_pa;  baro_.valid = true; }
        if (m.flags & hitl::NEW_MAG)  { mag_.t_us = t_us_;  mag_.field_ut = {m.mag[0], m.mag[1], m.mag[2]};  mag_.valid = true; }
        if (m.flags & hitl::NEW_GPS)  {
            gps_.t_us = t_us_;  gps_.lat_deg = m.lat;  gps_.lon_deg = m.lon;  gps_.alt_m = m.alt;
            gps_.vel_ned = {m.vel[0], m.vel[1], m.vel[2]};  gps_.fix_type = m.fix;  gps_.satellites = m.sats;  gps_.valid = true;
        }
    }
    // The PC says what the pilot wants. Act only when that CHANGES, so the board flies its own loops in between.
    void command(const hitl::SensorMsg& m) {
        using Mode = Flight::Mode;
        f_->set_attitude_target(m.throttle, m.roll, m.pitch, m.yaw);
        const Mode want = (Mode)m.mode;
        const int group = (want == Mode::Hold || want == Mode::TakingOff) ? 1 : want == Mode::Landing ? 2 : 0;
        const bool a = m.armed, w = m.waiting;
        if (a == armed_ && w == waiting_ && group == group_ && (group != 1 || m.target_m == target_)) return;
        const bool same_target = m.target_m == target_;
        armed_ = a;  waiting_ = w;  group_ = group;  target_ = m.target_m;
        if (!a) { f_->disarm();  return; }
        if (w) { f_->arm();  return; }
        if (!f_->armed() || f_->waiting()) f_->takeoff_to(m.target_m);
        if (group == 1) { if (!(f_->mode() == Mode::TakingOff && same_target) && !(want == Mode::TakingOff && f_->mode() == Mode::TakingOff)) f_->hold_height(m.target_m); }
        else if (group == 2) f_->land();
        else f_->fly_by_stick();
    }
    alignas(Flight) unsigned char mem_[sizeof(Flight)];
    Flight* f_ = nullptr;
    alignas(MavVehicle) unsigned char mav_mem_[sizeof(MavVehicle)];
    MavVehicle* mav_ = nullptr;  BoardWire wire_;
    hitl::Decoder dec_;  hitl::CfgMsg cfg_{};  bool have_cfg_ = false;
    uint64_t t_us_ = 0;  ImuSample imu_;  BaroSample baro_;  MagSample mag_;  GpsSample gps_;  MotorCommand motors_;
    bool armed_ = false, waiting_ = false;  int group_ = 0;  float target_ = 0;
};
