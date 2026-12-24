// hitl_host.h: the PC side of HITL: send the simulated sensors, wait for the board's motor numbers.
#pragma once
#include <unistd.h>
#include <chrono>
#include <memory>
#include <string>
#include "flight.h"
#include "hal_sim.h"
#include "hitl_proto.h"
#include "serial_transport.h"

class HitlHost {
public:
    hitl::ActMsg act{};                  // the board's last answer
    double round_ms = 0;                 // send to answer, smoothed
    std::string error;
    bool connected() const { return (bool)port_; }
    void disconnect() { port_.reset(); }

    bool connect(const std::string& path, const Params& p, int baud = 921600) {
        port_ = std::make_unique<SerialTransport>(path, baud);
        if (!port_->ok()) { port_.reset();  error = "cannot open " + path;  return false; }
        hitl::CfgMsg c{};
        c.hover = p.hover_throttle;  c.climb = p.takeoff_climb;
        for (int i = 0; i < 4; ++i) { c.mix[i] = p.mixer.roll[i];  c.mix[4 + i] = p.mixer.pitch[i];  c.mix[8 + i] = p.mixer.yaw[i]; }
        const Quat q = p.mag_mount.q_body_from_sensor;  const Vec3 o = p.mag_mount.offset;
        c.mag_q[0] = q.w;  c.mag_q[1] = q.x;  c.mag_q[2] = q.y;  c.mag_q[3] = q.z;
        c.mag_off[0] = o.x;  c.mag_off[1] = o.y;  c.mag_off[2] = o.z;
        const uint8_t wake = 0;  port_->send(&wake, 1);           // ends any half frame from before
        baro_t_ = mag_t_ = gps_t_ = 0;
        for (int tries = 0; tries < 3; ++tries)
            if (exchange(hitl::CFG, &c, sizeof c, 300)) { error.clear();  return true; }
        port_.reset();  error = "no answer from the board";
        return false;
    }
    // One flight tick: give the board what the sensors say and what the pilot wants; its motors are in act.motor.
    bool step(HalSim& hal, const Flight& f, double throttle, double roll, double pitch, double yaw) {
        if (!port_) return false;
        hitl::SensorMsg m{};
        const ImuSample i = hal.read_imu();  const BaroSample b = hal.read_baro();
        const MagSample g = hal.read_mag();  const GpsSample s = hal.read_gps();
        m.t_us = hal.now_us();
        m.armed = f.armed();  m.waiting = f.waiting();  m.mode = (uint8_t)f.mode();  m.target_m = (float)f.height_target();
        m.throttle = (float)throttle;  m.roll = (float)roll;  m.pitch = (float)pitch;  m.yaw = (float)yaw;
        m.gyro[0] = (float)i.gyro.x;  m.gyro[1] = (float)i.gyro.y;  m.gyro[2] = (float)i.gyro.z;
        m.accel[0] = (float)i.accel.x;  m.accel[1] = (float)i.accel.y;  m.accel[2] = (float)i.accel.z;
        if (b.valid && b.t_us != baro_t_) { baro_t_ = b.t_us;  m.flags |= hitl::NEW_BARO;  m.baro_pa = (float)b.pressure_pa; }
        if (g.valid && g.t_us != mag_t_) { mag_t_ = g.t_us;  m.flags |= hitl::NEW_MAG;  m.mag[0] = (float)g.field_ut.x;  m.mag[1] = (float)g.field_ut.y;  m.mag[2] = (float)g.field_ut.z; }
        if (s.valid && s.t_us != gps_t_) {
            gps_t_ = s.t_us;  m.flags |= hitl::NEW_GPS;  m.lat = s.lat_deg;  m.lon = s.lon_deg;  m.alt = (float)s.alt_m;
            m.vel[0] = (float)s.vel_ned.x;  m.vel[1] = (float)s.vel_ned.y;  m.vel[2] = (float)s.vel_ned.z;
            m.fix = (uint8_t)s.fix_type;  m.sats = (uint8_t)s.satellites;
        }
        if (!exchange(hitl::SENSORS, &m, sizeof m, 100)) {
            if (++missed_ >= 3) { port_.reset();  error = "the board stopped answering"; }
            return false;
        }
        missed_ = 0;
        MotorCommand out;  for (int k = 0; k < 4; ++k) out.u[k] = act.motor[k];
        hal.write_motors(out);                           // the BOARD's motors drive the simulated drone
        return true;
    }
private:
    bool exchange(uint8_t type, const void* p, size_t n, int timeout_ms) {
        using Clock = std::chrono::steady_clock;
        uint8_t wire[hitl::MAX_WIRE], in[256];
        const uint16_t seq = ++seq_;
        const auto t0 = Clock::now();
        port_->send(wire, hitl::encode(type, seq, p, n, wire));
        while (Clock::now() - t0 < std::chrono::milliseconds(timeout_ms)) {
            const size_t got = port_->recv(in, sizeof in);
            bool done = false;
            for (size_t k = 0; k < got; ++k)
                if (dec_.feed(in[k]) && dec_.type == hitl::ACT && dec_.seq == seq && dec_.len == sizeof act) { memcpy(&act, dec_.payload(), sizeof act);  done = true; }
            if (done) {
                const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
                round_ms = round_ms > 0 ? 0.98 * round_ms + 0.02 * ms : ms;
                return true;
            }
            if (!got) ::usleep(50);
        }
        return false;
    }
    std::unique_ptr<SerialTransport> port_;
    hitl::Decoder dec_;
    uint16_t seq_ = 0;  int missed_ = 0;
    uint64_t baro_t_ = 0, mag_t_ = 0, gps_t_ = 0;
};
