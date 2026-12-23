// sensor_view.h: turn the MAVLink messages the link has collected into live sensor readings for the SETUP page (piece M7b):
// accelerometer and gyro, compass, barometer, GPS, vibration, which sensors the board calls healthy, and the radio channels.
// It reads the newest copy of each message from GcsLink::msg_stats(), so it works the same for our simulator and for an ArduPilot board.
// No window, no wire. Include this header BEFORE any other MAVLink header (mav_inspect.h needs that).
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <vector>
#include "mav_inspect.h"
#include "mav_gcs.h"

namespace sensorview {

struct Reading {
    bool have = false;  double age_s = 1e9;               // have: a message with these numbers has arrived; age_s: how long ago
    std::string source;                                   // the MAVLink message the numbers came from
    uint64_t stamp_us = 0;                                // when it arrived (the ground station's clock): changes with every new message
};
struct Imu : Reading { double ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0, temp_c = 0;  bool temp_ok = false; };   // m/s^2, deg/s
struct Mag : Reading { double x = 0, y = 0, z = 0;  double magnitude() const { return std::sqrt(x * x + y * y + z * z); } };   // microtesla
struct Baro : Reading { double hpa = 0, temp_c = 0;  bool temp_ok = false; };
struct Gps : Reading { int fix = 0, sats = 0;  double hdop = 0, lat = 0, lon = 0, alt_m = 0; };
struct Vib : Reading { double x = 0, y = 0, z = 0;  long clip[3] = {0, 0, 0}; };            // m/s^2 (rms), clipping counts
struct Health { const char* name;  bool present, enabled, healthy; };
struct Rc : Reading { int ch[8] = {0, 0, 0, 0, 0, 0, 0, 0};  int rssi = -1; };               // microseconds (1000 to 2000), rssi 0 to 254

struct Sensors {
    Imu imu;  Mag mag;  Baro baro;  Gps gps;  Vib vib;  Rc rc;
    bool have_status = false;  std::vector<Health> health;
    Imu imus[3];  Mag mags[3];  Baro baros[3];                     // up to three of each (a Cube Orange has three IMUs); index 0 is the same as imu, mag, baro above
};

// which bit of SYS_STATUS means what (the MAVLink MAV_SYS_STATUS_SENSOR list; the ones a pilot cares about)
inline const std::vector<std::pair<uint32_t, const char*>>& health_bits() {
    static const std::vector<std::pair<uint32_t, const char*>> b = {
        {1u << 0, "gyro"}, {1u << 1, "accelerometer"}, {1u << 2, "compass"}, {1u << 3, "barometer"}, {1u << 4, "airspeed"}, {1u << 5, "GPS"},
        {1u << 6, "optical flow"}, {1u << 8, "rangefinder"}, {1u << 16, "radio receiver"}, {1u << 17, "gyro 2"}, {1u << 18, "accelerometer 2"}, {1u << 19, "compass 2"},
        {1u << 21, "attitude estimate"}, {1u << 24, "logging"}, {1u << 25, "battery"}, {1u << 28, "pre-arm checks"}};
    return b;
}

inline const MsgStat* find_msg(const std::vector<MsgStat>& v, uint32_t id) {
    const MsgStat* best = nullptr;
    for (const MsgStat& m : v) if (m.id == id && (!best || m.last_us > best->last_us)) best = &m;
    return best;
}
inline double num(const std::vector<std::pair<std::string, std::string>>& f, const char* name, double dflt = 0) {
    for (const auto& p : f) if (p.first == name) return std::strtod(p.second.c_str(), nullptr);
    return dflt;
}
inline double age_of(const MsgStat& m, uint64_t now_us) { return now_us > m.last_us ? (double)(now_us - m.last_us) * 1e-6 : 0.0; }

// SCALED_IMU2 and SCALED_IMU3 (ids 116, 129) have the same fields as SCALED_IMU: the second and third IMU of a board that has them
inline void decode_scaled_imu(const MsgStat& m, const char* name, uint64_t now_us, Imu& imu, Mag& mag) {
    const auto f = mavinspect::fields(m.id, m.payload.data(), m.payload.size());  const double g = 9.80665;
    imu.have = true;  imu.age_s = age_of(m, now_us);  imu.source = name;
    imu.ax = num(f, "xacc") * g / 1000;  imu.ay = num(f, "yacc") * g / 1000;  imu.az = num(f, "zacc") * g / 1000;
    imu.gx = num(f, "xgyro") * 0.0572958;  imu.gy = num(f, "ygyro") * 0.0572958;  imu.gz = num(f, "zgyro") * 0.0572958;
    imu.temp_c = num(f, "temperature") / 100;  imu.temp_ok = num(f, "temperature") != 0;
    mag.have = true;  mag.age_s = imu.age_s;  mag.source = name;
    mag.x = num(f, "xmag") * 0.1;  mag.y = num(f, "ymag") * 0.1;  mag.z = num(f, "zmag") * 0.1;
}

inline Sensors read(const std::vector<MsgStat>& stats, uint64_t now_us) {
    Sensors s;
    auto fields = [&](const MsgStat* m) { return mavinspect::fields(m->id, m->payload.data(), m->payload.size()); };
    // accelerometer, gyro, compass: SCALED_IMU (26) first, then RAW_IMU (27) (both milli-g, milli-rad/s, milli-gauss), then HIGHRES_IMU (105, SI units)
    if (const MsgStat* m = find_msg(stats, 26)) {
        auto f = fields(m);  const double g = 9.80665;
        s.imu.have = true;  s.imu.age_s = age_of(*m, now_us);  s.imu.source = "SCALED_IMU";
        s.imu.ax = num(f, "xacc") * g / 1000;  s.imu.ay = num(f, "yacc") * g / 1000;  s.imu.az = num(f, "zacc") * g / 1000;
        s.imu.gx = num(f, "xgyro") * 0.0572958;  s.imu.gy = num(f, "ygyro") * 0.0572958;  s.imu.gz = num(f, "zgyro") * 0.0572958;
        s.imu.temp_c = num(f, "temperature") / 100;  s.imu.temp_ok = num(f, "temperature") != 0;
        s.mag.have = true;  s.mag.age_s = s.imu.age_s;  s.mag.source = "SCALED_IMU";
        s.mag.x = num(f, "xmag") * 0.1;  s.mag.y = num(f, "ymag") * 0.1;  s.mag.z = num(f, "zmag") * 0.1;
    } else if (const MsgStat* r = find_msg(stats, 27)) {
        auto f = fields(r);  const double g = 9.80665;
        s.imu.have = true;  s.imu.age_s = age_of(*r, now_us);  s.imu.source = "RAW_IMU";
        s.imu.ax = num(f, "xacc") * g / 1000;  s.imu.ay = num(f, "yacc") * g / 1000;  s.imu.az = num(f, "zacc") * g / 1000;
        s.imu.gx = num(f, "xgyro") * 0.0572958;  s.imu.gy = num(f, "ygyro") * 0.0572958;  s.imu.gz = num(f, "zgyro") * 0.0572958;
        s.imu.temp_c = num(f, "temperature") / 100;  s.imu.temp_ok = num(f, "temperature") != 0;
        s.mag.have = true;  s.mag.age_s = s.imu.age_s;  s.mag.source = "RAW_IMU";
        s.mag.x = num(f, "xmag") * 0.1;  s.mag.y = num(f, "ymag") * 0.1;  s.mag.z = num(f, "zmag") * 0.1;
    } else if (const MsgStat* h = find_msg(stats, 105)) {
        auto f = fields(h);
        s.imu.have = true;  s.imu.age_s = age_of(*h, now_us);  s.imu.source = "HIGHRES_IMU";
        s.imu.ax = num(f, "xacc");  s.imu.ay = num(f, "yacc");  s.imu.az = num(f, "zacc");
        s.imu.gx = num(f, "xgyro") * 57.29578;  s.imu.gy = num(f, "ygyro") * 57.29578;  s.imu.gz = num(f, "zgyro") * 57.29578;
        s.imu.temp_c = num(f, "temperature");  s.imu.temp_ok = true;
        s.mag.have = true;  s.mag.age_s = s.imu.age_s;  s.mag.source = "HIGHRES_IMU";
        s.mag.x = num(f, "xmag") * 100;  s.mag.y = num(f, "ymag") * 100;  s.mag.z = num(f, "zmag") * 100;                       // gauss to microtesla
    }
    if (const MsgStat* m = find_msg(stats, 29)) {
        auto f = fields(m);
        s.baro.have = true;  s.baro.age_s = age_of(*m, now_us);  s.baro.source = "SCALED_PRESSURE";
        s.baro.hpa = num(f, "press_abs");  s.baro.temp_c = num(f, "temperature") / 100;  s.baro.temp_ok = true;
    }
    if (const MsgStat* m = find_msg(stats, 24)) {
        auto f = fields(m);
        s.gps.have = true;  s.gps.age_s = age_of(*m, now_us);  s.gps.source = "GPS_RAW_INT";
        s.gps.fix = (int)num(f, "fix_type");  s.gps.sats = (int)num(f, "satellites_visible");  s.gps.hdop = num(f, "eph") / 100;
        s.gps.lat = num(f, "lat") * 1e-7;  s.gps.lon = num(f, "lon") * 1e-7;  s.gps.alt_m = num(f, "alt") / 1000;
        if (num(f, "eph") >= 65535) s.gps.hdop = 0;                                                                         // 65535 = unknown
    }
    if (const MsgStat* m = find_msg(stats, 241)) {
        auto f = fields(m);
        s.vib.have = true;  s.vib.age_s = age_of(*m, now_us);  s.vib.source = "VIBRATION";
        s.vib.x = num(f, "vibration_x");  s.vib.y = num(f, "vibration_y");  s.vib.z = num(f, "vibration_z");
        s.vib.clip[0] = (long)num(f, "clipping_0");  s.vib.clip[1] = (long)num(f, "clipping_1");  s.vib.clip[2] = (long)num(f, "clipping_2");
    }
    if (const MsgStat* m = find_msg(stats, 65)) {
        auto f = fields(m);
        s.rc.have = true;  s.rc.age_s = age_of(*m, now_us);  s.rc.source = "RC_CHANNELS";
        for (int i = 0; i < 8; ++i) s.rc.ch[i] = (int)num(f, (std::string("chan") + std::to_string(i + 1) + "_raw").c_str());
        s.rc.rssi = (int)num(f, "rssi", -1);
    }
    if (const MsgStat* m = find_msg(stats, 1)) {
        auto f = fields(m);
        const uint32_t present = (uint32_t)num(f, "onboard_control_sensors_present"), enabled = (uint32_t)num(f, "onboard_control_sensors_enabled"), healthy = (uint32_t)num(f, "onboard_control_sensors_health");
        s.have_status = true;
        for (const auto& b : health_bits()) if (present & b.first) s.health.push_back({b.second, true, (enabled & b.first) != 0, (healthy & b.first) != 0});
    }
    s.imus[0] = s.imu;  s.mags[0] = s.mag;  s.baros[0] = s.baro;                                   // the first of each (the fields above); the others when the board has them
    for (int k = 0; k < 2; ++k) {
        static const uint32_t imu_ids[2] = {116, 129}, baro_ids[2] = {137, 143};
        static const char* imu_names[2] = {"SCALED_IMU2", "SCALED_IMU3"}, *baro_names[2] = {"SCALED_PRESSURE2", "SCALED_PRESSURE3"};
        if (const MsgStat* m = find_msg(stats, imu_ids[k])) decode_scaled_imu(*m, imu_names[k], now_us, s.imus[k + 1], s.mags[k + 1]);
        if (const MsgStat* m = find_msg(stats, baro_ids[k])) {
            const auto f = mavinspect::fields(m->id, m->payload.data(), m->payload.size());
            Baro& b = s.baros[k + 1];  b.have = true;  b.age_s = age_of(*m, now_us);  b.source = baro_names[k];
            b.hpa = num(f, "press_abs");  b.temp_c = num(f, "temperature") / 100;  b.temp_ok = true;
        }
    }
    auto stamp = [&](Reading& r) { r.stamp_us = r.have ? now_us - (uint64_t)std::llround(r.age_s * 1e6) : 0; };      // exact: age is a whole number of microseconds
    for (int i = 0; i < 3; ++i) { stamp(s.imus[i]);  stamp(s.mags[i]);  stamp(s.baros[i]); }
    return s;
}

inline const char* fix_name(int f) {
    switch (f) {
        case 0: return "no GPS";  case 1: return "no fix";  case 2: return "2D fix";  case 3: return "3D fix";  case 4: return "3D + DGPS";
        case 5: return "RTK float";  case 6: return "RTK fixed";  default: return "other";
    }
}

// Plain-words judgements for the page (a number alone does not tell a beginner whether it is fine).
// Accelerometer: standing still it must read about 1 g in total (9.81 m/s^2).
inline const char* accel_verdict(const Imu& i) {
    if (!i.have) return "no data";
    const double g = std::sqrt(i.ax * i.ax + i.ay * i.ay + i.az * i.az);
    return std::fabs(g - 9.81) < 1.0 ? "total near 1 g: plausible when still" : "total is not 1 g: moving, or the sensor is off";
}
// Compass: the earth's field is about 25 to 65 microtesla anywhere on the surface.
inline const char* mag_verdict(const Mag& m) {
    if (!m.have) return "no data";
    const double b = m.magnitude();
    if (b < 15 || b > 80) return "outside 15 to 80 uT: iron nearby, or not calibrated";
    return "inside the normal 25 to 65 uT range (roughly)";
}
// Barometer: sea-level pressure is about 1013 hPa and falls about 12 hPa per 100 m of height; places on earth range from about 300 to 1090 hPa.
inline const char* baro_verdict(const Baro& b) {
    if (!b.have) return "no data";
    return b.hpa > 300 && b.hpa < 1090 ? "believable for somewhere on earth" : "outside what the air can do: sensor fault";
}
// Vibration: a common rule of thumb is that below 30 m/s^2 is fine and above 60 is a problem.
inline const char* vib_verdict(const Vib& v) {
    if (!v.have) return "no data";
    const double w = std::fmax(v.x, std::fmax(v.y, v.z));
    return w < 30 ? "low" : w < 60 ? "high: check the propellers and mounting" : "very high: do not fly";
}

// ---- several sensors of one kind ----
inline int count_have(const Imu* a) { int n = 0;  for (int i = 0; i < 3; ++i) n += a[i].have ? 1 : 0;  return n; }

// the tilt an IMU feels from gravity alone, in degrees (valid only while the drone is still): level reads 0, 0
inline void tilt_deg(const Imu& i, double& roll, double& pitch) {
    roll = std::atan2(-i.ay, -i.az) * 57.29578;
    pitch = std::atan2(i.ax, std::sqrt(i.ay * i.ay + i.az * i.az)) * 57.29578;
}

// how far apart the IMUs read: the biggest gap between any two, for acceleration (m/s^2) and turn rate (deg/s)
struct Agreement { int n = 0;  double accel_gap = 0, gyro_gap = 0;  bool agree = true; };
inline Agreement agreement(const Imu* a) {
    Agreement r;  r.n = count_have(a);
    for (int i = 0; i < 3; ++i) for (int j = i + 1; j < 3; ++j) {
        if (!a[i].have || !a[j].have) continue;
        r.accel_gap = std::fmax(r.accel_gap, std::sqrt((a[i].ax - a[j].ax) * (a[i].ax - a[j].ax) + (a[i].ay - a[j].ay) * (a[i].ay - a[j].ay) + (a[i].az - a[j].az) * (a[i].az - a[j].az)));
        r.gyro_gap = std::fmax(r.gyro_gap, std::sqrt((a[i].gx - a[j].gx) * (a[i].gx - a[j].gx) + (a[i].gy - a[j].gy) * (a[i].gy - a[j].gy) + (a[i].gz - a[j].gz) * (a[i].gz - a[j].gz)));
    }
    r.agree = r.accel_gap < 0.8 && r.gyro_gap < 3.0;
    return r;
}
inline const char* agreement_text(const Agreement& r) {
    if (r.n < 2) return "only one IMU reports: nothing to compare";
    return r.agree ? "the IMUs agree" : "the IMUs DISAGREE: one may be loose, hot or faulty (or the drone is being shaken)";
}
// barometers: gap in hPa between the highest and the lowest (1 hPa is about 8 m of height)
inline double baro_gap(const Baro* b) {
    double lo = 1e9, hi = -1e9;  int n = 0;
    for (int i = 0; i < 3; ++i) if (b[i].have) { lo = std::fmin(lo, b[i].hpa);  hi = std::fmax(hi, b[i].hpa);  ++n; }
    return n < 2 ? 0.0 : hi - lo;
}

// A rolling record of 6 numbers (3 axes of two kinds) for the graphs. A sample is added only when a NEW message arrived (its stamp changed),
// and samples older than window_s are dropped.
struct Trace {
    std::vector<double> t, v[6];  double window_s = 10.0;  uint64_t last_stamp = 0;
    bool add(double now_s, uint64_t stamp_us, const double* vals) {
        if (stamp_us == last_stamp) return false;
        last_stamp = stamp_us;  t.push_back(now_s);  for (int k = 0; k < 6; ++k) v[k].push_back(vals[k]);
        size_t cut = 0;  while (cut < t.size() && t[cut] < now_s - window_s) ++cut;
        if (cut) { t.erase(t.begin(), t.begin() + (long)cut);  for (int k = 0; k < 6; ++k) v[k].erase(v[k].begin(), v[k].begin() + (long)cut); }
        return true;
    }
    void clear() { t.clear();  for (auto& x : v) x.clear();  last_stamp = 0; }
};

}  // namespace sensorview
