# sens04.py: piece M7c. libs/sensor_view.h: several IMUs, compasses and barometers (a Cube Orange has three IMUs), how well they agree,
# the tilt each IMU feels from gravity, and a rolling record (Trace) for graphs. Also registers tests/test_sensor_multi.cpp.
# Checks first; changes nothing if an anchor is missing or appears twice.
import shutil, sys
vp, cp = "libs/sensor_view.h", "CMakeLists.txt"
v = open(vp).read(); c = open(cp).read()
if "struct Trace" in v:
    print("already patched"); sys.exit(0)
HELP = '''// SCALED_IMU2 and SCALED_IMU3 (ids 116, 129) have the same fields as SCALED_IMU: the second and third IMU of a board that has them
inline void decode_scaled_imu(const MsgStat& m, const char* name, uint64_t now_us, Imu& imu, Mag& mag) {
    const auto f = mavinspect::fields(m.id, m.payload.data(), m.payload.size());  const double g = 9.80665;
    imu.have = true;  imu.age_s = age_of(m, now_us);  imu.source = name;
    imu.ax = num(f, "xacc") * g / 1000;  imu.ay = num(f, "yacc") * g / 1000;  imu.az = num(f, "zacc") * g / 1000;
    imu.gx = num(f, "xgyro") * 0.0572958;  imu.gy = num(f, "ygyro") * 0.0572958;  imu.gz = num(f, "zgyro") * 0.0572958;
    imu.temp_c = num(f, "temperature") / 100;  imu.temp_ok = num(f, "temperature") != 0;
    mag.have = true;  mag.age_s = imu.age_s;  mag.source = name;
    mag.x = num(f, "xmag") * 0.1;  mag.y = num(f, "ymag") * 0.1;  mag.z = num(f, "zmag") * 0.1;
}

inline Sensors read(const std::vector<MsgStat>& stats, uint64_t now_us) {'''
FILL = '''    s.imus[0] = s.imu;  s.mags[0] = s.mag;  s.baros[0] = s.baro;                                   // the first of each (the fields above); the others when the board has them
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

inline const char* fix_name(int f) {'''
MORE = '''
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

}  // namespace sensorview'''
E = [("    std::string source;                                   // the MAVLink message the numbers came from\n};",
      "    std::string source;                                   // the MAVLink message the numbers came from\n    uint64_t stamp_us = 0;                                // when it arrived (the ground station's clock): changes with every new message\n};"),
     ("    bool have_status = false;  std::vector<Health> health;\n};", "    bool have_status = false;  std::vector<Health> health;\n    Imu imus[3];  Mag mags[3];  Baro baros[3];                     // up to three of each (a Cube Orange has three IMUs); index 0 is the same as imu, mag, baro above\n};"),
     ("inline Sensors read(const std::vector<MsgStat>& stats, uint64_t now_us) {", HELP),
     ("    return s;\n}\n\ninline const char* fix_name(int f) {", FILL),
     ("}  // namespace sensorview", MORE.lstrip("\n"))]
for a, b in E:
    if v.count(a) != 1:
        print("anchor not found exactly once in libs/sensor_view.h:\n  " + a.strip()[:70] + "\n(is sens03.py done?) nothing changed"); sys.exit(1)
reg_anchor = [l for l in c.split("\n") if "quad_test(test_sensor_view" in l]
if len(reg_anchor) != 1:
    print("the test_sensor_view line was not found exactly once (is sens03.py done?); nothing changed"); sys.exit(1)
shutil.copy(vp, vp + ".bak_sens04"); shutil.copy(cp, cp + ".bak_sens04")
for a, b in E: v = v.replace(a, b)
lines = c.split("\n"); at = lines.index(reg_anchor[0])
lines.insert(at + 1, "quad_test(test_sensor_multi mavlink_link)         # piece M7c: three IMUs, agreement, graph traces")
open(vp, "w").write(v); open(cp, "w").write("\n".join(lines))
print("patched libs/sensor_view.h and CMakeLists.txt")
