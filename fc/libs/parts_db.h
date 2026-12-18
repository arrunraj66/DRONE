// parts_db.h: the parts catalogue (piece 59): motors, bench-test rows and ESCs read from three plain CSV files in config/parts/.
// No graphics, no simulator. The DESIGN page and the tests both use it. An empty cell means "not known": it is NEVER guessed, it reads as -1.
// A part's tag says how far to trust it: table (maker's load test), maker (maker page), shop (shop page only), rating-from-name.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace parts {
inline bool known(double v) { return v >= 0; }

struct Motor {
    std::string id, maker, model, prop, esc, tag, source;
    double kv = -1, mass_g = -1, r_mohm = -1, idle_a = -1, idle_v = -1, cont_a = -1, peak_a = -1, power_w = -1, claim_thrust_g = -1;
    int cells_min = -1, cells_max = -1;
};
struct MotorTest { std::string motor_id, prop, note;  double volts = -1, throttle = -1, thrust_g = -1, current_a = -1, rpm = -1, power_w = -1; };
struct Esc {
    std::string id, maker, model, bec, firmware, tag, source;
    double cont_a = -1, peak_a = -1, mass_g = -1;
    int cells_min = -1, cells_max = -1, channels = -1;
};

inline std::vector<std::string> split_line(const std::string& s) {
    std::vector<std::string> out;  std::string cur;
    for (char c : s) { if (c == ',') { out.push_back(cur);  cur.clear(); } else if (c != '\r') cur += c; }
    out.push_back(cur);
    return out;
}
inline double num(const std::string& s) { return s.empty() ? -1.0 : std::atof(s.c_str()); }

// Reads a CSV: skips blank lines and lines starting with '#', the first other line is the header. Returns the rows; *err is set on a wrong column count.
inline std::vector<std::vector<std::string>> read_csv(const std::string& path, size_t cols, std::string* err) {
    std::vector<std::vector<std::string>> rows;
    std::ifstream in(path);
    if (!in) { *err = "cannot open " + path;  return rows; }
    std::string line;  bool header = true;  int n = 0;
    while (std::getline(in, line)) {
        ++n;
        if (line.empty() || line[0] == '#' || line == "\r") continue;
        if (header) { header = false;  continue; }
        auto f = split_line(line);
        if (f.size() != cols) { *err = path + " line " + std::to_string(n) + ": " + std::to_string(f.size()) + " columns, need " + std::to_string(cols);  return {}; }
        rows.push_back(f);
    }
    return rows;
}

struct Db {
    std::vector<Motor> motors;  std::vector<MotorTest> tests;  std::vector<Esc> escs;
    std::string error;

    bool load(const std::string& dir) {
        motors.clear();  tests.clear();  escs.clear();  error.clear();
        std::vector<std::vector<std::string>> motor_rows = read_csv(dir + "/motors.csv", 18, &error);
        if (error.empty() && std::ifstream(dir + "/my_motors.csv").good()) {   // optional: motors added in the BUILD tab
            auto mine = read_csv(dir + "/my_motors.csv", 18, &error);
            motor_rows.insert(motor_rows.end(), mine.begin(), mine.end());
        }
        if (!error.empty()) return false;
        for (auto& f : motor_rows) {
            Motor m;  m.id = f[0];  m.maker = f[1];  m.model = f[2];  m.kv = num(f[3]);  m.mass_g = num(f[4]);  m.r_mohm = num(f[5]);  m.idle_a = num(f[6]);
            m.idle_v = num(f[7]);  m.cont_a = num(f[8]);  m.peak_a = num(f[9]);  m.power_w = num(f[10]);  m.cells_min = (int)num(f[11]);  m.cells_max = (int)num(f[12]);
            m.claim_thrust_g = num(f[13]);  m.prop = f[14];  m.esc = f[15];  m.tag = f[16];  m.source = f[17];  motors.push_back(m);
        }
        if (!error.empty()) return false;
        for (auto& f : read_csv(dir + "/motor_tests.csv", 9, &error)) {
            MotorTest t;  t.motor_id = f[0];  t.volts = num(f[1]);  t.prop = f[2];  t.throttle = num(f[3]);  t.thrust_g = num(f[4]);
            t.current_a = num(f[5]);  t.rpm = num(f[6]);  t.power_w = num(f[7]);  t.note = f[8];  tests.push_back(t);
        }
        if (!error.empty()) return false;
        for (auto& f : read_csv(dir + "/escs.csv", 13, &error)) {
            Esc e;  e.id = f[0];  e.maker = f[1];  e.model = f[2];  e.cont_a = num(f[3]);  e.peak_a = num(f[4]);  e.cells_min = (int)num(f[5]);  e.cells_max = (int)num(f[6]);
            e.mass_g = num(f[7]);  e.bec = f[8];  e.firmware = f[9];  e.channels = (int)num(f[10]);  e.tag = f[11];  e.source = f[12];  escs.push_back(e);
        }
        return error.empty();
    }
    const Motor* motor(const std::string& id) const { for (auto& m : motors) if (m.id == id) return &m;  return nullptr; }
    const Esc* esc_by_model(const std::string& model) const { for (auto& e : escs) if (e.model == model) return &e;  return nullptr; }
    // the bench row with the most thrust, or nullptr when the maker gave no table
    const MotorTest* strongest_test(const std::string& motor_id) const {
        const MotorTest* best = nullptr;
        for (auto& t : tests) if (t.motor_id == motor_id && known(t.thrust_g) && (!best || t.thrust_g > best->thrust_g)) best = &t;
        return best;
    }
    // the strongest row measured at full throttle (100 percent): only that row says what the motor can do at most
    const MotorTest* full_throttle_test(const std::string& motor_id) const {
        const MotorTest* best = nullptr;
        for (auto& t : tests) if (t.motor_id == motor_id && known(t.thrust_g) && t.throttle >= 99.5 && (!best || t.thrust_g > best->thrust_g)) best = &t;
        return best;
    }
};

inline double grams_to_newtons(double g) { return g * 0.00980665; }
// What a motor turns at with nothing on it: KV x volts. With a propeller it is lower (see the bench rows).
inline double noload_rpm(const Motor& m, double volts) { return known(m.kv) ? m.kv * volts : -1.0; }
// Best known maximum push of one motor in newtons: a FULL-throttle bench row if there is one (part-throttle rows understate), otherwise the maker's headline claim, otherwise -1.
inline double max_thrust_n(const Db& db, const Motor& m) {
    if (const MotorTest* t = db.full_throttle_test(m.id)) return grams_to_newtons(t->thrust_g);
    return known(m.claim_thrust_g) ? grams_to_newtons(m.claim_thrust_g) : -1.0;
}
// Plain-words problems with a motor + ESC pair. Empty list = nothing found (which is not a promise that it works).
inline std::vector<std::string> pair_warnings(const Motor& m, const Esc& e) {
    std::vector<std::string> w;
    if (known(m.cells_min) && known(m.cells_max) && known(e.cells_min) && known(e.cells_max) && (m.cells_max < e.cells_min || e.cells_max < m.cells_min))
        w.push_back("battery cell counts do not overlap");
    const double need = known(m.cont_a) ? m.cont_a : m.peak_a;
    if (known(need) && known(e.cont_a) && e.cont_a < need) w.push_back("ESC rating is below the motor's current rating");
    return w;
}
}  // namespace parts
