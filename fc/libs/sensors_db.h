// sensors_db.h: the sensor catalogue (piece 59b): IMU, barometer, magnetometer and other sensors read from four CSV files in config/parts/.
// Same rule as parts_db.h: an empty cell means "not known" and reads as -1. Nothing is guessed. No graphics, no simulator.
#pragma once
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>
#include "parts_db.h"

namespace parts {
// One CSV file held as it is: a header row of column names and the data rows. The GUI can show any column by name.
struct Table {
    std::vector<std::string> head;
    std::vector<std::vector<std::string>> rows;
    int col(const std::string& name) const { for (size_t i = 0; i < head.size(); ++i) if (head[i] == name) return (int)i;  return -1; }
    std::string str(size_t r, const std::string& name) const { int c = col(name);  return (c < 0 || r >= rows.size()) ? std::string() : rows[r][(size_t)c]; }
    double val(size_t r, const std::string& name) const { return num(str(r, name)); }
    int find(const std::string& id) const { for (size_t r = 0; r < rows.size(); ++r) if (rows[r][0] == id) return (int)r;  return -1; }
};

// Loads one table. Skips blank and '#' lines. Every row must have as many cells as the header.
inline bool load_table(const std::string& path, Table* t, std::string* err) {
    t->head.clear();  t->rows.clear();
    std::ifstream in(path);
    if (!in) { *err = "cannot open " + path;  return false; }
    std::string line;  int n = 0;
    while (std::getline(in, line)) {
        ++n;
        if (line.empty() || line[0] == '#' || line == "\r") continue;
        auto f = split_line(line);
        if (t->head.empty()) { t->head = f;  continue; }
        if (f.size() != t->head.size()) { *err = path + " line " + std::to_string(n) + ": " + std::to_string(f.size()) + " cells, need " + std::to_string(t->head.size());  return false; }
        t->rows.push_back(f);
    }
    return !t->head.empty();
}

struct SensorDb {
    Table imus, baros, mags, others;
    std::string error;
    bool load(const std::string& dir) {
        error.clear();
        return load_table(dir + "/imus.csv", &imus, &error) && load_table(dir + "/baros.csv", &baros, &error) &&
               load_table(dir + "/mags.csv", &mags, &error) && load_table(dir + "/other_sensors.csv", &others, &error);
    }
};

// Noise numbers in the units the filters use.
inline double gyro_noise_rad_s_rthz(double mdps) { return known(mdps) ? mdps * 1e-3 * 0.017453292519943295 : -1.0; }
inline double accel_noise_mps2_rthz(double ug)   { return known(ug) ? ug * 1e-6 * 9.80665 : -1.0; }
// Noise you actually see: density x sqrt(bandwidth). Bandwidth in Hz.
inline double rms_from_density(double density, double bandwidth_hz) { return known(density) ? density * std::sqrt(bandwidth_hz) : -1.0; }
// Near sea level 1 m of height is about 12 Pa of pressure (air density 1.225 kg/m3 x g).
inline double pascal_to_metres(double pa) { return known(pa) ? pa / (1.225 * 9.80665) : -1.0; }
}  // namespace parts
