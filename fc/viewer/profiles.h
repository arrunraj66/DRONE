// profiles.h: named sets of PID gains, kept on disk so a tuning you like can be brought back.
// Stored in ~/.config/drone_cube/profiles/NAME.pid as plain "key = value" lines (readable, diffable, editable).
// No screen code in here, so it can be tested on its own.
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "attitude_ctrl.h"
#include "rate.h"

namespace profiles {

namespace fs = std::filesystem;

struct Gains { RateParams rate;  AttitudeParams att; };

inline bool same(const Gains& a, const Gains& b) {
    auto e = [](double x, double y) { return std::fabs(x - y) < 1e-9; };
    return e(a.rate.roll_rate_p, b.rate.roll_rate_p) && e(a.rate.roll_rate_i, b.rate.roll_rate_i) && e(a.rate.pitch_rate_p, b.rate.pitch_rate_p) &&
           e(a.rate.pitch_rate_i, b.rate.pitch_rate_i) && e(a.rate.yaw_rate_p, b.rate.yaw_rate_p) && e(a.rate.yaw_rate_i, b.rate.yaw_rate_i) &&
           e(a.rate.i_limit, b.rate.i_limit) && e(a.att.roll_angle_p, b.att.roll_angle_p) && e(a.att.pitch_angle_p, b.att.pitch_angle_p) && e(a.att.yaw_angle_p, b.att.yaw_angle_p);
}

// letters, digits, - and _ only; at most 32 characters; "" if nothing usable is left
inline std::string clean_name(const std::string& in) {
    std::string out;
    for (char c : in) {
        if (std::isalnum((unsigned char)c) || c == '-' || c == '_') out += c;
        else if (c == ' ') out += '_';
        if (out.size() >= 32) break;
    }
    return out;
}

inline std::string dir() {
    const char* x = std::getenv("XDG_CONFIG_HOME");
    const char* h = std::getenv("HOME");
    std::string base = x && *x ? std::string(x) : (h && *h ? std::string(h) + "/.config" : std::string());
    return base.empty() ? std::string() : base + "/drone_cube/profiles";
}

inline std::string text(const Gains& g) {
    std::ostringstream o;
    o.precision(10);
    o << "# drone_cube PID profile\n"
      << "roll_rate_p = " << g.rate.roll_rate_p << "\nroll_rate_i = " << g.rate.roll_rate_i << "\n"
      << "pitch_rate_p = " << g.rate.pitch_rate_p << "\npitch_rate_i = " << g.rate.pitch_rate_i << "\n"
      << "yaw_rate_p = " << g.rate.yaw_rate_p << "\nyaw_rate_i = " << g.rate.yaw_rate_i << "\ni_limit = " << g.rate.i_limit << "\n"
      << "roll_angle_p = " << g.att.roll_angle_p << "\npitch_angle_p = " << g.att.pitch_angle_p << "\nyaw_angle_p = " << g.att.yaw_angle_p << "\n";
    return o.str();
}

// Reads the text into `g` (which keeps its old values for any key that is missing). False if nothing valid was found or a value is silly.
inline bool parse(const std::string& s, Gains& g) {
    Gains t = g;
    int found = 0;
    std::istringstream in(s);
    std::string line;
    while (std::getline(in, line)) {
        const size_t hash = line.find('#');
        if (hash != std::string::npos) line.erase(hash);
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = line.substr(0, eq), v = line.substr(eq + 1);
        auto trim = [](std::string& x) { while (!x.empty() && std::isspace((unsigned char)x.front())) x.erase(0, 1);  while (!x.empty() && std::isspace((unsigned char)x.back())) x.pop_back(); };
        trim(k);  trim(v);
        char* e = nullptr;
        const double d = std::strtod(v.c_str(), &e);
        if (v.empty() || e == v.c_str() || !std::isfinite(d) || d < 0 || d > 1000) return false;      // gains are never negative; refuse junk
        double* slot = k == "roll_rate_p" ? &t.rate.roll_rate_p : k == "roll_rate_i" ? &t.rate.roll_rate_i : k == "pitch_rate_p" ? &t.rate.pitch_rate_p :
                       k == "pitch_rate_i" ? &t.rate.pitch_rate_i : k == "yaw_rate_p" ? &t.rate.yaw_rate_p : k == "yaw_rate_i" ? &t.rate.yaw_rate_i :
                       k == "i_limit" ? &t.rate.i_limit : k == "roll_angle_p" ? &t.att.roll_angle_p : k == "pitch_angle_p" ? &t.att.pitch_angle_p :
                       k == "yaw_angle_p" ? &t.att.yaw_angle_p : nullptr;
        if (!slot) continue;                                                                         // an unknown key is ignored (newer file, older program)
        *slot = d;  ++found;
    }
    if (!found) return false;
    g = t;
    return true;
}

inline bool save(const std::string& name, const Gains& g) {
    const std::string n = clean_name(name), d = dir();
    if (n.empty() || d.empty()) return false;
    std::error_code ec;
    fs::create_directories(d, ec);
    std::ofstream f(d + "/" + n + ".pid");
    if (!f) return false;
    f << text(g);
    return (bool)f;
}
inline bool load(const std::string& name, Gains& g) {
    std::ifstream f(dir() + "/" + clean_name(name) + ".pid");
    if (!f) return false;
    std::stringstream ss;  ss << f.rdbuf();
    return parse(ss.str(), g);
}
inline bool remove(const std::string& name) {
    std::error_code ec;
    return fs::remove(dir() + "/" + clean_name(name) + ".pid", ec);
}
inline std::vector<std::string> list() {
    std::vector<std::string> v;
    std::error_code ec;
    const std::string d = dir();
    if (d.empty() || !fs::exists(d, ec)) return v;
    for (const auto& e : fs::directory_iterator(d, ec)) if (e.path().extension() == ".pid") v.push_back(e.path().stem().string());
    std::sort(v.begin(), v.end());
    return v;
}

}  // namespace profiles
