// flight_log.h: every flight is kept. When a run ends (restart or quit) it is written to
//   ~/.local/share/drone_cube/logs/flight_YYYYMMDD_HHMMSS.csv     (the newest 40 are kept)
// and any of them can be loaded again on the WORLD page (PLAY tab) and watched with the replay controls.
#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "play_logic.h"

namespace flog {

namespace fs = std::filesystem;

inline std::string dir() {
    const char* x = std::getenv("XDG_DATA_HOME");
    const char* h = std::getenv("HOME");
    std::string base = x && *x ? std::string(x) : (h && *h ? std::string(h) + "/.local/share" : std::string());
    return base.empty() ? std::string() : base + "/drone_cube/logs";
}

struct Stats { double seconds = 0, max_height = 0, max_range = 0, max_speed = 0, path = 0; };
inline Stats stats(const std::vector<play::Frame>& f) {
    Stats s;
    if (f.size() < 2) return s;
    s.seconds = f.back().t - f.front().t;
    for (size_t i = 0; i < f.size(); ++i) {
        s.max_height = std::max(s.max_height, (double)-f[i].pos.z);
        s.max_range = std::max(s.max_range, std::hypot((double)f[i].pos.x, (double)f[i].pos.y));
        if (i) {
            const double dt = f[i].t - f[i - 1].t, d = std::hypot(std::hypot((double)(f[i].pos.x - f[i - 1].pos.x), (double)(f[i].pos.y - f[i - 1].pos.y)), (double)(f[i].pos.z - f[i - 1].pos.z));
            s.path += d;
            if (dt > 1e-6) s.max_speed = std::max(s.max_speed, d / dt);
        }
    }
    return s;
}

inline void write_csv(std::ostream& out, const std::vector<play::Frame>& f) {
    out << "t,north,east,height,qw,qx,qy,qz,w1,w2,w3,w4\n";
    for (const play::Frame& r : f)
        out << r.t << ',' << r.pos.x << ',' << r.pos.y << ',' << -r.pos.z << ',' << r.q.w << ',' << r.q.x << ',' << r.q.y << ',' << r.q.z << ',' << r.w[0] << ',' << r.w[1] << ',' << r.w[2] << ',' << r.w[3] << '\n';
}

inline bool read_csv(const std::string& path, std::vector<play::Frame>& out) {
    std::ifstream in(path);
    if (!in) return false;
    std::string line;
    std::getline(in, line);
    if (line.rfind("t,north", 0) != 0) return false;
    std::vector<play::Frame> v;
    while (std::getline(in, line)) {
        std::stringstream ss(line);
        std::string c;  double a[12];  int n = 0;
        while (n < 12 && std::getline(ss, c, ',')) { char* e = nullptr;  a[n] = std::strtod(c.c_str(), &e);  if (e == c.c_str()) break;  ++n; }
        if (n != 12) continue;                                   // a bad line is skipped, not fatal
        play::Frame fr{};
        fr.t = (float)a[0];  fr.pos = {a[1], a[2], -a[3]};  fr.q = {a[4], a[5], a[6], a[7]};
        for (int i = 0; i < 4; ++i) fr.w[i] = (float)a[8 + i];
        v.push_back(fr);
    }
    if (v.empty()) return false;
    out = std::move(v);
    return true;
}

// Writes the run if it is at least 2 s long. Returns the file name, or "" if nothing was written.
inline std::string autosave(const std::vector<play::Frame>& f) {
    const std::string d = dir();
    if (d.empty() || f.size() < 100) return "";
    std::error_code ec;
    fs::create_directories(d, ec);
    char name[48];
    const std::time_t t = std::time(nullptr);
    std::tm tmv{};
    localtime_r(&t, &tmv);
    std::strftime(name, sizeof name, "flight_%Y%m%d_%H%M%S.csv", &tmv);
    const std::string path = d + "/" + name;
    { std::ofstream out(path);  if (!out) return "";  write_csv(out, f); }
    // keep the newest 40
    std::vector<std::string> all;
    for (const auto& e : fs::directory_iterator(d, ec)) if (e.path().extension() == ".csv" && e.path().filename().string().rfind("flight_", 0) == 0) all.push_back(e.path().string());
    std::sort(all.begin(), all.end());
    while (all.size() > 40) { fs::remove(all.front(), ec);  all.erase(all.begin()); }
    return name;
}

struct Entry { std::string path, name;  uintmax_t bytes; };
inline std::vector<Entry> list() {
    std::vector<Entry> v;
    const std::string d = dir();
    std::error_code ec;
    if (d.empty() || !fs::exists(d, ec)) return v;
    for (const auto& e : fs::directory_iterator(d, ec))
        if (e.path().extension() == ".csv") v.push_back({e.path().string(), e.path().filename().string(), e.file_size(ec)});
    std::sort(v.begin(), v.end(), [](const Entry& a, const Entry& b) { return a.name > b.name; });    // newest first
    return v;
}

}  // namespace flog
