// drones.h: named drones. A drone here is a name, a note and the same numbers as the VEHICLE knobs (vehicle_knobs.h): arm, weight,
// motor speed and thrust, drag and battery. Three built-in examples, plus any ".drone" files in a folder (the DESIGN page writes them).
// No graphics and no simulator in here: the viewer and the tests both use it.
//
// A ".drone" file is plain text, one "word = value" per line, "#" starts a comment:
//   name = My racer          note = light and quick          prop_inch = 5
//   arm_m = 0.11   mass_kg = 0.65   max_rpm = 32000   max_thrust_n = 17
//   drag_body_cda = 0.02   drag_rotor = 0.1   drag_rot = 0.002
//   battery_cells = 6   battery_capacity_ah = 1.3   battery_resistance_ohm = 0.02   battery_watts_per_newton = 20
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "vehicle_knobs.h"

struct DroneInfo {
    std::string name, note;
    double prop_inch = 0;            // only a description of the propeller: the simulator uses max rpm and max thrust
    VehicleKnobs k;
    bool from_file = false;
};

inline double drone_thrust_weight(const VehicleKnobs& k) { return 4 * k.max_thrust_n / (k.mass_kg * 9.80665); }
inline double drone_hover_percent(const VehicleKnobs& k) { return 100.0 / std::sqrt(std::max(drone_thrust_weight(k), 1e-6)); }   // thrust grows with throttle squared
// A rough flight time in minutes from the pack and the watts per newton: hovering needs thrust equal to the weight. 0 = no pack.
inline double drone_hover_minutes(const VehicleKnobs& k) {
    if (k.batt_cells <= 0) return 0;
    const double watts = k.batt_watts_per_newton * k.mass_kg * 9.80665;
    const double usable_wh = k.batt_capacity_ah * k.batt_cells * 3.7 * 0.8;           // 3.7 V a cell on average, 80 percent usable
    return 60.0 * usable_wh / watts;
}

inline std::vector<DroneInfo> drone_presets() {
    std::vector<DroneInfo> v;
    DroneInfo d;
    d.name = "X500 class";  d.note = "the usual test frame: 10 inch props, a 4S pack, a camera or a GPS on top";  d.prop_inch = 10;
    d.k.arm_m = 0.25;  d.k.mass_kg = 2.0;  d.k.max_rpm = 10500;  d.k.max_thrust_n = 12;
    d.k.drag_body_cda = 0.04;  d.k.drag_rotor = 0.5;  d.k.drag_rot = 0.004;
    d.k.batt_cells = 4;  d.k.batt_capacity_ah = 5.0;  d.k.batt_resistance_ohm = 0.03;  d.k.batt_watts_per_newton = 12;
    v.push_back(d);
    d = DroneInfo();
    d.name = "5 inch racer";  d.note = "light and very strong: thrust is about ten times the weight, so it reacts fast";  d.prop_inch = 5;
    d.k.arm_m = 0.11;  d.k.mass_kg = 0.65;  d.k.max_rpm = 32000;  d.k.max_thrust_n = 17;
    d.k.drag_body_cda = 0.02;  d.k.drag_rotor = 0.1;  d.k.drag_rot = 0.002;
    d.k.batt_cells = 6;  d.k.batt_capacity_ah = 1.3;  d.k.batt_resistance_ohm = 0.02;  d.k.batt_watts_per_newton = 20;
    v.push_back(d);
    d = DroneInfo();
    d.name = "15 inch camera drone";  d.note = "big, heavy and slow to turn: a steady camera platform with a long flight time";  d.prop_inch = 15;
    d.k.arm_m = 0.38;  d.k.mass_kg = 4.5;  d.k.max_rpm = 5500;  d.k.max_thrust_n = 28;
    d.k.drag_body_cda = 0.08;  d.k.drag_rotor = 1.0;  d.k.drag_rot = 0.02;
    d.k.batt_cells = 6;  d.k.batt_capacity_ah = 10.0;  d.k.batt_resistance_ohm = 0.02;  d.k.batt_watts_per_newton = 9;
    v.push_back(d);
    return v;
}

inline std::string drone_to_text(const DroneInfo& d) {
    char b[1200];
    std::snprintf(b, sizeof b,
        "# a drone for the viewer's SELECT page (written by the DESIGN page)\n"
        "name = %s\nnote = %s\nprop_inch = %.4g\n"
        "arm_m = %.6g\nmass_kg = %.6g\nmax_rpm = %.6g\nmax_thrust_n = %.6g\n"
        "drag_body_cda = %.6g\ndrag_rotor = %.6g\ndrag_rot = %.6g\n"
        "battery_cells = %.6g\nbattery_capacity_ah = %.6g\nbattery_resistance_ohm = %.6g\nbattery_watts_per_newton = %.6g\n",
        d.name.c_str(), d.note.c_str(), d.prop_inch, d.k.arm_m, d.k.mass_kg, d.k.max_rpm, d.k.max_thrust_n,
        d.k.drag_body_cda, d.k.drag_rotor, d.k.drag_rot, d.k.batt_cells, d.k.batt_capacity_ah, d.k.batt_resistance_ohm, d.k.batt_watts_per_newton);
    return b;
}

// Reads the text of a drone file. Returns false and a plain message in *err when a line makes no sense.
inline bool drone_from_text(const std::string& text, DroneInfo* out, std::string* err) {
    DroneInfo d;
    bool has_name = false;
    std::istringstream in(text);
    std::string line;
    int n = 0;
    auto trim = [](std::string s) {
        while (!s.empty() && std::isspace((unsigned char)s.back())) s.pop_back();
        size_t i = 0;
        while (i < s.size() && std::isspace((unsigned char)s[i])) ++i;
        return s.substr(i);
    };
    while (std::getline(in, line)) {
        ++n;
        const size_t hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);
        line = trim(line);
        if (line.empty()) continue;
        const size_t eq = line.find('=');
        if (eq == std::string::npos) { if (err) *err = "line " + std::to_string(n) + ": expected  word = value"; return false; }
        const std::string key = trim(line.substr(0, eq)), val = trim(line.substr(eq + 1));
        if (key == "name") { d.name = val;  has_name = !val.empty();  continue; }
        if (key == "note") { d.note = val;  continue; }
        char* end = nullptr;
        const double x = std::strtod(val.c_str(), &end);
        double* target = key == "prop_inch" ? &d.prop_inch : key == "arm_m" ? &d.k.arm_m : key == "mass_kg" ? &d.k.mass_kg
                       : key == "max_rpm" ? &d.k.max_rpm : key == "max_thrust_n" ? &d.k.max_thrust_n
                       : key == "drag_body_cda" ? &d.k.drag_body_cda : key == "drag_rotor" ? &d.k.drag_rotor : key == "drag_rot" ? &d.k.drag_rot
                       : key == "battery_cells" ? &d.k.batt_cells : key == "battery_capacity_ah" ? &d.k.batt_capacity_ah
                       : key == "battery_resistance_ohm" ? &d.k.batt_resistance_ohm : key == "battery_watts_per_newton" ? &d.k.batt_watts_per_newton : nullptr;
        if (!target) { if (err) *err = "line " + std::to_string(n) + ": unknown word '" + key + "'"; return false; }
        if (val.empty() || end == val.c_str() || *end != 0) { if (err) *err = "line " + std::to_string(n) + ": '" + val + "' is not a number"; return false; }
        *target = x;
    }
    if (!has_name) { if (err) *err = "the file has no  name = ...  line"; return false; }
    d.k.sanitize();
    *out = d;
    return true;
}

// "My racer 2" -> "my_racer_2.drone"
inline std::string drone_file_name(const std::string& name) {
    std::string s;
    for (char c : name) s += std::isalnum((unsigned char)c) ? (char)std::tolower((unsigned char)c) : '_';
    while (!s.empty() && s.back() == '_') s.pop_back();
    return (s.empty() ? std::string("drone") : s) + ".drone";
}

inline bool drone_save(const std::string& folder, const DroneInfo& d, std::string* err) {
    std::error_code ec;
    std::filesystem::create_directories(folder, ec);
    const std::string path = folder + "/" + drone_file_name(d.name);
    std::ofstream f(path);
    if (!f) { if (err) *err = "cannot write " + path; return false; }
    f << drone_to_text(d);
    return true;
}

// Every ".drone" file in the folder (sorted by name). A file that cannot be read is skipped and listed in *problems.
inline std::vector<DroneInfo> drones_in_folder(const std::string& folder, std::string* problems = nullptr) {
    std::vector<DroneInfo> v;
    std::error_code ec;
    std::vector<std::string> files;
    for (const auto& e : std::filesystem::directory_iterator(folder, ec))
        if (e.path().extension() == ".drone") files.push_back(e.path().string());
    std::sort(files.begin(), files.end());
    for (const std::string& p : files) {
        std::ifstream f(p);
        std::stringstream ss;  ss << f.rdbuf();
        DroneInfo d;  std::string err;
        if (drone_from_text(ss.str(), &d, &err)) { d.from_file = true;  v.push_back(d); }
        else if (problems) *problems += p + ": " + err + "\n";
    }
    return v;
}
