// build_apply.h: from a build to a flyable drone (piece 60a). Pure logic, no graphics: the BUILD tab and the tests both use it.
//   knobs_from_build   turns a finished build into the simulator's VehicleKnobs (the "FLY THIS" button)
//   build files        save and load a build as a small text file (config/builds/*.build)
//   extras_mass        adds up the mass of the sensors you ticked, and says which ones have no known mass
//   motor_append       adds YOUR motor to config/parts/my_motors.csv (the catalogue files stay as they came)
#pragma once
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "build_calc.h"
#include "drones.h"

namespace parts {

// ---- the build as a file ------------------------------------------------------------------------------------------------------------
struct BuildFile {
    std::string name = "My build", note;
    BuildIn in;
    std::vector<std::string> extras;     // ids from other_sensors.csv that ride on the drone
};

inline std::string build_to_text(const BuildFile& b) {
    std::ostringstream o;
    o << "# a build: pick the parts in the BUILD tab, or edit this by hand. One 'word = value' per line.\n";
    o << "name = " << b.name << "\nnote = " << b.note << "\n";
    o << "motor = " << b.in.motor_id << "\nmotors = " << b.in.motors << "\nbattery = " << b.in.battery_id << "\nesc = " << b.in.esc_model << "\nmaterial = " << b.in.material_id << "\n";
    o << "prop_mass_g = " << b.in.prop_mass_g << "\nframe_mass_g = " << b.in.frame_mass_g << "\npayload_mass_g = " << b.in.payload_mass_g << "\n";
    o << "arm_length_m = " << b.in.arm_length_m << "\ntube_od_mm = " << b.in.tube_od_mm << "\ntube_id_mm = " << b.in.tube_id_mm << "\nextras = ";
    for (size_t i = 0; i < b.extras.size(); ++i) o << (i ? ";" : "") << b.extras[i];
    o << "\n";
    return o.str();
}

inline std::string trim_text(const std::string& s) {
    size_t a = 0, z = s.size();
    while (a < z && std::isspace((unsigned char)s[a])) ++a;
    while (z > a && std::isspace((unsigned char)s[z - 1])) --z;
    return s.substr(a, z - a);
}

// Reads the text form. A word it does not know, or a number that is not a number, is an error that names the line (nothing is skipped quietly).
inline bool build_from_text(const std::string& text, BuildFile* b, std::string* err) {
    BuildFile r;  r.name.clear();
    std::istringstream in(text);
    std::string line;  int n = 0;
    while (std::getline(in, line)) {
        ++n;
        line = trim_text(line);
        if (line.empty() || line[0] == '#') continue;
        size_t eq = line.find('=');
        if (eq == std::string::npos) { *err = "line " + std::to_string(n) + ": no '=' in \"" + line + "\"";  return false; }
        std::string key = trim_text(line.substr(0, eq)), val = trim_text(line.substr(eq + 1));
        auto number = [&](double* dst) { char* end = nullptr;  double v = std::strtod(val.c_str(), &end);
                                         if (val.empty() || *end) { *err = "line " + std::to_string(n) + ": " + key + " needs a number, got \"" + val + "\"";  return false; }
                                         *dst = v;  return true; };
        double v = 0;
        if (key == "name") r.name = val;
        else if (key == "note") r.note = val;
        else if (key == "motor") r.in.motor_id = val;
        else if (key == "battery") r.in.battery_id = val;
        else if (key == "esc") r.in.esc_model = val;
        else if (key == "material") r.in.material_id = val;
        else if (key == "motors") { if (!number(&v)) return false;  r.in.motors = (int)v; }
        else if (key == "prop_mass_g") { if (!number(&r.in.prop_mass_g)) return false; }
        else if (key == "frame_mass_g") { if (!number(&r.in.frame_mass_g)) return false; }
        else if (key == "payload_mass_g") { if (!number(&r.in.payload_mass_g)) return false; }
        else if (key == "arm_length_m") { if (!number(&r.in.arm_length_m)) return false; }
        else if (key == "tube_od_mm") { if (!number(&r.in.tube_od_mm)) return false; }
        else if (key == "tube_id_mm") { if (!number(&r.in.tube_id_mm)) return false; }
        else if (key == "extras") {
            std::string cur;
            for (char c : val + ";") { if (c == ';') { cur = trim_text(cur);  if (!cur.empty()) r.extras.push_back(cur);  cur.clear(); } else cur += c; }
        } else { *err = "line " + std::to_string(n) + ": unknown word \"" + key + "\"";  return false; }
    }
    if (r.name.empty()) r.name = "My build";
    *b = r;
    return true;
}

inline std::string build_file_name(const std::string& name) {
    std::string s;
    for (char c : name) { if (std::isalnum((unsigned char)c)) s += (char)std::tolower((unsigned char)c);  else if (!s.empty() && s.back() != '_') s += '_'; }
    while (!s.empty() && s.back() == '_') s.pop_back();
    return (s.empty() ? std::string("build") : s) + ".build";
}

inline bool build_save(const std::string& folder, const BuildFile& b, std::string* err) {
    std::error_code ec;
    std::filesystem::create_directories(folder, ec);
    std::ofstream f(std::filesystem::path(folder) / build_file_name(b.name));
    if (!f) { *err = "cannot write into " + folder;  return false; }
    f << build_to_text(b);
    return (bool)f;
}

inline bool build_load(const std::string& path, BuildFile* b, std::string* err) {
    std::ifstream f(path);
    if (!f) { *err = "cannot open " + path;  return false; }
    std::stringstream ss;  ss << f.rdbuf();
    return build_from_text(ss.str(), b, err);
}

// ---- the sensors that ride on the drone ---------------------------------------------------------------------------------------------
// Adds the mass_g of each id found in other_sensors.csv. An id that is not found, or has no mass, is named in `missing` (it is NOT counted as zero silently).
inline double extras_mass(const Table& others, const std::vector<std::string>& ids, std::vector<std::string>* missing) {
    double sum = 0;
    for (auto& id : ids) {
        int r = others.find(id);
        if (r < 0) { missing->push_back(id + " (not in other_sensors.csv)");  continue; }
        double m = others.val((size_t)r, "mass_g");
        if (known(m)) sum += m;  else missing->push_back(others.str((size_t)r, "model") + " mass (counted as 0)");
    }
    return sum;
}

// ---- the build as a simulator drone -------------------------------------------------------------------------------------------------
// Refuses (returns false, says why in notes) when the simulator would be given a made-up number for something that matters: no thrust figure,
// no mass for the motor / battery / frame, or a count of motors other than four (the simulator flies a quad).
inline bool knobs_from_build(const Library& lib, const BuildIn& in, const BuildOut& out, const VehicleKnobs& base, VehicleKnobs* k, std::vector<std::string>* notes) {
    if (!out.ok) { notes->push_back("the build has no result yet");  return false; }
    if (in.motors != 4) { notes->push_back("the simulator flies four motors; this build has " + std::to_string(in.motors));  return false; }
    bool refuse = false;
    for (auto& s : out.missing)
        if (s.find("motor mass") == 0 || s.find("battery mass") == 0 || s.find("frame mass") == 0 || s.find("motor thrust") == 0 || s.find("battery (not chosen)") == 0) { notes->push_back("missing: " + s);  refuse = true; }
    if (refuse) return false;
    const Motor* m = lib.db.motor(in.motor_id);
    int bi = lib.batteries.find(in.battery_id);
    if (!m || bi < 0 || out.thrust_max_n <= 0) { notes->push_back("motor or battery is not usable");  return false; }
    VehicleKnobs r = base;
    r.arm_m = in.arm_length_m;
    r.mass_kg = out.mass_g / 1000.0;
    r.max_thrust_n = out.thrust_max_n / in.motors;
    const double cells = lib.batteries.val((size_t)bi, "cells"), pack_v = cells * lib.batteries.val((size_t)bi, "nominal_v");
    if (const MotorTest* t = lib.db.full_throttle_test(in.motor_id); t && known(t->rpm)) r.max_rpm = t->rpm;
    else { r.max_rpm = noload_rpm(*m, pack_v);  notes->push_back("rpm is KV x pack volts (no load): a real propeller turns slower"); }
    r.batt_cells = cells;
    r.batt_capacity_ah = lib.batteries.val((size_t)bi, "mah") / 1000.0;
    notes->push_back("battery resistance, drag and the rotor drag numbers are kept from the drone you started from");
    if (out.hover_power_w > 0) r.batt_watts_per_newton = out.hover_power_w / (out.mass_g / 1000.0 * kG);
    else notes->push_back("watts per newton kept (no bench rows to work it out)");
    r.sanitize();
    *k = r;
    return true;
}

// ---- adding your own motor ----------------------------------------------------------------------------------------------------------
struct MotorDraft {
    std::string maker, model, prop, esc, source;
    double kv = -1, mass_g = -1, r_mohm = -1, cont_a = -1, peak_a = -1, claim_thrust_g = -1;
    int cells_min = -1, cells_max = -1;
};

inline std::string make_motor_id(const MotorDraft& d) {
    std::string s = "user_";
    for (char c : d.maker + " " + d.model) { if (std::isalnum((unsigned char)c)) s += (char)std::tolower((unsigned char)c);  else if (s.back() != '_') s += '_'; }
    while (s.back() == '_') s.pop_back();
    return s + "_" + std::to_string((long)d.kv);
}

// Appends one line to <dir>/my_motors.csv (created with its header on first use). Nothing is written when a check fails; `err` says which.
inline bool motor_append(const std::string& dir, const MotorDraft& d, const Db& existing, std::string* err) {
    auto bad_text = [](const std::string& t) { return t.find(',') != std::string::npos || t.find('\n') != std::string::npos || t.find('\r') != std::string::npos; };
    if (d.maker.empty() || d.model.empty()) { *err = "give the maker and the model";  return false; }
    for (const std::string* t : {&d.maker, &d.model, &d.prop, &d.esc, &d.source})
        if (bad_text(*t)) { *err = "no commas or new lines in the text boxes";  return false; }
    if (!(d.kv > 0 && d.kv < 10000)) { *err = "KV must be between 0 and 10000";  return false; }
    if ((known(d.mass_g) && d.mass_g <= 0) || (known(d.claim_thrust_g) && d.claim_thrust_g <= 0)) { *err = "mass and thrust must be above 0 (or left empty)";  return false; }
    if (known(d.cells_min) && known(d.cells_max) && d.cells_min > d.cells_max) { *err = "cells: lowest is above highest";  return false; }
    const std::string id = make_motor_id(d);
    if (existing.motor(id)) { *err = "a motor called " + id + " is already in the list";  return false; }
    const std::string path = dir + "/my_motors.csv";
    const bool fresh = !std::filesystem::exists(path);
    std::ofstream f(path, std::ios::app);
    if (!f) { *err = "cannot write " + path;  return false; }
    auto cell = [](double v) { if (!known(v)) return std::string();  char b[32];  std::snprintf(b, sizeof b, "%g", v);  return std::string(b); };
    if (fresh) f << "# my_motors.csv: motors you added in the BUILD tab. Same columns as motors.csv; tag = user means nobody checked the numbers.\n"
                    "id,maker,model,kv,mass_g,r_mohm,idle_a,idle_v,cont_a,peak_a,power_w,cells_min,cells_max,claim_thrust_g,prop,esc,tag,source\n";
    f << id << ',' << d.maker << ',' << d.model << ',' << cell(d.kv) << ',' << cell(d.mass_g) << ',' << cell(d.r_mohm) << ",,," << cell(d.cont_a) << ',' << cell(d.peak_a) << ",,"
      << cell(d.cells_min) << ',' << cell(d.cells_max) << ',' << cell(d.claim_thrust_g) << ',' << d.prop << ',' << d.esc << ",user," << (d.source.empty() ? std::string("entered by you") : d.source) << '\n';
    return (bool)f;
}
}  // namespace parts
