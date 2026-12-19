// prop_catalogue.h: the propeller catalogue (piece 62a). One CSV file, config/parts/propellers.csv. Same rule as the other catalogues:
// an empty cell is "not known" and reads as -1. No graphics, no simulator.
#pragma once
#include <cmath>
#include <string>
#include <vector>
#include "sensors_db.h"

namespace parts {

struct Propeller {
    std::string id, maker, model, material, tag, source;
    double diameter_in = -1, pitch_in = -1, blades = -1, mass_g = -1;
};

struct PropDb {
    Table t;
    std::string error;
    bool load(const std::string& dir) { error.clear();  return load_table(dir + "/propellers.csv", &t, &error); }
    size_t size() const { return t.rows.size(); }
    int find(const std::string& id) const { return t.find(id); }
    Propeller at(size_t r) const {
        Propeller p;
        p.id = t.str(r, "id");  p.maker = t.str(r, "maker");  p.model = t.str(r, "model");  p.material = t.str(r, "material");
        p.tag = t.str(r, "tag");  p.source = t.str(r, "source");
        p.diameter_in = t.val(r, "diameter_in");  p.pitch_in = t.val(r, "pitch_in");  p.blades = t.val(r, "blades");  p.mass_g = t.val(r, "mass_g");
        return p;
    }
};

// Speed of the blade tip through the air: pi * D * rpm / 60. Far above 200 m/s the blades get noisy and lose efficiency (my rule of thumb).
inline double tip_speed_mps(double diameter_in, double rpm) { return diameter_in * 0.0254 * 3.14159265358979 * rpm / 60.0; }

// APC's own limit for its multirotor props: 105000 / diameter in inches (APC / Horizon Hobby product page).
inline double apc_rpm_limit(double diameter_in) { return diameter_in > 0 ? 105000.0 / diameter_in : -1.0; }

inline std::vector<std::string> prop_warnings(const Propeller& p, double rpm) {
    std::vector<std::string> w;
    if (p.mass_g < 0) w.push_back("the propeller's mass is not known");
    if (p.diameter_in > 0 && rpm > 0 && tip_speed_mps(p.diameter_in, rpm) > 200)
        w.push_back("the tips would move at " + std::to_string((int)std::lround(tip_speed_mps(p.diameter_in, rpm))) + " m/s: above 200 m/s is loud and inefficient");
    if (p.maker == "APC" && p.diameter_in > 0 && rpm > apc_rpm_limit(p.diameter_in))
        w.push_back("above APC's rpm limit of " + std::to_string((int)std::lround(apc_rpm_limit(p.diameter_in))) + " for this size");
    return w;
}

}  // namespace parts
