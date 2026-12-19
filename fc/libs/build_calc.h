// build_calc.h: the build calculator (piece 59c). Give it a motor, a battery, an arm tube and some masses; it returns the totals and the warnings.
// Pure arithmetic over the catalogue files. No graphics, no simulator. Unknown numbers are REPORTED in "missing", never counted as zero without saying so.
#pragma once
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
#include "sensors_db.h"

namespace parts {
constexpr double kG = 9.80665;
constexpr double kUsableBattery = 0.8;   // fly only 80 percent of the pack's energy

struct Library {
    Db db;  Table materials, batteries;  std::string error;
    bool load(const std::string& dir) {
        error.clear();
        if (!db.load(dir)) { error = db.error;  return false; }
        return load_table(dir + "/materials.csv", &materials, &error) && load_table(dir + "/batteries.csv", &batteries, &error);
    }
};

struct BuildIn {
    std::string motor_id, battery_id, esc_model, material_id;
    int motors = 4;
    double prop_mass_g = 0;        // one propeller; 0 = not entered yet
    double frame_mass_g = 0;       // plates, arms, screws, wires
    double sensors_mass_g = 0;     // flight controller, GPS, camera and so on, summed by the caller
    double payload_mass_g = 0;     // the carried load
    double arm_length_m = 0.25;    // from the centre to the motor
    double tube_od_mm = 16, tube_id_mm = 14;
};

struct BuildOut {
    bool ok = false;
    double mass_g = 0, thrust_max_n = -1, thrust_to_weight = -1, hover_percent = -1;
    double hover_thrust_per_motor_g = -1, hover_power_w = -1, endurance_min = -1;
    double max_current_a = -1, battery_limit_a = -1, battery_wh = -1;
    double arm_stress_mpa = -1, arm_safety = -1, arm_deflection_mm = -1, arm_mass_g = -1;
    std::vector<std::string> missing, warnings;
};

// Second moment of area of a round tube, in mm^4.
inline double tube_inertia_mm4(double od_mm, double id_mm) { return 3.14159265358979323846 / 64.0 * (std::pow(od_mm, 4) - std::pow(id_mm, 4)); }

// Power one motor draws at a given thrust (grams), from its bench rows: pick the row group (same prop and volts) nearest the pack voltage,
// interpolate between rows, and below the lowest row scale by thrust^1.5 (momentum theory). Returns -1 when the motor has no usable rows.
inline double motor_power_at(const Db& db, const std::string& motor_id, double thrust_g, double pack_v) {
    std::string best_prop;  double best_v = -1, best_gap = 1e9, best_top = -1;
    for (auto& t : db.tests) {
        if (t.motor_id != motor_id || !known(t.power_w) || !known(t.thrust_g)) continue;
        double gap = std::fabs(t.volts - pack_v);
        if (gap < best_gap - 1e-9 || (std::fabs(gap - best_gap) < 1e-9 && t.thrust_g > best_top)) { best_gap = gap;  best_v = t.volts;  best_prop = t.prop;  best_top = t.thrust_g; }
    }
    if (best_v < 0) return -1;
    std::vector<std::pair<double, double>> pts;
    for (auto& t : db.tests) if (t.motor_id == motor_id && t.prop == best_prop && t.volts == best_v && known(t.power_w) && known(t.thrust_g)) pts.push_back({t.thrust_g, t.power_w});
    std::sort(pts.begin(), pts.end());
    if (thrust_g <= pts.front().first) return pts.front().second * std::pow(thrust_g / pts.front().first, 1.5);
    for (size_t i = 1; i < pts.size(); ++i)
        if (thrust_g <= pts[i].first) return pts[i - 1].second + (pts[i].second - pts[i - 1].second) * (thrust_g - pts[i - 1].first) / (pts[i].first - pts[i - 1].first);
    return -1;   // asked for more thrust than any row has
}

inline BuildOut evaluate(const Library& lib, const BuildIn& in) {
    BuildOut o;
    const Motor* m = lib.db.motor(in.motor_id);
    if (!m) { o.warnings.push_back("unknown motor id: " + in.motor_id);  return o; }
    int bi = lib.batteries.find(in.battery_id);
    double mass = in.frame_mass_g + in.sensors_mass_g + in.payload_mass_g + in.prop_mass_g * in.motors;
    if (in.prop_mass_g <= 0) o.missing.push_back("propeller mass (counted as 0)");
    if (in.frame_mass_g <= 0) o.missing.push_back("frame mass (counted as 0)");
    if (known(m->mass_g)) mass += m->mass_g * in.motors;  else o.missing.push_back("motor mass (counted as 0)");
    double cells = -1, pack_v = -1;
    if (bi < 0) o.missing.push_back("battery (not chosen)");
    else {
        double bm = lib.batteries.val((size_t)bi, "mass_g");
        if (known(bm)) mass += bm;  else o.missing.push_back("battery mass (counted as 0)");
        cells = lib.batteries.val((size_t)bi, "cells");
        pack_v = cells * lib.batteries.val((size_t)bi, "nominal_v");
        double mah = lib.batteries.val((size_t)bi, "mah"), wh = lib.batteries.val((size_t)bi, "wh");
        o.battery_wh = known(wh) ? wh : pack_v * mah / 1000.0;
        double c = lib.batteries.val((size_t)bi, "c_cont");
        if (known(c)) o.battery_limit_a = c * mah / 1000.0;  else o.missing.push_back("battery C rating (current limit not checked)");
        if (known(m->cells_min) && known(m->cells_max) && (cells < m->cells_min || cells > m->cells_max)) o.warnings.push_back("battery cell count is outside the motor's cell range");
    }
    const Esc* e = in.esc_model.empty() ? nullptr : lib.db.esc_by_model(in.esc_model);
    if (e) { for (auto& w : pair_warnings(*m, *e)) o.warnings.push_back("motor + ESC: " + w);  if (known(e->mass_g)) mass += e->mass_g * in.motors;  else o.missing.push_back("ESC mass (counted as 0)"); }
    if (e && cells > 0 && known(e->cells_min) && known(e->cells_max) && (cells < e->cells_min || cells > e->cells_max)) o.warnings.push_back("battery cell count is outside the ESC's cell range");
    if (const MotorTest* bt = lib.db.full_throttle_test(in.motor_id)) if (pack_v > 0 && known(bt->volts) && bt->volts > 0 && std::fabs(bt->volts - pack_v) > 0.15 * bt->volts)
        o.warnings.push_back("the motor's full-throttle test was run at a different voltage than this pack: thrust and current are only a rough guide");
    o.mass_g = mass;

    double tn = max_thrust_n(lib.db, *m);
    if (tn < 0) o.missing.push_back("motor thrust (no bench row and no maker claim)");
    else {
        o.thrust_max_n = tn * in.motors;
        o.thrust_to_weight = o.thrust_max_n / (mass / 1000.0 * kG);
        o.hover_percent = 100.0 / std::sqrt(o.thrust_to_weight);   // thrust grows with throttle squared
        o.hover_thrust_per_motor_g = mass / in.motors;
        if (o.thrust_to_weight < 2) o.warnings.push_back("thrust-to-weight is under 2: it will fly badly and cannot recover from a dive");
        else if (o.hover_percent > 60) o.warnings.push_back("hover needs more than 60 percent throttle: little room to climb or fight wind");
    }
    if (const MotorTest* t = lib.db.full_throttle_test(in.motor_id)) if (known(t->current_a)) {
        o.max_current_a = t->current_a * in.motors;
        if (known(o.battery_limit_a) && o.max_current_a > o.battery_limit_a) o.warnings.push_back("full-throttle current is above the battery's continuous rating");
        if (e && known(e->cont_a) && t->current_a > e->cont_a) o.warnings.push_back("one motor at full throttle draws more than the ESC's continuous rating");
    }
    if (pack_v > 0 && o.thrust_max_n > 0) {
        double p = motor_power_at(lib.db, in.motor_id, o.hover_thrust_per_motor_g, pack_v);
        if (p > 0) {
            o.hover_power_w = p * in.motors;
            if (o.battery_wh > 0) o.endurance_min = o.battery_wh * kUsableBattery / o.hover_power_w * 60.0;
        } else o.missing.push_back("motor power at hover (no bench rows to read it from)");
    }

    // arm: a cantilever tube with the motor's full thrust at the tip (static, not a crash)
    int mi = lib.materials.find(in.material_id);
    if (mi >= 0 && tn > 0 && in.tube_od_mm > in.tube_id_mm && in.tube_id_mm >= 0) {
        double I = tube_inertia_mm4(in.tube_od_mm, in.tube_id_mm) * 1e-12;   // m^4
        double Mnm = tn * in.arm_length_m, c = in.tube_od_mm / 2000.0;
        o.arm_stress_mpa = Mnm * c / I / 1e6;
        double E = lib.materials.val((size_t)mi, "E_gpa"), S = lib.materials.val((size_t)mi, "strength_mpa"), rho = lib.materials.val((size_t)mi, "density_kgm3");
        if (known(E)) o.arm_deflection_mm = tn * std::pow(in.arm_length_m, 3) / (3.0 * E * 1e9 * I) * 1000.0;
        if (known(S)) { o.arm_safety = S / o.arm_stress_mpa;  if (o.arm_safety < 3) o.warnings.push_back("arm safety factor is under 3 (a landing or crash is much harder than full thrust)"); }
        else o.missing.push_back("material strength (arm safety not checked)");
        if (known(rho)) o.arm_mass_g = rho * 3.14159265358979323846 / 4.0 * (in.tube_od_mm * in.tube_od_mm - in.tube_id_mm * in.tube_id_mm) * 1e-6 * in.arm_length_m * 1000.0 * in.motors;
        if (o.arm_deflection_mm > 0.05 * in.arm_length_m * 1000.0) o.warnings.push_back("arm bends more than 5 percent of its length at full thrust");
        if (lib.materials.str((size_t)mi, "tag") == "memory" || lib.materials.str((size_t)mi, "density_tag") == "memory")
            o.warnings.push_back("material numbers are from memory, not from a maker page");
    } else if (mi < 0) o.missing.push_back("arm material (not chosen)");
    o.ok = true;
    return o;
}
}  // namespace parts
