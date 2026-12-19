// payload.h: package drop (piece 61a). A generic release for a carried load (parcel, rescue line, seeds, water sample):
// the catalogue of release hardware, what the release does to mass and balance, how a released load falls (with air drag and wind),
// and where to let go to land on a target. No graphics, no simulator: the BUILD tab and the simulator both use it.
// Frames: north/east are world metres, "forward/right" are body metres measured from the drone's centre of gravity WITHOUT the load.
#pragma once
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
#include "sensors_db.h"

namespace payload {

constexpr double kG = 9.80665;

struct Release {
    std::string id, kind, maker, model, control, tag, source;
    double volts_min = -1, volts_max = -1, rated_g = -1, mass_g = -1;   // -1 = unknown
};

struct ReleaseDb {
    parts::Table t;
    std::string error;
    bool load(const std::string& dir) { error.clear();  return parts::load_table(dir + "/payload_release.csv", &t, &error); }
    size_t size() const { return t.rows.size(); }
    Release at(size_t r) const {
        Release x;
        x.id = t.str(r, "id");  x.kind = t.str(r, "kind");  x.maker = t.str(r, "maker");  x.model = t.str(r, "model");
        x.control = t.str(r, "control");  x.tag = t.str(r, "tag");  x.source = t.str(r, "source");
        x.volts_min = t.val(r, "volts_min");  x.volts_max = t.val(r, "volts_max");  x.rated_g = t.val(r, "rated_g");  x.mass_g = t.val(r, "mass_g");
        return x;
    }
    int find(const std::string& id) const { return t.find(id); }
};

// ---- mass and balance -------------------------------------------------------------------------------------------------------
struct Balance {
    double cg_shift_m = 0;     // how far the load drags the centre of gravity away from the bare drone's
    double jolt_nm = 0;        // the turning moment the load's weight makes about the combined centre; it vanishes at release
    double tw_before = 0, tw_after = 0;                 // thrust / weight with and without the load
    double hover_before = 0, hover_after = 0;           // hover throttle in percent, from 100 / sqrt(thrust/weight)
};

inline double hover_percent(double thrust_n, double mass_kg) {
    const double tw = thrust_n / (mass_kg * kG);
    return tw > 0 ? 100.0 / std::sqrt(tw) : -1.0;
}

// bare_kg is the whole drone without the load (hardware included). thrust_n is the total maximum thrust of all motors.
inline Balance balance(double bare_kg, double payload_kg, double off_forward_m, double off_right_m, double thrust_n) {
    Balance b;
    const double total = bare_kg + payload_kg, off = std::hypot(off_forward_m, off_right_m);
    if (bare_kg <= 0 || payload_kg < 0 || thrust_n <= 0) return b;
    b.cg_shift_m = payload_kg * off / total;
    b.jolt_nm = payload_kg * kG * off * bare_kg / total;          // the load sits off * bare/total from the combined centre
    b.tw_before = thrust_n / (total * kG);   b.tw_after = thrust_n / (bare_kg * kG);
    b.hover_before = hover_percent(thrust_n, total);   b.hover_after = hover_percent(thrust_n, bare_kg);
    return b;
}

// ---- how a released load falls -----------------------------------------------------------------------------------------------
struct Fall {
    bool ok = false;
    double time_s = 0, north_m = 0, east_m = 0;   // how far it travels over the ground before it lands
    double impact_mps = 0;                        // speed through the air at landing, wind not removed
};

inline double cda(double drag_coefficient, double frontal_area_m2) { return drag_coefficient * frontal_area_m2; }
inline double terminal_mps(double mass_kg, double cda_m2, double rho = 1.225) { return cda_m2 > 0 ? std::sqrt(2 * mass_kg * kG / (rho * cda_m2)) : -1.0; }

// height_m above the ground. v_north/v_east = the drone's speed over the ground at release, v_down = its climb (negative) or descent (positive).
// wind_* = the air's own velocity. Drag force = 0.5 * rho * CdA * |relative speed| * relative velocity. Fixed small steps, the last step cut at the ground.
inline Fall fall(double height_m, double v_north, double v_east, double v_down, double wind_north, double wind_east, double mass_kg, double cda_m2, double rho = 1.225) {
    Fall f;
    if (height_m <= 0 || mass_kg <= 0 || cda_m2 < 0) return f;
    const double dt = 0.0005, k = 0.5 * rho * cda_m2 / mass_kg;
    double n = 0, e = 0, h = height_m, vn = v_north, ve = v_east, vd = v_down, t = 0;
    while (t < 300.0) {
        const double rn = vn - wind_north, re = ve - wind_east, rd = vd, sp = std::sqrt(rn * rn + re * re + rd * rd);
        vn -= k * sp * rn * dt;   ve -= k * sp * re * dt;   vd += (kG - k * sp * rd) * dt;
        const double dn = vn * dt, de = ve * dt, dh = -vd * dt;
        if (h + dh <= 0) {
            const double part = h / -dh;                                  // the fraction of this step used before the ground
            n += dn * part;  e += de * part;  t += dt * part;
            f.ok = true;  f.time_s = t;  f.north_m = n;  f.east_m = e;  f.impact_mps = std::sqrt(vn * vn + ve * ve + vd * vd);
            return f;
        }
        n += dn;  e += de;  h += dh;  t += dt;
    }
    return f;
}

struct Point { double north_m = 0, east_m = 0; };
// Where the drone has to be (at the height and speed it was given) to let go so that the load lands on the target.
inline Point release_point(double target_north, double target_east, const Fall& f) { return Point{target_north - f.north_m, target_east - f.east_m}; }

// ---- a released load as a moving point ---------------------------------------------------------------------------------------
// The simulator steps this every loop (same equations as fall()). h is the height above the ground, up positive.
struct Drop {
    bool active = false, landed = false, pred_ok = false;
    double n = 0, e = 0, h = 0, vn = 0, ve = 0, vd = 0, t = 0, mass_kg = 0.5, cda_m2 = 0.05, rho = 1.225;
    double pred_n = 0, pred_e = 0;                // where fall() said it would land
    void start(double n0, double e0, double h0, double vn0, double ve0, double vd0, double mass, double cda_value) {
        *this = Drop();
        active = true;  n = n0;  e = e0;  h = h0;  vn = vn0;  ve = ve0;  vd = vd0;  mass_kg = mass;  cda_m2 = cda_value;
    }
    void step(double dt, double wind_north, double wind_east) {
        if (!active || landed || dt <= 0 || mass_kg <= 0) return;
        const int parts = std::max(1, (int)std::ceil(dt / 0.0005 - 1e-9));
        const double d = dt / parts, k = 0.5 * rho * cda_m2 / mass_kg;
        for (int i = 0; i < parts && !landed; ++i) {
            const double rn = vn - wind_north, re = ve - wind_east, rd = vd, sp = std::sqrt(rn * rn + re * re + rd * rd);
            vn -= k * sp * rn * d;   ve -= k * sp * re * d;   vd += (kG - k * sp * rd) * d;
            const double dn = vn * d, de = ve * d, dh = -vd * d;
            if (h + dh <= 0) {
                const double part = h / -dh;
                n += dn * part;  e += de * part;  t += d * part;  h = 0;  landed = true;
            } else { n += dn;  e += de;  h += dh;  t += d; }
        }
    }
};

// ---- the release on the drone ------------------------------------------------------------------------------------------------
// The simulator asks for mass() every step; release() can only happen once.
struct Rig {
    double bare_kg = 1, payload_kg = 0, off_forward_m = 0, off_right_m = 0;
    bool held = true;
    double mass_kg() const { return bare_kg + (held ? payload_kg : 0.0); }
    bool release() { if (!held || payload_kg <= 0) return false;  held = false;  return true; }
    void reload() { held = true; }
};

// ---- warnings ----------------------------------------------------------------------------------------------------------------
struct Check { std::vector<std::string> warnings, missing; };

inline std::string whole(double v) { return std::to_string((long)std::lround(v)); }

// payload_g: the load. arm_m: centre to motor. The 1.2 factor is the margin the build guides give for load tests; the 5 percent rule is my own rule of thumb.
inline Check check(const Release& r, double payload_g, double arm_m, const Balance& b) {
    Check c;
    if (r.rated_g < 0) c.missing.push_back("the release's rated load is not known");
    else if (payload_g > r.rated_g) c.warnings.push_back("the load (" + whole(payload_g) + " g) is more than the release holds (" + whole(r.rated_g) + " g)");
    else if (payload_g * 1.2 > r.rated_g) c.warnings.push_back("less than 20% margin: " + whole(payload_g) + " g on a release rated " + whole(r.rated_g) + " g (build guides test with 1.2 x the load)");
    if (r.mass_g < 0) c.missing.push_back("the release hardware's own mass is not known (it is counted as 0 g)");
    if (r.control == "aux_light") c.warnings.push_back("this release is triggered by another maker's drone light: it cannot be driven from our board");
    if (r.control == "unknown") c.missing.push_back("how this release is controlled is not known");
    if (arm_m > 0 && b.cg_shift_m > 0.05 * arm_m) c.warnings.push_back("the load pulls the centre of gravity " + std::to_string((int)std::lround(b.cg_shift_m * 1000)) + " mm: more than 5% of the arm length");
    if (b.hover_before > 60) c.warnings.push_back("with the load the hover needs " + whole(b.hover_before) + "% throttle: little reserve");
    return c;
}

}  // namespace payload
