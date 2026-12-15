// flight_fit.h: work the simulator's numbers out from ONE real flight.
//
// Bench tests are a nuisance. But if you fly your own drone once and write down six things, most of what the
// simulator needs falls straight out of them. Each line below is a short piece of school physics:
//
//   THRUST     At a hover the four motors hold the weight, and thrust goes with the SQUARE of the throttle:
//              4 x max_thrust x (hover throttle)^2 = m g, so  max_thrust = m g / (4 x hover throttle^2).
//              Hover at 43% and you know each motor can give about 5.4 times its share of the weight.
//
//   DRAG       Flying level at a steady speed, the drone leans. The lean tilts the thrust: the upright part
//              still holds the weight, and the sideways part exactly balances the drag, so
//              drag = m g tan(lean). Drag is also 1/2 rho CdA v^2, which gives  CdA = m g tan(lean) / (1/2 rho v^2).
//
//   POWER      Hovering, the pack gives volts x amps watts and the motors make m g newtons of thrust, so
//              watts_per_newton = volts x amps / (m g). That one number covers the ESC, motor and propeller.
#pragma once
#include <cmath>
#include <stdexcept>
#include <string>

struct FlightMeasured {
    double mass_kg = 0;          // the whole drone as flown, with its battery
    double hover_throttle = 0;   // the stick position that held a steady hover, 0 to 1
    double speed_mps = 0;        // a steady level speed you flew at          (optional: 0 skips the drag)
    double lean_deg = 0;         // how far it leaned over to hold that speed (optional: 0 skips the drag)
    double volts = 0;            // what the pack read while hovering          (optional: 0 skips the power)
    double amps = 0;             // what it was drawing while hovering         (optional: 0 skips the power)
};

struct FlightFit {
    double max_thrust_n = 0;     // -> motor.max_thrust_n
    double body_cda_m2 = 0;      // -> drag.body_cda_m2            (0 if no speed and lean were given)
    double watts_per_newton = 0; // -> battery.watts_per_newton    (0 if no volts and amps were given)
    double thrust_to_weight = 0; // what falls out of max_thrust_n
    double hover_watts = 0;      // volts x amps
    bool has_drag = false, has_power = false;
};

inline FlightFit fit_flight(const FlightMeasured& m, double air_density = 1.225) {
    const double G = 9.80665, PI = 3.14159265358979;
    if (!(m.mass_kg > 0)) throw std::runtime_error("the weight must be above 0");
    if (!(m.hover_throttle > 0.02 && m.hover_throttle < 1.0))
        throw std::runtime_error("the hover throttle must be between 0.02 and 1 (it is a stick position, not a percentage)");
    const double weight = m.mass_kg * G;

    FlightFit f;
    f.max_thrust_n = weight / (4 * m.hover_throttle * m.hover_throttle);
    f.thrust_to_weight = 4 * f.max_thrust_n / weight;        // = 1 / hover_throttle^2

    if (m.speed_mps > 0 && m.lean_deg > 0) {
        if (m.lean_deg >= 80) throw std::runtime_error("a lean of 80 degrees or more is not a steady level flight");
        f.body_cda_m2 = weight * std::tan(m.lean_deg * PI / 180.0) / (0.5 * air_density * m.speed_mps * m.speed_mps);
        f.has_drag = true;
    }
    if (m.volts > 0 && m.amps > 0) {
        f.hover_watts = m.volts * m.amps;
        f.watts_per_newton = f.hover_watts / weight;
        f.has_power = true;
    }
    return f;
}

// Plain-words warnings about a fit that looks unlikely. Empty means nothing stood out.
inline std::string fit_warnings(const FlightFit& f) {
    std::string w;
    auto say = [&](const std::string& s) { w += "  warning: " + s + "\n"; };
    if (f.thrust_to_weight > 12) say("thrust to weight comes out at " + std::to_string((int)f.thrust_to_weight) +
                                     ": that is racing-drone territory. Was the hover throttle really that low?");
    if (f.thrust_to_weight < 1.4) say("thrust to weight is only " + std::to_string(f.thrust_to_weight) +
                                      ": this drone can barely lift itself and will fly badly");
    if (f.has_drag && f.body_cda_m2 > 0.5) say("the drag area is very large. Check the lean angle and the speed.");
    if (f.has_power && f.watts_per_newton < 4) say("under 4 watts per newton is better than an ideal propeller: check the current");
    if (f.has_power && f.watts_per_newton > 40) say("over 40 watts per newton is very thirsty: check the current and the voltage");
    return w;
}
