// battery.h: a lithium pack. It holds a charge, its voltage falls as that charge runs out, and it sags
// further while current is being drawn. No flight-controller code in here: this is part of the pretend world.
#pragma once
#include <algorithm>
#include <cmath>

struct BatteryParams {
    double cells = 0;              // how many cells in series (4 = "4S"). 0 = no battery at all, nothing changes
    double capacity_ah = 0;        // how much charge a full pack holds, amp hours
    double resistance_ohm = 0;     // the pack's own resistance: this is what makes the voltage sag under load
    double watts_per_newton = 0;   // how many watts it takes to make one newton of thrust (motor + propeller together)
    bool on() const { return cells > 0 && capacity_ah > 0; }
    double full_volts() const { return cells * 4.2; }        // a lithium cell is 4.2 V when full
};

namespace battery {

// A typical lithium cell: how many volts it rests at when it is this full (1 = full, 0 = empty).
// These are ordinary round numbers for a LiPo, good enough to feel right. Measure your own pack to do better.
inline double cell_volts(double full_fraction) {
    static const double soc[]  = {0.00, 0.05, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00};
    static const double volt[] = {3.20, 3.40, 3.52, 3.62, 3.68, 3.72, 3.77, 3.82, 3.88, 3.95, 4.05, 4.20};
    const int n = 12;
    const double f = std::clamp(full_fraction, 0.0, 1.0);
    for (int i = 1; i < n; ++i)
        if (f <= soc[i]) {
            const double t = (f - soc[i - 1]) / (soc[i] - soc[i - 1]);
            return volt[i - 1] + t * (volt[i] - volt[i - 1]);
        }
    return volt[n - 1];
}

// What the pack reads with nothing drawing from it.
inline double resting_volts(const BatteryParams& b, double charge_ah) {
    if (!b.on()) return 0;
    return b.cells * cell_volts(charge_ah / b.capacity_ah);
}

// Drawing power pulls the voltage down, and a lower voltage means MORE current for the same power, so the two
// chase each other. Power = volts x amps and volts = resting - amps x resistance give one tidy answer:
//      amps = (resting - sqrt(resting^2 - 4 x resistance x watts)) / (2 x resistance)
// If the pack simply cannot deliver that many watts, it gives all it can, which is at half its resting voltage.
inline void draw(const BatteryParams& b, double charge_ah, double watts, double* volts_out, double* amps_out) {
    const double v0 = resting_volts(b, charge_ah);
    if (!b.on() || v0 <= 0 || watts <= 0) { *volts_out = v0;  *amps_out = 0;  return; }
    if (b.resistance_ohm <= 0) { *volts_out = v0;  *amps_out = watts / v0;  return; }
    const double inside = v0 * v0 - 4 * b.resistance_ohm * watts;
    if (inside <= 0) { *volts_out = v0 / 2;  *amps_out = v0 / (2 * b.resistance_ohm);  return; }   // flat out
    *amps_out = (v0 - std::sqrt(inside)) / (2 * b.resistance_ohm);
    *volts_out = v0 - *amps_out * b.resistance_ohm;
}

}  // namespace battery
