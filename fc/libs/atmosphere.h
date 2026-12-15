// atmosphere.h: how air pressure falls with height (the "standard atmosphere", ISA, valid up to 11 km).
// The simulator uses height -> pressure to fake a barometer. The flight side uses pressure -> height to read one.
#pragma once
#include <cmath>

namespace atmosphere {
constexpr double SEA_LEVEL_PA = 101325.0;     // standard pressure at sea level, pascals
constexpr double SEA_LEVEL_K  = 288.15;       // standard temperature at sea level, kelvin (15 C)
constexpr double LAPSE_K_PER_M = 0.0065;      // the air cools 6.5 K per 1000 m of climb
constexpr double EXPONENT = 5.25588;          // g * M / (R * L): follows from gravity, air's molar mass and the gas constant

// Pressure (Pa) at a height h (m) above the place where the pressure is p0 (Pa).
inline double pressure_at(double h_m, double p0 = SEA_LEVEL_PA) {
    return p0 * std::pow(1.0 - LAPSE_K_PER_M * h_m / SEA_LEVEL_K, EXPONENT);
}
constexpr double GAS_CONSTANT_AIR = 287.0528;   // J per kg per kelvin, for dry air
// How heavy the air is (kg per m^3) at a height h (m). At sea level this gives 1.225, the usual number.
// It comes straight from the gas law: density = pressure / (gas constant x temperature), and up there the
// air is both thinner AND colder.
inline double density_at(double h_m) {
    const double temperature_k = SEA_LEVEL_K - LAPSE_K_PER_M * h_m;
    return pressure_at(h_m) / (GAS_CONSTANT_AIR * temperature_k);
}
// The opposite: height (m) above the place where the pressure is p0, given a measured pressure p (Pa).
inline double height_from_pressure(double p_pa, double p0 = SEA_LEVEL_PA) {
    return (SEA_LEVEL_K / LAPSE_K_PER_M) * (1.0 - std::pow(p_pa / p0, 1.0 / EXPONENT));
}
}  // namespace atmosphere
