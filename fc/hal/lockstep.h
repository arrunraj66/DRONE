// lockstep.h: simulator and flight code take turns. Same input always gives the same result.
#pragma once
#include "hal_sim.h"

template <class FlightT>
void run_lockstep(HalSim& hal, FlightT& flight, double seconds) {
    const long ticks = (long)(seconds * 1e6 / (double)hal.period_us() + 0.5);
    for (long k = 0; k < ticks; ++k) {
        hal.tick();            // 1) the world advances one period and produces a new IMU sample
        flight.step(hal);      // 2) the flight code runs once on that sample and sets the motors
    }
}
