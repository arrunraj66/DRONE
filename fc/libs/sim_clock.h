// sim_clock.h: pause, single step and speed of the simulation. Plain logic, no window.
#pragma once
#include <algorithm>

struct SimClock {
    bool paused = false;
    float speed = 1.0f;                      // 1 = real time
    double step_left = 0;                    // seconds still to run while paused

    void step(double seconds = 0.1) { paused = true;  step_left += seconds; }
    // How much simulated time to run for this screen frame. dt: real seconds since the last frame.
    double take(double dt, bool slow_key) {
        dt = std::min(dt, 0.05);             // a hiccup on the screen must not become a jump in the air
        if (paused) { const double t = step_left;  step_left = 0;  return t; }
        step_left = 0;
        return dt * (slow_key ? 0.2 : (double)speed);
    }
};
