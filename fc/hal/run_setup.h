// run_setup.h: everything a simulated run needs besides the vehicle itself, read from the two config files.
#pragma once
#include <cmath>
#include <stdexcept>
#include "cfg.h"
#include "baro_model.h"
#include "imu_mount.h"
#include "mount_cfg.h"
#include "mag_model.h"
#include "sensors.h"

struct RunSetup {
    double       loop_hz = 400;            // how often the flight code runs                       (vehicle.cfg)
    double       physics_dt = 0.0005;      // simulator time step, seconds                         (sim_sensors.cfg, sim only)
    SensorParams sensors;                  // how the simulated sensors misbehave                  (sim_sensors.cfg, sim only)
    uint64_t     seed = 1;                 // which random numbers                                 (sim_sensors.cfg, sim only)
    ImuMount     mount;                    // how the IMU chip is turned and calibrated            (vehicle.cfg)
    double       baro_rate_hz = 50;        // new barometer readings per second                    (vehicle.cfg)
    BaroParams   baro;                     // how the simulated barometer misbehaves               (sim_sensors.cfg, sim only)
    double       mag_rate_hz = 100;        // new compass readings per second                      (vehicle.cfg)
    MagMount     mag_mount;                // how the compass chip is turned on the drone          (vehicle.cfg)
    MagParams    mag;                      // the earth's field and how the simulated compass misbehaves (sim_sensors.cfg, sim only)

    static RunSetup from_cfgs(const Cfg& vehicle, const Cfg& sim) {
        RunSetup r;
        r.loop_hz    = vehicle.num("loop.rate_hz");
        r.physics_dt = sim.num("sim.physics_dt_s");
        if (!(r.loop_hz >= 50 && r.loop_hz <= 2000)) throw std::runtime_error("loop.rate_hz must be between 50 and 2000");
        if (!(r.physics_dt > 0 && r.physics_dt <= 0.002)) throw std::runtime_error("sim.physics_dt_s must be above 0 and at most 0.002");
        const double steps = 1.0 / (r.loop_hz * r.physics_dt);
        if (std::fabs(steps - std::round(steps)) > 1e-9)
            throw std::runtime_error("loop.rate_hz times sim.physics_dt_s must give a whole number of physics steps per tick");
        r.sensors = SensorParams::from_cfg(sim);
        r.seed    = seed_from_cfg(sim);
        r.mount   = imu_mount_from_cfg(vehicle);
        r.baro_rate_hz = baro_rate_from_cfg(vehicle);
        r.baro         = BaroParams::from_cfg(sim);
        if (r.baro_rate_hz > r.loop_hz) throw std::runtime_error("baro.rate_hz must not be above loop.rate_hz");
        r.mag_rate_hz = mag_rate_from_cfg(vehicle);
        r.mag_mount   = mag_mount_from_cfg(vehicle);
        r.mag         = MagParams::from_cfg(sim);
        if (r.mag_rate_hz > r.loop_hz) throw std::runtime_error("mag.rate_hz must not be above loop.rate_hz");
        return r;
    }
};
