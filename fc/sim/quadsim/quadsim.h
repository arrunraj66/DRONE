// quadsim: the "fake quadcopter". Pure physics, no flight-controller code in here.
#pragma once
#include <array>
#include "battery.h"
#include "wind.h"
#include "cfg.h"
#include "obstacles.h"
#include "quat.h"
#include <algorithm>
#include "ground.h"

struct QuadParams {
    double mass, kT, kQ, w_max, tau;       // kg, N/(rad/s)^2, Nm/(rad/s)^2, rad/s, s
    Vec3   inertia;                        // Ixx, Iyy, Izz  kg m^2
    std::array<double, 4> x, y, spin;      // motor position (m, FRD) and spin sign (+1 = CCW)
    // Air drag (all three default to 0 = no drag, so older files behave as before):
    double drag_body_cda = 0;              // body drag: Cd * frontal area, m^2.   Force = 1/2 * air density * CdA * speed^2, against the motion
    double drag_rotor    = 0;              // propeller drag: N per (m/s) of sideways speed when the motors run at full speed (less at lower speed)
    double drag_rot      = 0;              // turning drag: N*m per (rad/s) of body turn rate (the air slows a spinning body)
    // The propeller as a disc (0 = off: thrust is kT * w^2 and nothing else, exactly as before piece 32):
    double prop_area_m2  = 0;              // the circle one propeller sweeps, m^2 (pi x radius^2)
    double prop_inertia  = 0;              // how hard ONE spinning propeller is to tilt, kg m^2. 0 = no gyroscope
    bool   ground_effect = false;          // near the ground the downwash cannot escape and the drone lifts more
    // The ground (all default to 0 = no ground at all, so older files fall straight through):
    double leg_drop_m    = 0;              // how far BELOW the middle the feet are, m. 0 = no feet, no ground
    double ground_k      = 0;              // how hard the ground pushes back, N per metre a foot sinks in
    double ground_c      = 0;              // how much the ground soaks up a landing, N per (m/s) of downward speed
    double ground_mu     = 0;              // how much the feet grip, sideways force / downward force (rubber on grass is about 0.8)
    BatteryParams battery;                 // the pack (all zeros = no battery, nothing changes)
    std::array<double, 4> health{1, 1, 1, 1};  // how much of its push each motor still gives (1 = healthy, 0 = dead)
    const Ground* ground_shape = nullptr;      // hills (piece L6). Null = flat ground at height 0, as before
    static QuadParams from_cfg(const Cfg& c);          // old way: derived.cfg from the calculator
    static QuadParams from_vehicle_cfg(const Cfg& c);  // new way: config/vehicle.cfg, typed by hand
};

// The throttle (0..1) at which the four motors together lift exactly the weight. Motor speed is proportional to throttle.
// height_m matters only when the file gives a propeller diameter: the air up there is thinner, so it takes more throttle.
// charge_ah below 0 means a full pack.
double hover_throttle(const QuadParams& p, double height_m = 0, double charge_ah = -1);
// Same, straight from a config file: uses a "hover_throttle" line if the file has one (calculator file), else works it out.
double hover_throttle(const Cfg& c, double height_m = 0, double charge_ah = -1);

struct QuadState {
    Vec3 pos, vel;                         // world NED, metres, m/s   (height = -pos.z)
    Quat q;                                // body -> world
    Vec3 omega;                            // body rates, rad/s
    std::array<double, 4> motor_w{};       // real motor speeds, rad/s
    double charge_ah = -1;                 // what is left in the pack. -1 = not started yet, filled in on the first step
};

class QuadSim {
public:
    explicit QuadSim(const QuadParams& p) : p_(p) {}
    void set_motor_speed_to(double u);                         // start with motors already spinning at command u
    void step(const std::array<double, 4>& u, double dt);      // u = motor commands 0..1, one RK4 step
    WindParams wind;                                           // moving air. Not from vehicle.cfg: the wind belongs to
                                                               // the DAY, not to the drone. Set it and it blows.
    Vec3 wind_now() const { return gusts_.velocity(wind); }    // where the air is going right now, world NED
    Obstacles obstacles;                                       // buildings, pillars, wind zones (piece 48). Empty = an empty world, exactly as before
    double obstacle_depth() const;                             // how far the deepest touching point sinks into a solid right now, m (0 = touching nothing)
    Vec3 accel_body() const { return accel_body_; }            // what an accelerometer would read
    double volts() const { return volts_; }                    // what the battery reads right now, under load
    double amps() const { return amps_; }                      // what the four motors are drawing right now
    void set_health(int motor, double h) { p_.health[(size_t)motor] = std::max(0.0, std::min(1.0, h)); }
    void set_ground(const Ground* g) { p_.ground_shape = g; }
    void set_mass(double kg) { if (kg > 0) p_.mass = kg; }     // a load was let go (piece 61b). Only the mass changes: inertia and the thrust numbers stay
    QuadState s;
private:
    QuadParams p_;
    Vec3 accel_body_;
    double volts_ = 0, amps_ = 0;
    Wind gusts_;
};
