#include "quadsim.h"
#include <cmath>
#include <stdexcept>
#include "atmosphere.h"
#include "motor_params.h"

QuadParams QuadParams::from_cfg(const Cfg& c) {
    if (c.has("body.mass_kg")) return from_vehicle_cfg(c);       // the hand-typed vehicle.cfg
    QuadParams p;
    p.mass = c.num("mass_kg");   p.kT = c.num("kT_n_per_rad2_s2");  p.kQ = c.num("kQ_nm_per_rad2_s2");
    p.w_max = c.num("motor_max_speed_rad_s");  p.tau = c.num("motor_time_constant_s");
    p.inertia = {c.num("ixx"), c.num("iyy"), c.num("izz")};
    for (int i = 0; i < 4; ++i) {
        std::string k = "motor" + std::to_string(i);
        p.x[i] = c.num(k + ".x_m");  p.y[i] = c.num(k + ".y_m");  p.spin[i] = c.num(k + ".spin");
    }
    return p;
}

QuadParams QuadParams::from_vehicle_cfg(const Cfg& c) {
    QuadParams p;
    MotorParams m = motor_from_cfg(c);                           // rpm, newtons -> kT, kQ, w_max, tau
    p.kT = m.kT;  p.kQ = m.kQ;  p.w_max = m.w_max;  p.tau = m.tau;
    p.mass    = c.num("body.mass_kg");
    p.inertia = {c.num("body.inertia_x_kgm2"), c.num("body.inertia_y_kgm2"), c.num("body.inertia_z_kgm2")};
    if (c.has("drag.body_cda_m2"))      p.drag_body_cda = c.num("drag.body_cda_m2");          // optional lines: missing = no drag
    if (c.has("drag.rotor_n_per_ms"))  p.drag_rotor    = c.num("drag.rotor_n_per_ms");
    if (c.has("drag.rot_nms_per_rad")) p.drag_rot      = c.num("drag.rot_nms_per_rad");
    if (c.has("ground.leg_drop_m"))    p.leg_drop_m    = c.num("ground.leg_drop_m");       // optional lines: missing = no ground
    if (c.has("ground.spring_n_per_m")) p.ground_k     = c.num("ground.spring_n_per_m");
    if (c.has("ground.damp_n_per_ms")) p.ground_c      = c.num("ground.damp_n_per_ms");
    if (c.has("ground.friction"))      p.ground_mu     = c.num("ground.friction");
    if (c.has("battery.cells"))            p.battery.cells            = c.num("battery.cells");        // optional: no cells = no battery
    if (c.has("battery.capacity_ah"))      p.battery.capacity_ah      = c.num("battery.capacity_ah");
    if (c.has("battery.resistance_ohm"))   p.battery.resistance_ohm   = c.num("battery.resistance_ohm");
    if (c.has("battery.watts_per_newton")) p.battery.watts_per_newton = c.num("battery.watts_per_newton");
    if (p.battery.cells < 0 || p.battery.capacity_ah < 0 || p.battery.resistance_ohm < 0 || p.battery.watts_per_newton < 0)
        throw std::runtime_error("the battery.* numbers cannot be negative");
    if (c.has("prop.diameter_m")) {                                              // optional: no diameter = the old thrust model
        const double d = c.num("prop.diameter_m");
        if (d < 0) throw std::runtime_error("prop.diameter_m cannot be negative");
        p.prop_area_m2 = 3.14159265358979 * (d / 2) * (d / 2);
    }
    if (c.has("prop.inertia_kgm2")) {
        p.prop_inertia = c.num("prop.inertia_kgm2");
        if (p.prop_inertia < 0) throw std::runtime_error("prop.inertia_kgm2 cannot be negative");
    }
    if (c.has("ground.effect")) p.ground_effect = c.num("ground.effect") != 0;
    if (p.leg_drop_m < 0 || p.ground_k < 0 || p.ground_c < 0 || p.ground_mu < 0) throw std::runtime_error("the ground.* numbers cannot be negative");
    if (p.drag_body_cda < 0 || p.drag_rotor < 0 || p.drag_rot < 0) throw std::runtime_error("the drag.* numbers cannot be negative");
    if (!(p.mass > 0))                                   throw std::runtime_error("body.mass_kg must be above 0");
    if (!(p.inertia.x > 0 && p.inertia.y > 0 && p.inertia.z > 0)) throw std::runtime_error("the three inertia values must be above 0");
    for (int i = 0; i < 4; ++i) {
        std::string k = "motor" + std::to_string(i);
        p.x[i] = c.num(k + ".x_m");  p.y[i] = c.num(k + ".y_m");  p.spin[i] = c.num(k + ".spin");
        if (p.spin[i] != 1 && p.spin[i] != -1) throw std::runtime_error(k + ".spin must be +1 or -1");
    }
    return p;
}

double hover_throttle(const QuadParams& p, double height_m, double charge_ah) {
    const double G = 9.80665;
    double kT = p.kT;
    if (p.prop_area_m2 > 0) {                                    // thinner air up there: the same motor speed pushes less
        const double rho0 = atmosphere::density_at(0.0);
        kT *= atmosphere::density_at(height_m) / rho0;
    }
    double w_max = p.w_max;
    if (p.battery.on()) {                                        // a sagging pack cannot spin the motors to their bench top speed
        const double q = charge_ah < 0 ? p.battery.capacity_ah : charge_ah;
        double v = 0, a = 0;
        battery::draw(p.battery, q, p.battery.watts_per_newton * p.mass * G, &v, &a);   // at a hover the thrust IS the weight
        w_max *= v / p.battery.full_volts();
    }
    return std::sqrt(p.mass * G / (4.0 * kT)) / w_max;           // 4 * kT * (u * w_max)^2 = m * g
}

double hover_throttle(const Cfg& c, double height_m, double charge_ah) {
    if (c.has("hover_throttle")) return c.num("hover_throttle");   // old calculator file
    return hover_throttle(QuadParams::from_cfg(c), height_m, charge_ah);
}

void QuadSim::set_motor_speed_to(double u) {
    double scale = 1;
    if (p_.battery.on()) {
        if (s.charge_ah < 0) s.charge_ah = p_.battery.capacity_ah;
        double v = 0, a = 0;
        battery::draw(p_.battery, s.charge_ah, p_.battery.watts_per_newton * p_.mass * 9.80665, &v, &a);
        scale = v / p_.battery.full_volts();        // the sag at a hover: close enough to start a run with
    }
    for (auto& w : s.motor_w) w = u * p_.w_max * scale;
}

namespace {
constexpr double G = 9.80665;
constexpr double AIR_DENSITY = 1.225;        // kg/m^3 at sea level, 15 C
// "Derivative": same fields as QuadState, but each one means "how fast this changes".
QuadState deriv(const QuadParams& p, const QuadState& s, const std::array<double, 4>& u, Vec3* acc_world,
                double* volts_out = nullptr, double* amps_out = nullptr, Vec3 wind = Vec3{0, 0, 0}, const Obstacles* obs = nullptr);
double contact_forces(const Obstacles& o, const QuadParams& p, const QuadState& s, Vec3* force_world, Vec3* torque_body);
// Solid things (piece 48). Nine points of the drone can touch them: the four propeller tips (a ball of 9 cm), the four feet, and the middle
// (a ball of 11 cm). A point that has sunk into a solid is pushed out along the nearest face by a spring and a damper, just like the ground,
// and rubbed sideways by the same friction. The force also twists the drone about its middle. Returns the deepest sink, m.
double contact_forces(const Obstacles& o, const QuadParams& p, const QuadState& s, Vec3* force_world, Vec3* torque_body) {
    const double k = p.ground_k > 0 ? p.ground_k : 2000.0, c = p.ground_c > 0 ? p.ground_c : 40.0, mu = p.ground_mu;
    double worst = 0;
    auto one = [&](Vec3 body, double r) {
        const Vec3 pw = s.pos + rotate(s.q, body);
        double depth = 0;  Vec3 n{0, 0, 0}, sv{0, 0, 0};
        if (!o.probe(pw, r, &depth, &n, &sv)) return;
        const Vec3 vp = s.vel + rotate(s.q, cross(s.omega, body)) - sv;  // how fast this point moves, world axes, seen from the solid (a moving roof carries it, a moving wall pushes it)
        const double vn = dot(vp, n);                                    // negative: moving into the surface
        const double push = k * depth + c * std::max(0.0, -vn);
        Vec3 f = n * push;
        const Vec3 vt = vp - n * vn;
        const double side = norm(vt);
        if (side > 1e-9 && mu > 0) f = f - vt * (mu * push * std::min(1.0, side / 0.05) / side);
        *force_world = *force_world + f;
        *torque_body = *torque_body + cross(body, rotate_inverse(s.q, f));
        worst = std::max(worst, depth);
    };
    for (int i = 0; i < 4; ++i) {
        one(Vec3{p.x[i], p.y[i], 0}, 0.09);
        if (p.leg_drop_m > 0) one(Vec3{p.x[i], p.y[i], p.leg_drop_m}, 0.0);
    }
    one(Vec3{0, 0, 0}, 0.11);
    return worst;
}
QuadState deriv(const QuadParams& p, const QuadState& s, const std::array<double, 4>& u, Vec3* acc_world,
                double* volts_out, double* amps_out, Vec3 wind, const Obstacles* obs) {
    // How fast the drone moves THROUGH THE AIR. Drag, the propellers, everything aerodynamic uses this and
    // not the speed over the ground. Standing still in a 10 m/s wind feels exactly like flying at 10 m/s.
    const Vec3 v_air = s.vel - wind;
    QuadState d;
    d.charge_ah = 0;                    // a rate of change: zero unless the battery below sets it (the default -1 of a state means "pack not started")
    Vec3 force_body{0, 0, 0}, torque{0, 0, 0};
    double total_thrust = 0;
    // The propeller as a disc (piece 32). A propeller works by throwing air downwards. The push it gives is
    //      thrust = 1/2 x air density x disc area x (speed of the air leaving - speed of the air arriving)^2 undone,
    // which works out as   thrust = 1/2 rho A (v_out^2 - v_in^2).  Writing v_out in terms of the motor speed
    // (the two must agree when the drone is standing still at sea level) turns the whole thing into
    //      thrust = (rho / rho at sea level) x kT x w^2   -   1/2 x rho x A x v_in^2
    // so the familiar kT w^2 is simply the first part with still air at sea level. v_in is how fast THIS
    // propeller is climbing through the air: a climbing propeller meets air that is already coming at it, so
    // it can throw it down less hard, and it pushes less. That is what caps a drone's climb rate.
    const bool disc = p.prop_area_m2 > 0;
    // Ground effect. A hovering propeller pushes a column of air downwards. Close to the ground that air
    // cannot get out of the way, it piles up underneath, and the same motors lift more. The usual formula
    // (Cheeseman and Bennett) is   thrust near the ground / thrust high up = 1 / (1 - (R / 4z)^2)
    // with R the propeller's radius and z its height. At one radius up that is +7%; at two radii, +2%;
    // by three it has all but gone. Very close to the ground the formula runs away, so it is capped.
    double ground_gain = 1;
    if (disc && p.ground_effect) {
        const double radius = std::sqrt(p.prop_area_m2 / 3.14159265358979);
        const double z = std::max(0.15 * radius, -s.pos.z - (p.ground_shape ? p.ground_shape->height(s.pos.x, s.pos.y) : 0.0));      // height of the propellers above the ground
        const double k = radius / (4 * z);
        ground_gain = std::min(1.4, 1.0 / std::max(0.05, 1.0 - k * k));
    }
    static const double RHO0 = atmosphere::density_at(0.0);   // 1.225, worked out the SAME way as density_at, so that
                                                              // at sea level the new formula gives exactly the old one
    const double rho = disc ? atmosphere::density_at(-s.pos.z) : AIR_DENSITY;
    const Vec3 v_body_air = disc ? rotate_inverse(s.q, v_air) : Vec3{0, 0, 0};
    for (int i = 0; i < 4; ++i) {
        double w2 = s.motor_w[i] * s.motor_w[i];
        double T = p.kT * w2;                                   // thrust of motor i, pushes UP = -z body
        if (disc) {
            const Vec3 arm{p.x[i], p.y[i], 0};
            const double climb = -(v_body_air + cross(s.omega, arm)).z;      // how fast this propeller goes UP through the air
            const double v_in = std::max(0.0, climb);
            T = (rho / RHO0) * T - 0.5 * rho * p.prop_area_m2 * v_in * v_in;
            if (T < 0) T = 0;                                   // a propeller cannot pull the drone down
            T *= ground_gain;                                   // and more of it close to the ground (see below)
        }
        T *= p.health[i];                                       // a damaged motor or propeller pushes less
        force_body.z -= T;
        torque.x += -p.y[i] * T;                                // right-side motor -> rolls left
        torque.y +=  p.x[i] * T;                                // front motor      -> nose up
        torque.z +=  p.spin[i] * p.kQ * w2 * p.health[i];                     // CCW prop -> body twists clockwise = nose right
        total_thrust += T;
    }
    // The battery (piece 33). The four motors together need watts_per_newton watts for every newton they
    // are making. Pulling those watts out of the pack drops its voltage, and a motor fed less voltage cannot
    // spin as fast: its top speed falls in step with the voltage. So a tired pack flies like a heavier drone.
    double volt_scale = 1;
    if (p.battery.on()) {
        const double watts = p.battery.watts_per_newton * total_thrust;
        double v = 0, a = 0;
        battery::draw(p.battery, std::max(0.0, s.charge_ah), watts, &v, &a);
        if (volts_out) *volts_out = v;
        if (amps_out) *amps_out = a;
        volt_scale = v / p.battery.full_volts();
        d.charge_ah = -a / 3600.0;                              // amps for one second take away that many amp-SECONDS
    }
    for (int i = 0; i < 4; ++i)
        d.motor_w[i] = (u[i] * p.w_max * volt_scale - s.motor_w[i]) / p.tau;   // motor speed chases its command
    // Propeller drag: sideways wind through the spinning propellers pushes back, more when they spin faster. Works in body axes (x, y only).
    if (p.drag_rotor > 0) {
        const Vec3 vb = rotate_inverse(s.q, v_air);
        const double spin_share = (s.motor_w[0] + s.motor_w[1] + s.motor_w[2] + s.motor_w[3]) / (4.0 * p.w_max);   // 0 = stopped, 1 = full speed
        force_body.x -= p.drag_rotor * spin_share * vb.x;
        force_body.y -= p.drag_rotor * spin_share * vb.y;
    }
    Vec3 force_world{0, 0, 0};
    // The ground. Each foot sits under its motor arm, p.leg_drop_m below the middle. A foot that has gone
    // below ground level is pushed back up by a spring (the deeper, the harder) and a damper (the faster it
    // comes down, the harder), and is rubbed sideways by friction so the drone does not slide for ever.
    if (p.leg_drop_m > 0 && p.ground_k > 0) {
        const Vec3 v_body = rotate_inverse(s.q, s.vel);
        for (int i = 0; i < 4; ++i) {
            const Vec3 foot_body{p.x[i], p.y[i], p.leg_drop_m};       // from the middle to this foot, body axes (z down)
            const Vec3 arm_world = rotate(s.q, foot_body);
            const double floor_h = p.ground_shape ? p.ground_shape->height(s.pos.x + arm_world.x, s.pos.y + arm_world.y) : 0.0;
            const double depth = s.pos.z + arm_world.z + floor_h;               // NED: z grows DOWNWARDS, so above 0 means under the ground
            if (depth <= 0) continue;                                 // this foot is still in the air
            const Vec3 v_foot = rotate(s.q, v_body + cross(s.omega, foot_body));   // how fast this foot moves, world axes
            const double push = p.ground_k * depth + p.ground_c * std::max(0.0, v_foot.z);   // newtons, straight up
            Vec3 f{0, 0, -push};                                      // up is -z in NED
            const double side = std::sqrt(v_foot.x * v_foot.x + v_foot.y * v_foot.y);
            if (side > 1e-9 && p.ground_mu > 0) {
                const double grip = p.ground_mu * push * std::min(1.0, side / 0.05);   // eased in below 5 cm/s so a resting drone does not shiver
                f.x = -grip * v_foot.x / side;  f.y = -grip * v_foot.y / side;
            }
            force_world = force_world + f;
            torque = torque + cross(foot_body, rotate_inverse(s.q, f));   // the same force also twists the drone about its middle
        }
    }
    if (obs && obs->any()) contact_forces(*obs, p, s, &force_world, &torque);       // buildings, pillars, trunks (piece 48)
    Vec3 a = (rotate(s.q, force_body) + force_world) * (1.0 / p.mass) + Vec3{0, 0, G};   // thrust + ground + gravity (down = +z)
    // Body drag: the air pushes against the motion, with a force that grows with the SQUARE of the speed (in world axes).
    if (p.drag_body_cda > 0) {
        const double speed = std::sqrt(v_air.x * v_air.x + v_air.y * v_air.y + v_air.z * v_air.z);
        a = a - v_air * (0.5 * AIR_DENSITY * p.drag_body_cda * speed / p.mass);
    }
    *acc_world = a;
    d.pos = s.vel;
    d.vel = a;
    // quaternion rate: q_dot = 0.5 * q * (0, omega)
    Quat qd = s.q * Quat{0, s.omega.x, s.omega.y, s.omega.z};
    d.q = {0.5*qd.w, 0.5*qd.x, 0.5*qd.y, 0.5*qd.z};
    // Euler's rotation equation: I * omega_dot = torque - omega x (I * omega)
    Vec3 Iw{p.inertia.x*s.omega.x, p.inertia.y*s.omega.y, p.inertia.z*s.omega.z};
    // The propellers are gyroscopes. Each one stores angular momentum along the body's z axis; tilt the
    // drone and that momentum pushes back SIDEWAYS, at right angles to both. Twist = -(body rate) x (stored
    // momentum). On a quad the two clockwise and two anticlockwise propellers cancel while all four spin at
    // the same rate, so it shows up only while yawing or snapping about, which is exactly when it matters.
    Vec3 gyro{0, 0, 0};
    if (p.prop_inertia > 0) {
        double hz = 0;
        for (int i = 0; i < 4; ++i) hz += p.spin[i] * s.motor_w[i];
        hz *= p.prop_inertia;
        gyro = {-s.omega.y * hz, s.omega.x * hz, 0};
    }
    Vec3 r = torque + gyro - cross(s.omega, Iw) - s.omega * p.drag_rot;   // the last part: the air slows a turning body
    d.omega = {r.x/p.inertia.x, r.y/p.inertia.y, r.z/p.inertia.z};
    return d;
}
// s + d*h  (used to build the RK4 half-steps)
QuadState advance(QuadState s, const QuadState& d, double h) {
    s.pos = s.pos + d.pos*h;  s.vel = s.vel + d.vel*h;  s.omega = s.omega + d.omega*h;
    s.charge_ah += d.charge_ah*h;
    s.q = {s.q.w + d.q.w*h, s.q.x + d.q.x*h, s.q.y + d.q.y*h, s.q.z + d.q.z*h};
    for (int i = 0; i < 4; ++i) s.motor_w[i] += d.motor_w[i]*h;
    return s;
}
}  // namespace

void QuadSim::step(const std::array<double, 4>& u, double dt) {
    if (s.charge_ah < 0) s.charge_ah = p_.battery.capacity_ah;      // first step: the pack starts full
    const Vec3 air = wind_now() + obstacles.wind_at(s.pos);   // the air is held still for the whole step: all four RK4 tries must agree (a wind zone adds to it)
    Vec3 a1, a2, a3, a4;
    QuadState k1 = deriv(p_, s, u, &a1, nullptr, nullptr, air, &obstacles);
    QuadState k2 = deriv(p_, advance(s, k1, dt/2), u, &a2, nullptr, nullptr, air, &obstacles);
    QuadState k3 = deriv(p_, advance(s, k2, dt/2), u, &a3, nullptr, nullptr, air, &obstacles);
    QuadState k4 = deriv(p_, advance(s, k3, dt),   u, &a4, nullptr, nullptr, air, &obstacles);
    // weighted average of the four slopes: (k1 + 2 k2 + 2 k3 + k4) / 6
    QuadState k;
    k.pos = (k1.pos + 2.0*k2.pos + 2.0*k3.pos + k4.pos) * (1.0/6);
    k.vel = (k1.vel + 2.0*k2.vel + 2.0*k3.vel + k4.vel) * (1.0/6);
    k.omega = (k1.omega + 2.0*k2.omega + 2.0*k3.omega + k4.omega) * (1.0/6);
    k.q = {(k1.q.w + 2*k2.q.w + 2*k3.q.w + k4.q.w)/6, (k1.q.x + 2*k2.q.x + 2*k3.q.x + k4.q.x)/6,
           (k1.q.y + 2*k2.q.y + 2*k3.q.y + k4.q.y)/6, (k1.q.z + 2*k2.q.z + 2*k3.q.z + k4.q.z)/6};
    for (int i = 0; i < 4; ++i)
        k.motor_w[i] = (k1.motor_w[i] + 2*k2.motor_w[i] + 2*k3.motor_w[i] + k4.motor_w[i]) / 6;
    k.charge_ah = (k1.charge_ah + 2*k2.charge_ah + 2*k3.charge_ah + k4.charge_ah) / 6;
    s = advance(s, k, dt);
    s.q = normalized(s.q);                                    // keep the rotation a pure rotation
    // accelerometer = (acceleration - gravity) seen in the body frame; gravity is the +z part of 'a'
    Vec3 a_end;
    volts_ = battery::resting_volts(p_.battery, std::max(0.0, s.charge_ah));   // with the motors off this is all there is
    amps_ = 0;
    deriv(p_, s, u, &a_end, &volts_, &amps_, air, &obstacles);            // acceleration, volts and amps at the END of the step
    gusts_.update(wind, dt);                                  // and the gusts move on one step
    accel_body_ = rotate_inverse(s.q, a_end - Vec3{0, 0, G});
}

double QuadSim::obstacle_depth() const {
    if (!obstacles.any()) return 0;
    Vec3 f{0, 0, 0}, t{0, 0, 0};
    return contact_forces(obstacles, p_, s, &f, &t);
}
