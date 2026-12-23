#!/usr/bin/env python3
# attf02.py: piece 64f1. Adds the attitude-filter hooks to user_api.h, guard.h, user_code.h, flight.h, flight.cpp. Check first; changes nothing if a piece is not found.
import shutil, sys
P = [
('libs/user_api.h', [
(r'''struct UserAngleOut { double rate[3]; };                               // rad/s: the turning speed to ask the rate loop for

''',
r'''struct UserAngleOut { double rate[3]; };                               // rad/s: the turning speed to ask the rate loop for
struct UserAttIn  { double gyro[3]; double accel[3]; double heading; double heading_valid; double fix[3]; double dt; };
                          // gyro rad/s and accel m/s^2, body axes. heading = the compass heading in rad (yaw), valid only if heading_valid is 1.
                          // fix = the small turn (world axes north, east, down, in rad) that the GPS speed check asks for this step; all zero without GPS.
                          // (An accelerometer on a multicopter feels only the thrust, so it cannot see a lean in flight: the GPS check is what can.)
struct UserAttOut { double q[4]; };                                    // the attitude as a quaternion w, x, y, z, turning body axes into world axes (north, east, down)

'''),
(r'''//   extern "C" void angle_reset();   extern "C" void angle_update(const UserAngleIn* in, UserAngleOut* out);
using UserResetFn       = void (*)();
''',
r'''//   extern "C" void angle_reset();   extern "C" void angle_update(const UserAngleIn* in, UserAngleOut* out);
//   extern "C" void att_reset();     extern "C" void att_update(const UserAttIn* in, UserAttOut* out);      // the attitude filter (piece 64f)
//   extern "C" int  att_debug(double* out, int max);   // optional: write up to max numbers you want to watch (for example the filter's uncertainty), return how many
using UserResetFn       = void (*)();
'''),
(r'''using UserAngleUpdateFn = void (*)(const UserAngleIn*, UserAngleOut*);
''',
r'''using UserAngleUpdateFn = void (*)(const UserAngleIn*, UserAngleOut*);
using UserAttUpdateFn   = void (*)(const UserAttIn*, UserAttOut*);
using UserDebugFn       = int (*)(double*, int);
'''),
]),
('libs/guard.h', [
(r'''#include <csetjmp>
#include <csignal>
''',
r'''#include <csetjmp>
#include <algorithm>
#include <csignal>
'''),
(r'''public:
    struct Fns { UserResetFn rate_reset = nullptr, angle_reset = nullptr;  UserRateUpdateFn rate_update = nullptr;  UserAngleUpdateFn angle_update = nullptr; };
    static Sandbox& instance() { static Sandbox s;  return s; }
''',
r'''public:
    struct Fns { UserResetFn rate_reset = nullptr, angle_reset = nullptr;  UserRateUpdateFn rate_update = nullptr;  UserAngleUpdateFn angle_update = nullptr;
                 UserResetFn att_reset = nullptr;  UserAttUpdateFn att_update = nullptr;  UserDebugFn att_debug = nullptr; };
    static Sandbox& instance() { static Sandbox s;  return s; }
'''),
(r'''    UserAngleUpdateFn angle_update() const { return fns_.angle_update ? &t_angle_update : nullptr; }
    bool faulted() const { return faulted_; }
''',
r'''    UserAngleUpdateFn angle_update() const { return fns_.angle_update ? &t_angle_update : nullptr; }
    UserResetFn       att_reset() const    { return fns_.att_reset ? &t_att_reset : nullptr; }
    UserAttUpdateFn   att_update() const   { return fns_.att_update ? &t_att_update : nullptr; }
    // Asks the typed code for the numbers it wants to show (att_debug). Under the same guard; 0 numbers if there is none or it is switched off.
    int debug_numbers(double* out, int max) { if (!fns_.att_debug || faulted_) return 0;  int n = 0;  Call c{this, AttDebug};  c.dbg = out;  c.dbg_max = max;  c.dbg_n = &n;  return guarded(c) ? std::max(0, std::min(n, max)) : 0; }
    bool faulted() const { return faulted_; }
'''),
(r'''private:
    enum Kind { RateReset, AngleReset, RateUpdate, AngleUpdate };
    struct Call { Sandbox* self;  Kind kind;  const UserRateIn* ri;  UserRateOut* ro;  const UserAngleIn* ai;  UserAngleOut* ao; };
    static void run(void* p) {
''',
r'''private:
    enum Kind { RateReset, AngleReset, RateUpdate, AngleUpdate, AttReset, AttUpdate, AttDebug };
    struct Call { Sandbox* self;  Kind kind;  const UserRateIn* ri = nullptr;  UserRateOut* ro = nullptr;  const UserAngleIn* ai = nullptr;  UserAngleOut* ao = nullptr;
                  const UserAttIn* ti = nullptr;  UserAttOut* to = nullptr;  double* dbg = nullptr;  int dbg_max = 0;  int* dbg_n = nullptr; };
    static void run(void* p) {
'''),
(r'''            case AngleUpdate: f.angle_update(c.ai, c.ao); break;
        }
''',
r'''            case AngleUpdate: f.angle_update(c.ai, c.ao); break;
            case AttReset:    f.att_reset(); break;
            case AttUpdate:   f.att_update(c.ti, c.to); break;
            case AttDebug:    *c.dbg_n = f.att_debug(c.dbg, c.dbg_max); break;
        }
'''),
(r'''        if (detail::call_guarded(&run, &c, timeout_s, &sig)) return true;
        static const char* names[] = {"rate_reset", "angle_reset", "rate_update", "angle_update"};
        faulted_ = true;  text_ = std::string(names[c.kind]) + ": " + plug::fault_text(sig, timeout_s);
''',
r'''        if (detail::call_guarded(&run, &c, timeout_s, &sig)) return true;
        static const char* names[] = {"rate_reset", "angle_reset", "rate_update", "angle_update", "att_reset", "att_update", "att_debug"};
        faulted_ = true;  text_ = std::string(names[c.kind]) + ": " + plug::fault_text(sig, timeout_s);
'''),
(r'''    }
    Fns fns_;  bool faulted_ = false;  std::string text_;
''',
r'''    }
    static void t_att_reset() { Sandbox& s = instance();  s.guarded(Call{&s, AttReset}); }
    static void t_att_update(const UserAttIn* in, UserAttOut* out) {
        Sandbox& s = instance();
        Call c{&s, AttUpdate};  c.ti = in;  c.to = out;
        if (!s.guarded(c)) out->q[0] = out->q[1] = out->q[2] = out->q[3] = std::numeric_limits<double>::quiet_NaN();
    }
    Fns fns_;  bool faulted_ = false;  std::string text_;
'''),
]),
('libs/user_code.h', [
(r'''    Editor(std::string repo_dir, std::string user_dir) : repo_(std::move(repo_dir)), dir_(std::move(user_dir)) {
        blocks.resize(2);
        blocks[0].name = "Rate loop";   blocks[0].file = "rate_loop.cpp";   blocks[0].update_fn = "rate_update";
''',
r'''    Editor(std::string repo_dir, std::string user_dir) : repo_(std::move(repo_dir)), dir_(std::move(user_dir)) {
        blocks.resize(3);
        blocks[0].name = "Rate loop";   blocks[0].file = "rate_loop.cpp";   blocks[0].update_fn = "rate_update";
'''),
(r'''        blocks[1].name = "Angle loop";  blocks[1].file = "angle_loop.cpp";  blocks[1].update_fn = "angle_update";
    }
''',
r'''        blocks[1].name = "Angle loop";  blocks[1].file = "angle_loop.cpp";  blocks[1].update_fn = "angle_update";
        blocks[2].name = "Attitude filter";  blocks[2].file = "attitude_filter.cpp";  blocks[2].update_fn = "att_update";
    }
'''),
(r'''    }
    std::vector<Block> blocks;                  // 0 = rate loop, 1 = angle loop

''',
r'''    }
    std::vector<Block> blocks;                  // 0 = rate loop, 1 = angle loop, 2 = attitude filter (Kalman)

'''),
(r'''        plug::Sandbox::Fns f;
        const Block& r = blocks[0];  const Block& a = blocks[1];
        if (r.on && r.lib) { f.rate_update = r.lib->sym<UserRateUpdateFn>("rate_update");  f.rate_reset = r.lib->sym<UserResetFn>("rate_reset"); }
''',
r'''        plug::Sandbox::Fns f;
        const Block& r = blocks[0];  const Block& a = blocks[1];  const Block& k = blocks[2];
        if (r.on && r.lib) { f.rate_update = r.lib->sym<UserRateUpdateFn>("rate_update");  f.rate_reset = r.lib->sym<UserResetFn>("rate_reset"); }
'''),
(r'''        if (a.on && a.lib) { f.angle_update = a.lib->sym<UserAngleUpdateFn>("angle_update");  f.angle_reset = a.lib->sym<UserResetFn>("angle_reset"); }
        plug::Sandbox::instance().set(f);
''',
r'''        if (a.on && a.lib) { f.angle_update = a.lib->sym<UserAngleUpdateFn>("angle_update");  f.angle_reset = a.lib->sym<UserResetFn>("angle_reset"); }
        if (k.on && k.lib) { f.att_update = k.lib->sym<UserAttUpdateFn>("att_update");  f.att_reset = k.lib->sym<UserResetFn>("att_reset");  f.att_debug = k.lib->sym<UserDebugFn>("att_debug"); }
        plug::Sandbox::instance().set(f);
'''),
(r'''        H h;  h.rate_reset = s.rate_reset();  h.rate_update = s.rate_update();  h.angle_reset = s.angle_reset();  h.angle_update = s.angle_update();
        return h;
''',
r'''        H h;  h.rate_reset = s.rate_reset();  h.rate_update = s.rate_update();  h.angle_reset = s.angle_reset();  h.angle_update = s.angle_update();
        h.att_reset = s.att_reset();  h.att_update = s.att_update();
        return h;
'''),
]),
('vehicle/quad/flight.h', [
(r'''        UserAngleUpdateFn angle_update = nullptr;
    };
''',
r'''        UserAngleUpdateFn angle_update = nullptr;
        UserResetFn       att_reset = nullptr;                       // the attitude filter (piece 64f)
        UserAttUpdateFn   att_update = nullptr;
    };
'''),
(r'''    bool user_angle_active() const { return hooks_.angle_update && !user_fault_; }
    static constexpr double kUserMaxRate = 50.0;                        // rad/s: a wanted turning rate above this is nonsense (the built-in limit is 3.5)
''',
r'''    bool user_angle_active() const { return hooks_.angle_update && !user_fault_; }
    bool user_att_active() const { return att_ok_; }                    // the attitude the whole flight code uses this step comes from typed code
    // The attitude the flight code really uses: your filter's if one is on and working, else the built-in estimator's (which always runs, as the fallback).
    Quat attitude() const { return att_ok_ ? q_user_ : est_.attitude(); }
    static constexpr double kUserMaxQuatErr = 0.1;                      // a quaternion whose length is further than this from 1 is nonsense
    static constexpr double kUserMaxRate = 50.0;                        // rad/s: a wanted turning rate above this is nonsense (the built-in limit is 3.5)
'''),
(r'''    long               user_serial_ = 0;
    void user_reset() { if (user_fault_) return;  if (hooks_.rate_reset) hooks_.rate_reset();  if (hooks_.angle_reset) hooks_.angle_reset(); }
    Vec3 angle_step(Quat q_est, Quat q_target, double dt);   // the angle loop: typed code if it is on, else the built-in one
''',
r'''    long               user_serial_ = 0;
    Quat q_user_;  bool att_ok_ = false;  uint64_t att_us_ = 0;  Vec3 tilt_fix_;       // tilt_fix_: the GPS tilt fix of the step before, handed to the typed filter
    void att_step(const ImuSample& imu);                     // the attitude filter: typed code if it is on, else nothing (the built-in estimator is used)
    void user_reset() { att_us_ = 0;  att_ok_ = false;  if (user_fault_) return;  if (hooks_.rate_reset) hooks_.rate_reset();  if (hooks_.angle_reset) hooks_.angle_reset();  if (hooks_.att_reset) hooks_.att_reset(); }
    Vec3 angle_step(Quat q_est, Quat q_target, double dt);   // the angle loop: typed code if it is on, else the built-in one
'''),
]),
('vehicle/quad/flight.cpp', [
(r'''    }
    // GPS: position and speed, and a check of the tilt against them (the accelerometer alone cannot see a slow lean)
''',
r'''    }
    att_step(imu);                                    // typed attitude filter, if there is one (piece 64f)
    // GPS: position and speed, and a check of the tilt against them (the accelerometer alone cannot see a slow lean)
'''),
(r'''    nav_.correct(hal.read_gps());
    const Vec3 tilt_fix = nav_.predict(imu, est_.attitude());
    est_.rotate_world(tilt_fix, p_.nav.gyro_learn);
''',
r'''    nav_.correct(hal.read_gps());
    const Vec3 tilt_fix = nav_.predict(imu, attitude());
    est_.rotate_world(tilt_fix, p_.nav.gyro_learn);
'''),
(r'''    est_.rotate_world(tilt_fix, p_.nav.gyro_learn);
    hgt_.predict(imu, est_.attitude());               // how high are we and how fast are we going up
    hgt_.correct(hal.read_baro());
''',
r'''    est_.rotate_world(tilt_fix, p_.nav.gyro_learn);
    tilt_fix_ = tilt_fix;
    hgt_.predict(imu, attitude());               // how high are we and how fast are we going up
    hgt_.correct(hal.read_baro());
'''),
(r'''            if (est_.ready()) {
                const Euler e = to_euler(est_.attitude());
                throttle /= std::max(0.5, std::cos(e.roll) * std::cos(e.pitch));
''',
r'''            if (est_.ready()) {
                const Euler e = to_euler(attitude());
                throttle /= std::max(0.5, std::cos(e.roll) * std::cos(e.pitch));
'''),
(r'''            pos_ctrl_.update(nav_.north_m(), nav_.east_m(), nav_.vel_n(), nav_.vel_e(), pos_n_, pos_e_, dt, an, ae);
            const double yaw = to_euler(est_.attitude()).yaw;
            const double fwd = an * std::cos(yaw) + ae * std::sin(yaw);       // the push, split into nose-forward and to-the-right
''',
r'''            pos_ctrl_.update(nav_.north_m(), nav_.east_m(), nav_.vel_n(), nav_.vel_e(), pos_n_, pos_e_, dt, an, ae);
            const double yaw = to_euler(attitude()).yaw;
            const double fwd = an * std::cos(yaw) + ae * std::sin(yaw);       // the push, split into nose-forward and to-the-right
'''),
(r'''        if (attitude_mode_)                           // told an angle: the attitude loop decides
            want_rate = est_.ready() ? angle_step(est_.attitude(), q_target_, dt) : Vec3{};

''',
r'''        if (attitude_mode_)                           // told an angle: the attitude loop decides
            want_rate = est_.ready() ? angle_step(attitude(), q_target_, dt) : Vec3{};

'''),
(r'''    return rate_.update(target, gyro, dt);
}
''',
r'''    return rate_.update(target, gyro, dt);
}

void Flight::att_step(const ImuSample& imu) {
    att_ok_ = false;
    if (!imu.valid || !hooks_.att_update || user_fault_ || !est_.ready()) return;
    const double dt = (att_us_ && imu.t_us > att_us_) ? (double)(imu.t_us - att_us_) * 1e-6 : 0.0;     // 0 on the first call: the filter starts itself
    att_us_ = imu.t_us;
    const Euler e = to_euler(attitude());                    // the tilt for turning the compass reading into a heading: the latest we have
    UserAttIn in{{imu.gyro.x, imu.gyro.y, imu.gyro.z}, {imu.accel.x, imu.accel.y, imu.accel.z}, 0.0, 0.0, {tilt_fix_.x, tilt_fix_.y, tilt_fix_.z}, dt};
    if (mag_.ready()) { in.heading = mag_.heading_rad(e.roll, e.pitch);  in.heading_valid = 1.0; }
    UserAttOut out{{1, 0, 0, 0}};
    hooks_.att_update(&in, &out);
    const double n2 = out.q[0] * out.q[0] + out.q[1] * out.q[1] + out.q[2] * out.q[2] + out.q[3] * out.q[3];
    if (std::fabs(n2 - 1.0) <= kUserMaxQuatErr) {            // written so that NaN fails too
        q_user_ = normalized(Quat{out.q[0], out.q[1], out.q[2], out.q[3]});
        att_ok_ = true;
        return;
    }
    user_fault_ = "attitude filter: your code returned a quaternion that is not finite or whose length is not close to 1; the built-in loops and estimator took over";
    rate_.reset();
}
'''),
(r'''    if (p_.arm_check < 0.5) return ArmCheck::Ok;                      // bench work: only the sensors above are required
    const Euler e = to_euler(est_.attitude());
    if (std::fabs(e.roll) > 0.35 || std::fabs(e.pitch) > 0.35) return ArmCheck::NotLevel;
''',
r'''    if (p_.arm_check < 0.5) return ArmCheck::Ok;                      // bench work: only the sensors above are required
    const Euler e = to_euler(attitude());
    if (std::fabs(e.roll) > 0.35 || std::fabs(e.pitch) > 0.35) return ArmCheck::NotLevel;
'''),
]),
]
for f, pairs in P:
    t = open(f).read()
    if 'att_update' in t: print('already done:', f); continue
    for o, n in pairs:
        if t.count(o) != 1: print('NOT FOUND (file differs from what I expected):', f, repr(o[:60])); sys.exit(1)
    for o, n in pairs: t = t.replace(o, n)
    shutil.copy(f, f + '.bak_attf02'); open(f, 'w').write(t); print('patched', f)
