#!/usr/bin/env python3
# hooks01.py: piece 64b, lets the flight code call functions that came from code typed on the page, and checks what they return.
# Patches vehicle/quad/flight.h, vehicle/quad/flight.cpp and CMakeLists.txt. Run from ~/drone_cube/fc:  python3 tools/hooks01.py
# All-or-nothing: every old text must be found exactly once before anything is written. Copies are kept as <file>.bak_hooks01.
# Safe to run twice. Needs piece 64a first.
import shutil, sys

H, C, M = "vehicle/quad/flight.h", "vehicle/quad/flight.cpp", "CMakeLists.txt"
CM_OLD = 'quad_test(test_plugin flight ${CMAKE_DL_LIBS})                  # typed code: needs g++ on the PC while the test runs\ntarget_compile_definitions(test_plugin PRIVATE REPO_DIR=\\"${CMAKE_SOURCE_DIR}\\")\n'
CM_NEW = CM_OLD + 'quad_test(test_user_hooks hal_sim flight ${CMAKE_DL_LIBS})\ntarget_compile_definitions(test_user_hooks PRIVATE REPO_DIR=\\"${CMAKE_SOURCE_DIR}\\")\n'

PUBLIC = '''    // ---- typed code (piece 64b) ----
    // The PC side may hand over functions it compiled from code typed on the page. They are plain function pointers: this
    // file never loads anything itself, so the same flight code still goes on the board. Each function is optional.
    // If one returns a number that is not finite, or far beyond anything sensible, ALL typed code is switched off, the
    // built-in loops take over from that step, and the reason is kept. Handing over other functions, or none at all, clears the fault.
    struct UserHooks {
        UserResetFn       rate_reset = nullptr, angle_reset = nullptr;
        UserRateUpdateFn  rate_update = nullptr;
        UserAngleUpdateFn angle_update = nullptr;
    };
    void set_user_hooks(const UserHooks& h) { hooks_ = h;  user_fault_ = nullptr;  ++user_serial_;  user_reset(); }
    const char* user_fault() const { return user_fault_; }              // nullptr = none; otherwise why typed code was switched off
    long user_serial() const { return user_serial_; }                   // counts up each time set_user_hooks is called
    bool user_rate_active() const { return hooks_.rate_update && !user_fault_; }
    bool user_angle_active() const { return hooks_.angle_update && !user_fault_; }
    static constexpr double kUserMaxRate = 50.0;                        // rad/s: a wanted turning rate above this is nonsense (the built-in limit is 3.5)
    static constexpr double kUserMaxPush = 2.0;                         // a roll, pitch or yaw push above this is nonsense (the built-in ones stay under 0.3)

'''
PRIVATE = '''    UserHooks          hooks_;
    const char*        user_fault_ = nullptr;
    long               user_serial_ = 0;
    void user_reset() { if (user_fault_) return;  if (hooks_.rate_reset) hooks_.rate_reset();  if (hooks_.angle_reset) hooks_.angle_reset(); }
    Vec3 angle_step(Quat q_est, Quat q_target, double dt);   // the angle loop: typed code if it is on, else the built-in one
    Vec3 rate_step(Vec3 target, Vec3 gyro, double dt);       // the rate loop: the same
'''
CPP = '''// ---- typed code (piece 64b) ----
static bool user_numbers_ok(const double* v, double limit) {
    for (int i = 0; i < 3; ++i) if (!(std::fabs(v[i]) <= limit)) return false;     // written so that NaN fails too
    return true;
}

Vec3 Flight::angle_step(Quat q_est, Quat q_target, double dt) {
    if (hooks_.angle_update && !user_fault_) {
        const Vec3 e = attitude_error(q_est, q_target);
        UserAngleIn in{{e.x, e.y, e.z}, dt};  UserAngleOut out{{0, 0, 0}};
        hooks_.angle_update(&in, &out);
        if (user_numbers_ok(out.rate, kUserMaxRate)) return Vec3{out.rate[0], out.rate[1], out.rate[2]};
        user_fault_ = "angle loop: your code returned a number that is not finite or is above 50 rad/s; the built-in loops took over";
        rate_.reset();
    }
    return att_.update(q_est, q_target);
}

Vec3 Flight::rate_step(Vec3 target, Vec3 gyro, double dt) {
    if (hooks_.rate_update && !user_fault_) {
        UserRateIn in{{target.x, target.y, target.z}, {gyro.x, gyro.y, gyro.z}, dt};  UserRateOut out{{0, 0, 0}};
        hooks_.rate_update(&in, &out);
        if (user_numbers_ok(out.push, kUserMaxPush)) return Vec3{out.push[0], out.push[1], out.push[2]};
        user_fault_ = "rate loop: your code returned a number that is not finite or is above 2.0; the built-in loops took over";
        rate_.reset();
    }
    return rate_.update(target, gyro, dt);
}

'''
edits = {
 H: [
  ('#include "rate.h"\n\nstruct Params {', '#include "rate.h"\n#include "user_api.h"\n\nstruct Params {', '#include "user_api.h"'),
  ('    void arm()    { armed_ = true;  height_.reset(p_.hover_throttle); }', '    void arm()    { armed_ = true;  height_.reset(p_.hover_throttle);  user_reset(); }', 'height_.reset(p_.hover_throttle);  user_reset(); }'),
  ('    void step(Hal& hal);                                   // run once per IMU sample\n', PUBLIC + '    void step(Hal& hal);                                   // run once per IMU sample\n', 'struct UserHooks {'),
  ('    bool               have_last_ = false, limited_ = false;\n};', '    bool               have_last_ = false, limited_ = false;\n' + PRIVATE + '};', 'Vec3 angle_step(Quat q_est'),
 ],
 C: [
  ('att_.update(est_.attitude(), q_target_) : Vec3{};', 'angle_step(est_.attitude(), q_target_, dt) : Vec3{};', 'angle_step(est_.attitude()'),
  ('Vec3 d = rate_.update(want_rate, imu.gyro, dt);', 'Vec3 d = rate_step(want_rate, imu.gyro, dt);', 'rate_step(want_rate'),
  ('        rate_.reset();  landed_still_s_ = 0;', '        rate_.reset();  user_reset();  landed_still_s_ = 0;', 'rate_.reset();  user_reset();'),
  ('// ---- missions (piece 41) ----\n', CPP + '// ---- missions (piece 41) ----\n', 'static bool user_numbers_ok'),
 ],
 M: [(CM_OLD, CM_NEW, 'test_user_hooks')],
}
texts, news = {}, {}
for path, ops in edits.items():
    try: texts[path] = open(path).read()
    except OSError:
        print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ?)");  sys.exit(1)
    t = texts[path]
    for old, new, marker in ops:
        if marker in t: continue
        if t.count(old) != 1:
            print(f"{path} : NOT changed. This text was found {t.count(old)} times, need 1:\n   {old.strip()[:80]}");  sys.exit(1)
        t = t.replace(old, new)
    news[path] = t
for path in edits:
    if news[path] == texts[path]: print(f"{path} : already done");  continue
    shutil.copy(path, path + ".bak_hooks01");  open(path, "w").write(news[path]);  print(f"{path} : patched")
print("hooks01: done")
