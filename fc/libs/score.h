// score.h: grade a pair of loops on three fixed tests (piece 64e). PC side only. Nothing here draws anything.
//  STEP  - ask for 10 degrees of roll for 1.5 s: rise time, overshoot, settling time, error at the end.
//  KICK  - a hard tap of 2 rad/s of roll spin while hovering: the biggest tilt, and how long until it is back within 1 degree.
//  NOISE - hover for 5 s with the noisy IMU of your config files: tilt wobble (RMS) and how much the motor commands twitch.
// The same three tests are run for the built-in loops and for your typed code, so the numbers can be put side by side.
// The pass limits (struct Limits) are my own rules of thumb, not a standard: change them if you disagree.
#pragma once
#include <cmath>
#include <functional>
#include <string>
#include <vector>
#include "flight.h"
#include "guard.h"
#include "hal_sim.h"
#include "run_setup.h"
#include "step_metrics.h"

namespace score {

struct Series { std::vector<float> t, want, real; };       // degrees, one point every 4th control step

struct One {                                               // one controller on all three tests
    StepMetrics step;  Series step_tr;
    double kick_peak_deg = 0, kick_back_s = -1;  Series kick_tr;     // kick_back_s: -1 = not back within 1 degree by the end
    double noise_rms_deg = 0, noise_jitter = 0;
    bool finite = true;
    std::string fault[3];                                  // why typed code was switched off in STEP, KICK, NOISE ("" = it was not)
    bool any_fault() const { return !fault[0].empty() || !fault[1].empty() || !fault[2].empty(); }
};

struct Limits {
    double overshoot_pct = 15, settle_s = 1.0, final_err_deg = 0.5;      // STEP
    double kick_peak_deg = 15, kick_back_s = 1.0;                        // KICK
    double noise_rms_deg = 2.0, jitter_times = 2.0, jitter_floor = 0.001; // NOISE: jitter may be this many times the built-in's, plus the floor
};

struct Verdict { bool step = false, kick = false, noise = false;  bool all() const { return step && kick && noise; } };

class RecHal : public HalSim {                             // a HalSim that remembers the last motor command
public:
    using HalSim::HalSim;
    void write_motors(const MotorCommand& m) override { last = m;  HalSim::write_motors(m); }
    MotorCommand last;
};

namespace detail {
struct Ctx { double t; Flight& f;  RecHal& hal; };
// Flies `seconds` of hover at 10 m. before() sets the commands (and may kick the drone), after() records.
inline void fly(const QuadParams& qp, const RunSetup& rs, const Params& fp, const Flight::UserHooks* h, double seconds,
                const std::function<void(Ctx&)>& before, const std::function<void(Ctx&)>& after, std::string* fault, bool* finite) {
    RecHal hal(qp, rs);  hal.sim().s.pos = {0, 0, -10};  hal.sim().set_motor_speed_to(fp.hover_throttle);
    Flight f(fp);  if (h) f.set_user_hooks(*h);
    const double dt = (double)hal.period_us() * 1e-6;
    const int n = (int)std::lround(seconds / dt);
    for (int k = 0; k < n; ++k) {
        Ctx c{k * dt, f, hal};
        before(c);
        hal.tick();  f.step(hal);
        after(c);
        const auto& s = hal.sim().s;
        if (!std::isfinite(s.pos.x + s.pos.y + s.pos.z + s.q.w + s.q.x + s.q.y + s.q.z)) { *finite = false;  break; }
    }
    const plug::Sandbox& sb = plug::Sandbox::instance();
    if (h && sb.faulted()) *fault = sb.fault_text();
    else if (f.user_fault()) *fault = f.user_fault();
}
}  // namespace detail

// hooks = nullptr: the built-in loops. `prepare` runs before each of the three flights (the page uses it to clear an old fault).
inline One evaluate(const QuadParams& qp, const RunSetup& rs_clean, const RunSetup& rs_noisy, const Params& fp, const Flight::UserHooks* hooks,
                    const std::function<void()>& prepare = nullptr) {
    One r;
    const double R2D = 180.0 / 3.14159265358979, T0 = 1.0, HOLD = 1.5, DEG = 10.0, KICK_RATE = 2.0;
    {   // STEP
        if (prepare) prepare();
        std::vector<double> ts, ys;  int tick = 0;
        detail::fly(qp, rs_clean, fp, hooks, 4.0, [&](detail::Ctx& c) {
            const bool on = c.t >= T0 && c.t < T0 + HOLD;
            c.f.set_attitude_target(fp.hover_throttle, on ? DEG / R2D : 0.0, 0, 0);
        }, [&](detail::Ctx& c) {
            const double roll = to_euler(c.hal.sim().s.q).roll * R2D, want = (c.t >= T0 && c.t < T0 + HOLD) ? DEG : 0.0;
            if (c.t >= T0 && c.t <= T0 + HOLD) { ts.push_back(c.t - T0);  ys.push_back(roll); }
            if ((++tick & 3) == 0) { r.step_tr.t.push_back((float)c.t);  r.step_tr.want.push_back((float)want);  r.step_tr.real.push_back((float)roll); }
        }, &r.fault[0], &r.finite);
        r.step = step_metrics(ts, ys, DEG);
    }
    {   // KICK
        if (prepare) prepare();
        bool kicked = false;  double last_out = -1;  int tick = 0;
        detail::fly(qp, rs_clean, fp, hooks, 4.0, [&](detail::Ctx& c) {
            c.f.set_attitude_target(fp.hover_throttle, 0, 0, 0);
            if (!kicked && c.t >= T0) { c.hal.sim().s.omega.x += KICK_RATE;  kicked = true; }
        }, [&](detail::Ctx& c) {
            const double roll = to_euler(c.hal.sim().s.q).roll * R2D;
            if (c.t >= T0) { r.kick_peak_deg = std::fmax(r.kick_peak_deg, std::fabs(roll));  if (std::fabs(roll) > 1.0) last_out = c.t; }
            if ((++tick & 3) == 0) { r.kick_tr.t.push_back((float)c.t);  r.kick_tr.want.push_back(0);  r.kick_tr.real.push_back((float)roll); }
        }, &r.fault[1], &r.finite);
        const double end = r.kick_tr.t.empty() ? 0 : r.kick_tr.t.back();
        r.kick_back_s = (last_out >= 0 && last_out > end - 0.05) ? -1.0 : (last_out < 0 ? 0.0 : last_out - T0);
    }
    {   // NOISE
        if (prepare) prepare();
        double sq = 0, jit = 0;  long cnt = 0;  std::array<double, 4> prev{};
        detail::fly(qp, rs_noisy, fp, hooks, 5.0, [&](detail::Ctx& c) { c.f.set_attitude_target(fp.hover_throttle, 0, 0, 0); }, [&](detail::Ctx& c) {
            if (c.t < 1.0) { prev = c.hal.last.u;  return; }
            const Euler e = to_euler(c.hal.sim().s.q);
            sq += (e.roll * e.roll + e.pitch * e.pitch) * R2D * R2D * 0.5;
            double d = 0;  for (int i = 0; i < 4; ++i) d += std::fabs(c.hal.last.u[(size_t)i] - prev[(size_t)i]);
            jit += d / 4;  prev = c.hal.last.u;  ++cnt;
        }, &r.fault[2], &r.finite);
        if (cnt > 0) { r.noise_rms_deg = std::sqrt(sq / (double)cnt);  r.noise_jitter = jit / (double)cnt; }
    }
    return r;
}

// `ref` = the built-in loops' result (for the jitter rule). A fault in a test is a fail, whatever the numbers say.
inline Verdict judge(const One& x, const One& ref, const Limits& L = Limits{}) {
    Verdict v;
    v.step = x.finite && x.fault[0].empty() && x.step.ok && x.step.rise_s >= 0 && x.step.overshoot_pct <= L.overshoot_pct
             && x.step.settle_s >= 0 && x.step.settle_s <= L.settle_s && std::fabs(x.step.final_err) <= L.final_err_deg;
    v.kick = x.finite && x.fault[1].empty() && x.kick_peak_deg <= L.kick_peak_deg && x.kick_back_s >= 0 && x.kick_back_s <= L.kick_back_s;
    v.noise = x.finite && x.fault[2].empty() && x.noise_rms_deg <= L.noise_rms_deg && x.noise_jitter <= L.jitter_times * ref.noise_jitter + L.jitter_floor;
    return v;
}

}  // namespace score
