// guard.h: run typed code so that a crash or an endless loop in it cannot take the program down (piece 64c). PC side only.
// A bad memory access, an integer divided by zero, an illegal instruction or too much computing time is caught,
// the call is abandoned, and the fault is written down in words. Limits you should know about:
//  - It works for ONE thread (the one that runs the flight code), which is how the viewer runs it.
//  - A crash in the middle of malloc or another system call cannot be undone. Typed code should not allocate memory
//    (the board has none to give), and then this is safe in practice. A separate process would be safer still.
#pragma once
#include <csetjmp>
#include <algorithm>
#include <csignal>
#include <cstdio>
#include <limits>
#include <string>
#include <sys/time.h>
#include "user_api.h"

namespace plug {

namespace detail {
struct Tls { sigjmp_buf env;  volatile sig_atomic_t armed = 0, sig = 0;  bool installed = false; };
inline Tls& tls() { static thread_local Tls t;  return t; }

inline void on_signal(int sig) {
    Tls& t = tls();
    if (!t.armed) {
        if (sig == SIGVTALRM) return;                       // a timer that fired just after its call finished: nothing to do
        std::signal(sig, SIG_DFL);                          // not typed code: let it crash the normal way, visibly
        return;                                             // the faulting instruction runs again and now ends the program
    }
    t.sig = sig;
    siglongjmp(t.env, 1);
}

inline void install_once() {
    Tls& t = tls();
    if (t.installed) return;
    static thread_local char altstack[1 << 16];             // so that even a runaway recursion (stack full) can be caught
    stack_t ss{};  ss.ss_sp = altstack;  ss.ss_size = sizeof altstack;  sigaltstack(&ss, nullptr);
    struct sigaction sa{};  sa.sa_handler = on_signal;  sigemptyset(&sa.sa_mask);  sa.sa_flags = SA_ONSTACK;
    for (int s : {SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGVTALRM}) sigaction(s, &sa, nullptr);
    t.installed = true;
}

inline void set_timer(double seconds) {                     // counts computing time of the program, not waiting time
    itimerval it{};  it.it_value.tv_sec = (time_t)seconds;  it.it_value.tv_usec = (suseconds_t)((seconds - (double)(time_t)seconds) * 1e6);
    setitimer(ITIMER_VIRTUAL, &it, nullptr);
}

// Runs fn(ctx). true = it came back. false = it was stopped; *sig says by which signal.
inline bool call_guarded(void (*fn)(void*), void* ctx, double seconds, int* sig) {
    install_once();
    Tls& t = tls();
    *sig = 0;
    if (sigsetjmp(t.env, 1) == 0) {
        t.armed = 1;  set_timer(seconds);
        fn(ctx);
        set_timer(0);  t.armed = 0;
        return true;
    }
    set_timer(0);  t.armed = 0;
    *sig = (int)t.sig;
    return false;
}
}  // namespace detail

inline std::string fault_text(int sig, double seconds) {
    switch (sig) {
        case SIGSEGV: return "bad memory access (segmentation fault: a null or wrong pointer, an index out of range, or a runaway recursion)";
        case SIGBUS:  return "bad memory access (bus error)";
        case SIGFPE:  return "arithmetic fault (for example an integer divided by zero)";
        case SIGILL:  return "illegal instruction";
        case SIGVTALRM: { char b[120];  std::snprintf(b, sizeof b, "took more than %.0f ms of computing time in one call (an endless loop?)", seconds * 1000);  return b; }
        default:      return "stopped by signal " + std::to_string(sig);
    }
}

// One per program. Holds the real functions from the compiled file and hands out stand-ins that run them under the guard.
// If a real function is stopped, the stand-in fills its output with NaN, so the flight code's own check switches back to
// the built-in loops on that very step, and faulted() / fault_text() say what happened.
class Sandbox {
public:
    struct Fns { UserResetFn rate_reset = nullptr, angle_reset = nullptr;  UserRateUpdateFn rate_update = nullptr;  UserAngleUpdateFn angle_update = nullptr;
                 UserResetFn att_reset = nullptr;  UserAttUpdateFn att_update = nullptr;  UserDebugFn att_debug = nullptr; };
    static Sandbox& instance() { static Sandbox s;  return s; }
    void set(const Fns& f) { fns_ = f;  faulted_ = false;  text_.clear(); }
    UserResetFn       rate_reset() const   { return fns_.rate_reset ? &t_rate_reset : nullptr; }
    UserResetFn       angle_reset() const  { return fns_.angle_reset ? &t_angle_reset : nullptr; }
    UserRateUpdateFn  rate_update() const  { return fns_.rate_update ? &t_rate_update : nullptr; }
    UserAngleUpdateFn angle_update() const { return fns_.angle_update ? &t_angle_update : nullptr; }
    UserResetFn       att_reset() const    { return fns_.att_reset ? &t_att_reset : nullptr; }
    UserAttUpdateFn   att_update() const   { return fns_.att_update ? &t_att_update : nullptr; }
    // Asks the typed code for the numbers it wants to show (att_debug). Under the same guard; 0 numbers if there is none or it is switched off.
    int debug_numbers(double* out, int max) { if (!fns_.att_debug || faulted_) return 0;  int n = 0;  Call c{this, AttDebug};  c.dbg = out;  c.dbg_max = max;  c.dbg_n = &n;  return guarded(c) ? std::max(0, std::min(n, max)) : 0; }
    bool faulted() const { return faulted_; }
    const std::string& fault_text() const { return text_; }
    double timeout_s = 0.05;                                 // computing time allowed for one call
private:
    enum Kind { RateReset, AngleReset, RateUpdate, AngleUpdate, AttReset, AttUpdate, AttDebug };
    struct Call { Sandbox* self;  Kind kind;  const UserRateIn* ri = nullptr;  UserRateOut* ro = nullptr;  const UserAngleIn* ai = nullptr;  UserAngleOut* ao = nullptr;
                  const UserAttIn* ti = nullptr;  UserAttOut* to = nullptr;  double* dbg = nullptr;  int dbg_max = 0;  int* dbg_n = nullptr; };
    static void run(void* p) {
        Call& c = *static_cast<Call*>(p);  const Fns& f = c.self->fns_;
        switch (c.kind) {
            case RateReset:   f.rate_reset(); break;
            case AngleReset:  f.angle_reset(); break;
            case RateUpdate:  f.rate_update(c.ri, c.ro); break;
            case AngleUpdate: f.angle_update(c.ai, c.ao); break;
            case AttReset:    f.att_reset(); break;
            case AttUpdate:   f.att_update(c.ti, c.to); break;
            case AttDebug:    *c.dbg_n = f.att_debug(c.dbg, c.dbg_max); break;
        }
    }
    bool guarded(Call c) {
        if (faulted_) return false;
        int sig = 0;
        if (detail::call_guarded(&run, &c, timeout_s, &sig)) return true;
        static const char* names[] = {"rate_reset", "angle_reset", "rate_update", "angle_update", "att_reset", "att_update", "att_debug"};
        faulted_ = true;  text_ = std::string(names[c.kind]) + ": " + plug::fault_text(sig, timeout_s);
        return false;
    }
    static void t_rate_reset()  { Sandbox& s = instance();  s.guarded({&s, RateReset, nullptr, nullptr, nullptr, nullptr}); }
    static void t_angle_reset() { Sandbox& s = instance();  s.guarded({&s, AngleReset, nullptr, nullptr, nullptr, nullptr}); }
    static void t_rate_update(const UserRateIn* in, UserRateOut* out) {
        Sandbox& s = instance();
        if (!s.guarded({&s, RateUpdate, in, out, nullptr, nullptr})) out->push[0] = out->push[1] = out->push[2] = std::numeric_limits<double>::quiet_NaN();
    }
    static void t_angle_update(const UserAngleIn* in, UserAngleOut* out) {
        Sandbox& s = instance();
        if (!s.guarded({&s, AngleUpdate, nullptr, nullptr, in, out})) out->rate[0] = out->rate[1] = out->rate[2] = std::numeric_limits<double>::quiet_NaN();
    }
    static void t_att_reset() { Sandbox& s = instance();  s.guarded(Call{&s, AttReset}); }
    static void t_att_update(const UserAttIn* in, UserAttOut* out) {
        Sandbox& s = instance();
        Call c{&s, AttUpdate};  c.ti = in;  c.to = out;
        if (!s.guarded(c)) out->q[0] = out->q[1] = out->q[2] = out->q[3] = std::numeric_limits<double>::quiet_NaN();
    }
    Fns fns_;  bool faulted_ = false;  std::string text_;
};

}  // namespace plug
