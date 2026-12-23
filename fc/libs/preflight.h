// preflight.h: the "before you fly" checklist and the plain-words meaning of the failsafe numbers (piece M7). Pure logic: no window, no link.
// The ground station fills in what the drone reported; this turns it into green / amber / red lines.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace preflight {

enum class Level { Ok, Warn, Bad };
struct Line { std::string what;  Level level = Level::Ok;  std::string text; };

struct Input {
    bool seen = false, link_ok = false, gps_ok = false, baro_ok = false, prearm_ok = false, armed = false, have_home = false;
    float volts = 0;  int remaining_pct = -1;                 // -1: the drone does not report a battery
    std::string reason;                                       // the drone's own words for why it is not ready ("" if it said nothing)
};

inline std::vector<Line> checklist(const Input& in, double batt_low_pct, double batt_crit_pct) {
    std::vector<Line> v;
    auto add = [&](const char* what, Level l, std::string t) { v.push_back({what, l, std::move(t)}); };
    if (!in.seen) add("Link", Level::Bad, "no heartbeat yet: is the drone (or the simulator) running?");
    else if (!in.link_ok) add("Link", Level::Bad, "the link is lost (no heartbeat for 3 s)");
    else add("Link", Level::Ok, "heartbeats arriving");
    add("GPS", in.gps_ok ? Level::Ok : Level::Warn, in.gps_ok ? "good fix: position modes and missions work" : "no fix yet: you can still fly by height and attitude, but not by position");
    add("Barometer", in.baro_ok ? Level::Ok : Level::Bad, in.baro_ok ? "height estimate ready" : "not ready: the drone cannot hold a height yet");
    add("Home point", in.have_home ? Level::Ok : Level::Warn, in.have_home ? "known: return-home and the map origin work" : "not known yet: wait for the GPS");
    if (in.remaining_pct < 0) add("Battery", Level::Warn, "the drone does not report a battery: the low and critical failsafes cannot act");
    else {
        char b[96];  std::snprintf(b, sizeof b, "%d %% left, %.1f V", in.remaining_pct, (double)in.volts);
        if (batt_crit_pct > 0 && in.remaining_pct < batt_crit_pct) add("Battery", Level::Bad, std::string(b) + ": below the critical level, it would land at once");
        else if (batt_low_pct > 0 && in.remaining_pct < batt_low_pct) add("Battery", Level::Warn, std::string(b) + ": below the low level, charge it");
        else add("Battery", Level::Ok, b);
    }
    if (in.armed) add("Arming", Level::Warn, "already armed: the motors can spin");
    else if (in.prearm_ok) add("Arming", Level::Ok, "the drone says it is ready to arm");
    else add("Arming", Level::Bad, in.reason.empty() ? "the drone says it is not ready to arm" : "not ready: " + in.reason);
    return v;
}

inline bool ready(const std::vector<Line>& v) { for (const Line& l : v) if (l.level == Level::Bad) return false;  return true; }
inline int count(const std::vector<Line>& v, Level l) { int n = 0;  for (const Line& x : v) if (x.level == l) ++n;  return n; }

// What a failsafe number means, in words. The behaviour is the flight code's (vehicle/quad/flight.cpp); 0 switches each one off.
inline std::string failsafe_words(const std::string& name, double v) {
    char b[200];
    if (name == "GPS_FS_S") {
        if (v <= 0) return "OFF: if the GPS is lost in a position mode or a mission, the drone keeps trying and never lands by itself.";
        std::snprintf(b, sizeof b, "If it is flying by GPS (position mode or mission) and the GPS is lost for more than %g s, it lands where it is.", v);  return b;
    }
    if (name == "LINK_FS_S") {
        if (v <= 0) return "OFF: if the ground station goes silent, the drone carries on with the last command.";
        std::snprintf(b, sizeof b, "If it is flying and hears nothing from the ground station for %g s, it flies back to the launch point and lands (or lands at once if it has no GPS).", v);  return b;
    }
    if (name == "BATT_CRIT_PCT") {
        if (v <= 0) return "OFF: an empty battery does not make the drone land.";
        std::snprintf(b, sizeof b, "If it is flying (above 1 m) and the battery falls below %g %%, it lands immediately.", v);  return b;
    }
    if (name == "BATT_LOW_PCT") {
        if (v <= 0) return "OFF: no low-battery warning.";
        std::snprintf(b, sizeof b, "Below %g %% the link sends a warning message. Nothing else happens (the critical level does the landing).", v);  return b;
    }
    if (name == "FENCE_RADIUS") {
        if (v <= 0) return "OFF: no limit on how far it may fly from the launch point.";
        std::snprintf(b, sizeof b, "If it flies farther than %g m from the launch point it stops and holds its position. Missions and go-to commands outside the circle are refused.", v);  return b;
    }
    if (name == "FENCE_ALT") {
        if (v <= 0) return "OFF: no height limit.";
        std::snprintf(b, sizeof b, "If it climbs above %g m it comes back down to just below that. Take-offs and mission points higher than that are refused.", v);  return b;
    }
    return "";
}

// "Sit still" test: the drone stands disarmed on the ground for a few seconds while the page watches the angles it reports.
// A good estimate stays level and does not wander. (The numbers it shows are what the drone's own filter says, not a separate sensor.)
class StillTest {
public:
    void start(double now_s, double length_s = 10.0) { t0_ = now_s;  len_ = length_s;  n_ = 0;  active_ = true;  done_ = false;  rmin_ = pmin_ = 1e9;  rmax_ = pmax_ = -1e9;  gmax_ = 0; }
    void add(double now_s, double roll_deg, double pitch_deg, double rate_dps) {
        if (!active_) return;
        ++n_;  rmin_ = std::min(rmin_, roll_deg);  rmax_ = std::max(rmax_, roll_deg);  pmin_ = std::min(pmin_, pitch_deg);  pmax_ = std::max(pmax_, pitch_deg);
        gmax_ = std::max(gmax_, std::fabs(rate_dps));  roll_ = roll_deg;  pitch_ = pitch_deg;
        if (now_s - t0_ >= len_) { active_ = false;  done_ = true; }
    }
    void abort() { active_ = false;  done_ = false; }
    bool active() const { return active_; }
    bool done() const { return done_; }
    double progress(double now_s) const { return !active_ ? (done_ ? 1.0 : 0.0) : std::min(1.0, std::max(0.0, (now_s - t0_) / len_)); }
    double roll_wander() const { return n_ ? rmax_ - rmin_ : 0; }          // degrees between the highest and lowest roll seen
    double pitch_wander() const { return n_ ? pmax_ - pmin_ : 0; }
    double max_rate() const { return gmax_; }                              // degrees per second
    double roll_now() const { return roll_; }  double pitch_now() const { return pitch_; }
    // pass: it moved less than 1 degree in either angle, and no turning faster than 3 degrees per second
    bool passed() const { return done_ && n_ >= 5 && roll_wander() < 1.0 && pitch_wander() < 1.0 && gmax_ < 3.0; }
    std::string verdict() const {
        if (!done_) return active_ ? "measuring: do not touch the drone" : "not run yet";
        if (n_ < 5) return "too few readings arrived: is the link running?";
        char b[200];
        std::snprintf(b, sizeof b, "roll moved %.2f deg, pitch moved %.2f deg, fastest turn %.2f deg/s: %s", roll_wander(), pitch_wander(), gmax_, passed() ? "STEADY" : "NOT steady (limit 1 deg and 3 deg/s)");
        return b;
    }
private:
    double t0_ = 0, len_ = 10, rmin_ = 0, rmax_ = 0, pmin_ = 0, pmax_ = 0, gmax_ = 0, roll_ = 0, pitch_ = 0;  long n_ = 0;  bool active_ = false, done_ = false;
};

}  // namespace preflight
