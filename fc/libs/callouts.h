// callouts.h: decide WHAT the ground station should say out loud, and when. Only words come out of here;
// gcs/voice.h turns them into sound. No window, no wire, so it can be tested.
#pragma once
#include <cmath>
#include <map>
#include <string>
#include <vector>

namespace callouts {

struct Text { long serial = 0;  int severity = 6;  std::string text; };      // a message the drone sent (severity: 0 worst .. 7)
struct In {
    bool seen = false, link_ok = false, armed = false;
    int  height_mode = 0;                       // 0 stick, 1 hold, 2 taking off, 3 landing, 4 landed
    float height_m = 0;  int battery_pct = -1;
    float low_pct = 20, crit_pct = 10;
};
struct Options { bool state = true, height = true, battery = true, messages = true;  float every_m = 10; };
struct Phrase { std::string text;  bool urgent = false; };

class Caller {
public:
    // now: seconds. texts: the drone's newest messages (only ones not seen before are used)
    std::vector<Phrase> update(double now, const In& in, const std::vector<Text>& texts, const Options& o) {
        std::vector<Phrase> out;
        auto say = [&](const std::string& s, bool urgent) {
            const auto it = said_.find(s);
            if (it != said_.end() && now - it->second < 5.0) return;            // the same words twice in 5 s: once is enough
            said_[s] = now;  out.push_back({s, urgent});
        };
        long newest = last_serial_;
        for (const Text& t : texts) {
            if (t.serial <= last_serial_) continue;
            newest = t.serial > newest ? t.serial : newest;
            if (!started_) continue;                                             // what was there before we began is old news
            std::string w = t.text;
            // the drone also writes its mode changes: a short take-off can end between two heartbeats, the message cannot be missed
            if (o.state && (w == "Mode: taking off" || w == "Mode: landing")) { say(w.substr(6), false);  continue; }
            if (!o.messages) continue;
            if (w.rfind("Mission: reached item ", 0) == 0) say("waypoint " + w.substr(22), false);
            else if (w.rfind("Battery low", 0) == 0) continue;                   // said below, from the battery itself
            else if (t.severity <= 2) say(clean(w), true);                       // critical: failsafes
            else if (t.severity <= 4 || w == "Load released" || w == "Ready to arm" || w == "Mission: finished" || w == "Home moved") say(clean(w), false);
        }
        last_serial_ = newest;
        if (!in.seen) return out;
        if (!started_) { started_ = true;  was_ok_ = in.link_ok;  was_armed_ = in.armed;  was_mode_ = in.height_mode;  band_ = band(in.height_m, o.every_m);  return out; }
        if (o.state && in.link_ok != was_ok_) say(in.link_ok ? "link restored" : "link lost", !in.link_ok);
        was_ok_ = in.link_ok;
        if (!in.link_ok) return out;                                             // everything else would be old numbers
        if (o.state && in.armed != was_armed_) say(in.armed ? "armed" : "disarmed", false);
        if (o.state && in.height_mode != was_mode_) {
            if (in.height_mode == 2) say("taking off", false);
            else if (in.height_mode == 3) say("landing", false);
            else if (in.height_mode == 4) say("landed", false);
        }
        was_armed_ = in.armed;  was_mode_ = in.height_mode;
        const int b = band(in.height_m, o.every_m);
        if (b != band_) {
            // one metre past the line before it counts, so a drone sitting ON a line does not keep talking
            const float line = (float)(b > band_ ? b : band_) * o.every_m;
            if (std::fabs(in.height_m - line) >= 1.0f) {
                if (o.height && in.armed && b > 0) say("height " + std::to_string((int)std::lround(line)) + " metres", false);
                band_ = b;
            }
        }
        if (in.battery_pct >= 0) {
            const int level = in.battery_pct < in.crit_pct ? 2 : in.battery_pct < in.low_pct ? 1 : 0;
            if (o.battery && level > batt_level_) say((level == 2 ? "battery critical, " : "battery low, ") + std::to_string(in.battery_pct) + " percent", level == 2);
            batt_level_ = level;
        }
        return out;
    }
private:
    static int band(float h, float every) { return every > 0 ? (int)std::floor(h / every) : 0; }
    static std::string clean(std::string s) {                  // letters, digits and a little punctuation only
        for (char& c : s) if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ' || c == ',' || c == '.' || c == ':')) c = ' ';
        return s;
    }
    std::map<std::string, double> said_;
    long last_serial_ = 0;
    bool started_ = false, was_ok_ = false, was_armed_ = false;
    int  was_mode_ = 0, band_ = 0, batt_level_ = 0;
};

}  // namespace callouts
