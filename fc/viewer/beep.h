// beep.h: the alarm sound. A short two-tone beep, made here as a small WAV file (no sound library needed) and played by
// the system's own player (paplay, pw-play or aplay) started without a shell. If none exists, the alarm is only visual.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;

namespace beep {

// two tones, twice: 880 Hz then 660 Hz, 16-bit mono. Returns the whole file.
inline std::vector<uint8_t> make_wav(int rate = 22050) {
    std::vector<int16_t> pcm;
    auto tone = [&](double hz, double secs) {
        const int n = (int)(rate * secs);
        for (int i = 0; i < n; ++i) {
            const double env = std::min(1.0, std::min(i, n - i) / (0.01 * rate));            // 10 ms fade in and out: no clicks
            pcm.push_back((int16_t)(std::sin(2 * 3.14159265358979 * hz * i / rate) * 0.45 * 32767 * env));
        }
    };
    auto gap = [&](double secs) { pcm.insert(pcm.end(), (size_t)(rate * secs), 0); };
    for (int k = 0; k < 2; ++k) { tone(880, 0.14);  gap(0.05);  tone(660, 0.14);  gap(0.12); }
    std::vector<uint8_t> w;
    auto u32 = [&](uint32_t v) { for (int i = 0; i < 4; ++i) w.push_back((uint8_t)(v >> (8 * i))); };
    auto u16 = [&](uint16_t v) { w.push_back((uint8_t)v);  w.push_back((uint8_t)(v >> 8)); };
    auto tag = [&](const char* t) { for (int i = 0; i < 4; ++i) w.push_back((uint8_t)t[i]); };
    const uint32_t bytes = (uint32_t)(pcm.size() * 2);
    tag("RIFF");  u32(36 + bytes);  tag("WAVE");  tag("fmt ");  u32(16);  u16(1);  u16(1);  u32(rate);  u32(rate * 2);  u16(2);  u16(16);
    tag("data");  u32(bytes);
    for (int16_t s : pcm) u16((uint16_t)s);
    return w;
}

inline std::string wav_path() {
    const char* x = std::getenv("XDG_CACHE_HOME");
    const char* h = std::getenv("HOME");
    std::string base = x && *x ? std::string(x) : (h && *h ? std::string(h) + "/.cache" : std::string());
    return base.empty() ? std::string() : base + "/drone_cube/alarm.wav";
}

struct Player { pid_t pid = 0;  double last = -100; };
inline Player& player() { static Player p;  return p; }

// Plays the alarm unless it is already playing or played a moment ago. Returns true if a player was started.
inline bool alarm(double now_s) {
    Player& pl = player();
    if (std::getenv("DRONE_CUBE_SILENT_AUDIO")) return false;                   // tests: never make a sound
    if (pl.pid > 0) { int st = 0;  if (waitpid(pl.pid, &st, WNOHANG) != 0) pl.pid = 0; }        // 0 = still playing; anything else = finished (or already reaped elsewhere)
    if (pl.pid > 0 || now_s - pl.last < 2.5) return false;
    const std::string path = wav_path();
    if (path.empty()) return false;
    std::error_code ec;
    if (!std::filesystem::exists(path, ec)) {
        std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ec);
        const std::vector<uint8_t> w = make_wav();
        std::ofstream f(path, std::ios::binary);
        if (!f) return false;
        f.write((const char*)w.data(), (std::streamsize)w.size());
    }
    static const char* players[] = {"paplay", "pw-play", "aplay"};
    for (const char* p : players) {
        const char* argv[] = {p, p[0] == 'a' ? "-q" : path.c_str(), p[0] == 'a' ? path.c_str() : nullptr, nullptr};
        pid_t pid = 0;
        if (posix_spawnp(&pid, p, nullptr, nullptr, const_cast<char* const*>(argv), environ) == 0) { pl.pid = pid;  pl.last = now_s;  return true; }
    }
    return false;
}

}  // namespace beep
