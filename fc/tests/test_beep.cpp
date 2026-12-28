// test_beep: the alarm sound file is a valid WAV, and the player is started without a shell and not more often than every 2.5 s.
// A fake "paplay" in a private folder records how it was called, so nothing is heard while testing.
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <thread>
#include <chrono>
#include "beep.h"
#include "check.h"

static uint32_t rd32(const std::vector<uint8_t>& w, size_t o) { return w[o] | (w[o + 1] << 8) | (w[o + 2] << 16) | ((uint32_t)w[o + 3] << 24); }

int main() {
    namespace fs = std::filesystem;
    std::printf("-- the file\n");
    const auto w = beep::make_wav();
    CHECK(w.size() > 44 && std::string(w.begin(), w.begin() + 4) == "RIFF" && std::string(w.begin() + 8, w.begin() + 12) == "WAVE", "RIFF/WAVE header");
    CHECK(rd32(w, 4) == w.size() - 8, "the RIFF length is right");
    CHECK(rd32(w, 40) == w.size() - 44, "the data length is right");
    CHECK(rd32(w, 24) == 22050 && w[22] == 1 && w[34] == 16, "22050 Hz, mono, 16 bit");
    int peak = 0;  for (size_t i = 44; i + 1 < w.size(); i += 2) peak = std::max(peak, std::abs((int16_t)(w[i] | (w[i + 1] << 8))));
    CHECK(peak > 8000 && peak < 20000, "audible but not at full scale");
    const double secs = (w.size() - 44) / 2.0 / 22050;
    CHECK(secs > 0.8 && secs < 1.6, "about a second long");

    std::printf("-- starting a player\n");
    const fs::path home = fs::temp_directory_path() / "dc_beep_test";
    fs::remove_all(home);  fs::create_directories(home / "bin");
    const fs::path log = home / "calls.txt";
    { std::ofstream s(home / "bin" / "paplay");  s << "#!/bin/sh\necho \"$@\" >> " << log.string() << "\n"; }
    fs::permissions(home / "bin" / "paplay", fs::perms::owner_all);
    setenv("XDG_CACHE_HOME", (home / "cache").c_str(), 1);
    setenv("PATH", (home / "bin").c_str(), 1);
    CHECK(beep::alarm(100.0), "the first call starts a player");
    CHECK(fs::exists(beep::wav_path()), "the sound file was written to the cache folder");
    CHECK(!beep::alarm(100.5), "a second call a moment later does nothing");
    for (int i = 0; i < 50 && !fs::exists(log); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    std::ifstream in(log);  std::string line;  std::getline(in, line);
    CHECK(line == beep::wav_path(), "the player got just the file name as its argument");
    int st = 0;  waitpid(beep::player().pid, &st, 0);
    CHECK(beep::alarm(110.0), "after the pause it can play again");
    waitpid(beep::player().pid, &st, 0);

    std::printf("-- no player installed\n");
    fs::remove(home / "bin" / "paplay");
    beep::player().pid = 0;
    CHECK(!beep::alarm(200.0), "with no player the call just returns false");
    fs::remove_all(home);
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
