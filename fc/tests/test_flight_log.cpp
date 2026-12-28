// test_flight_log: a recorded flight is written to disk, read back the same, summarised, and old logs are thinned out.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include "flight_log.h"
#include "check.h"

static std::vector<play::Frame> make_run(int n) {
    std::vector<play::Frame> v;
    for (int i = 0; i < n; ++i) {
        play::Frame f{};
        f.t = i * 0.02f;  f.pos = {i * 0.05, i * 0.01, -std::min(5.0, i * 0.04)};  f.q = {1, 0, 0, 0};
        for (int k = 0; k < 4; ++k) f.w[k] = 300.0f + k;
        v.push_back(f);
    }
    return v;
}

int main() {
    namespace fs = std::filesystem;
    const std::string home = (fs::temp_directory_path() / "dc_flog_test").string();
    fs::remove_all(home);  fs::create_directories(home);
    setenv("XDG_DATA_HOME", home.c_str(), 1);

    std::printf("-- write and read back\n");
    const auto run = make_run(300);
    const std::string name = flog::autosave(run);
    CHECK(!name.empty(), "a 6 s run is saved");
    CHECK(flog::autosave(make_run(50)).empty(), "a run under 2 s is not worth keeping");
    const auto l = flog::list();
    CHECK(l.size() == 1 && l[0].name == name, "the list shows the saved file");
    std::vector<play::Frame> back;
    CHECK(flog::read_csv(l[0].path, back), "it loads again");
    CHECK(back.size() == run.size(), "same number of frames");
    bool same = true;
    for (size_t i = 0; i < run.size() && i < back.size(); ++i)
        same = same && std::fabs(back[i].pos.x - run[i].pos.x) < 1e-3 && std::fabs(back[i].pos.z - run[i].pos.z) < 1e-3 && std::fabs(back[i].t - run[i].t) < 1e-4 && std::fabs(back[i].w[3] - run[i].w[3]) < 1e-3;
    CHECK(same, "position, time and motor speeds survive the round trip (height sign included)");

    std::printf("-- summary\n");
    const flog::Stats st = flog::stats(run);
    CHECK(std::fabs(st.seconds - 5.98) < 0.01, "flight time");
    CHECK(std::fabs(st.max_height - 5.0) < 1e-6, "highest point");
    CHECK(st.max_speed > 2.0 && st.max_speed < 3.5, "top speed from the positions");

    std::printf("-- bad files\n");
    { std::ofstream o(home + "/drone_cube/logs/bad.csv");  o << "not a log\n1,2,3\n"; }
    CHECK(!flog::read_csv(home + "/drone_cube/logs/bad.csv", back), "a file that is not a log is refused");
    CHECK(!flog::read_csv(home + "/nothing.csv", back), "a missing file is refused");
    { std::ofstream o(home + "/drone_cube/logs/half.csv");  o << "t,north,east,height,qw,qx,qy,qz,w1,w2,w3,w4\n1,2,3\n0.5,1,1,1,1,0,0,0,1,1,1,1\n"; }
    std::vector<play::Frame> half;
    CHECK(flog::read_csv(home + "/drone_cube/logs/half.csv", half) && half.size() == 1, "a damaged line is skipped, the good one is kept");

    std::printf("-- only the newest 40 are kept\n");
    for (int i = 0; i < 45; ++i) { std::ofstream o(home + "/drone_cube/logs/flight_2000010" + std::to_string(i % 10) + "_" + std::to_string(100000 + i) + ".csv");  o << "x\n"; }
    flog::autosave(run);
    int n = 0;  for (const auto& e : flog::list()) if (e.name.rfind("flight_", 0) == 0) ++n;
    CHECK(n == 40, "thinned to 40 files");
    fs::remove_all(home);
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
