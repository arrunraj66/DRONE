// test_profiles: PID gain sets saved under a name, listed, loaded, deleted, and what happens to bad input.
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <cstdio>
#include "profiles.h"
#include "check.h"

int main() {
    namespace fs = std::filesystem;
    const std::string home = (fs::temp_directory_path() / "dc_prof_test").string();
    fs::remove_all(home);  fs::create_directories(home);
    setenv("XDG_CONFIG_HOME", home.c_str(), 1);

    std::printf("-- names\n");
    CHECK(profiles::clean_name("../../etc/passwd") == "etcpasswd", "path tricks are stripped");
    CHECK(profiles::clean_name("my tune 2") == "my_tune_2", "spaces become underscores");
    CHECK(profiles::clean_name("///") == "", "nothing usable gives an empty name");
    CHECK(profiles::clean_name(std::string(80, 'a')).size() == 32, "names are cut at 32 characters");

    std::printf("-- save, list, load, delete\n");
    profiles::Gains g;
    g.rate.roll_rate_p = 0.045;  g.rate.pitch_rate_p = 0.046;  g.rate.yaw_rate_i = 0.31;  g.att.roll_angle_p = 7.25;  g.rate.i_limit = 0.2;
    CHECK(profiles::save("windy day", g), "saved");
    CHECK(profiles::save("calm", profiles::Gains{}), "a second one");
    const auto l = profiles::list();
    CHECK(l.size() == 2 && l[0] == "calm" && l[1] == "windy_day", "listed in order");
    profiles::Gains back;
    CHECK(profiles::load("windy day", back), "loaded by the name typed");
    CHECK(profiles::same(back, g), "every gain comes back exactly");
    CHECK(!profiles::same(back, profiles::Gains{}), "and it differs from the defaults");
    CHECK(profiles::remove("calm") && profiles::list().size() == 1, "deleted");
    CHECK(!profiles::load("calm", back), "a deleted profile cannot be loaded");

    std::printf("-- bad input\n");
    profiles::Gains keep = g;
    CHECK(!profiles::parse("roll_rate_p = abc\n", keep) && profiles::same(keep, g), "a word instead of a number: refused, nothing changed");
    CHECK(!profiles::parse("roll_rate_p = -1\n", keep), "a negative gain is refused");
    CHECK(!profiles::parse("roll_rate_p = 1e99\n", keep), "an absurd gain is refused");
    CHECK(!profiles::parse("# only a comment\n", keep), "a file with no gains is refused");
    CHECK(profiles::parse("future_key = 5\nroll_rate_p = 0.07\n", keep) && keep.rate.roll_rate_p == 0.07, "an unknown key is ignored, the known one is used");
    CHECK(keep.rate.pitch_rate_p == 0.046, "gains missing from the file keep their old value");
    CHECK(!profiles::save("", g) && !profiles::save("***", g), "an empty name cannot be saved");

    fs::remove_all(home);
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
