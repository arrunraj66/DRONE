#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include "check.h"
#include "baro_model.h"
#include "vehicle_check.h"

namespace fs = std::filesystem;
static std::string slurp(const std::string& p) { std::ifstream f(p);  std::stringstream ss;  ss << f.rdbuf();  return ss.str(); }
static void spit(const std::string& p, const std::string& t) { std::ofstream f(p);  f << t; }
static int run(const std::string& args) { return std::system((std::string(USE_PART_TOOL) + " " + args + " > /tmp/test_use_part_out.txt 2>&1").c_str()); }

int main() {
    std::puts("parts library and use_part");
    const std::string T = "/tmp/test_use_part_dir";
    fs::remove_all(T);  fs::create_directories(T);
    const std::string V = T + "/vehicle.cfg", S = T + "/sim.cfg", PART = std::string(PARTS_DIR) + "/baro/ms5611.cfg";
    // Start every check from the same known files, whatever is in YOUR files today: copy them, then put the three
    // barometer numbers back to the old example values, so the part always has something to change.
    auto set_value = [](std::string text, const std::string& key, const std::string& value) {
        const size_t at = text.find("\n" + key + " ");
        if (at == std::string::npos) throw std::runtime_error("test bug: key not in file: " + key);
        const size_t eq = text.find('=', at), end = text.find('\n', at + 1);
        return text.substr(0, eq + 1) + " " + value + text.substr(end);
    };
    auto reset = [&] { fs::copy_file(CFG_PATH, V, fs::copy_options::overwrite_existing);  fs::copy_file(SIM_SENSORS_PATH, S, fs::copy_options::overwrite_existing);
                       std::string t = slurp(S);
                       t = set_value(t, "baro.noise_pa", "2.0");  t = set_value(t, "baro.delay_s", "0.02");  t = set_value(t, "baro.drift_pa_per_sqrt_s", "0.5");
                       spit(S, t);
                       std::string v = slurp(V);  v = set_value(v, "baro.rate_hz", "50");  spit(V, v);
                       fs::remove(V + ".bak");  fs::remove(S + ".bak"); };
    const std::string vsel = " --vehicle " + V + " --sim " + S;

    { // every part in the library is a valid part, and fits your two files
        reset();
        int parts = 0, bad = 0;
        for (auto& e : fs::recursive_directory_iterator(PARTS_DIR))
            if (e.is_regular_file() && e.path().extension() == ".cfg") { ++parts;  if (run(e.path().string() + " --dry-run" + vsel) != 0) ++bad; }
        std::printf("        (%d part(s) in the library)\n", parts);
        CHECK(parts >= 1 && bad == 0, "every part file in config/parts is valid (dry run against your files)");
    }
    { // a dry run changes nothing
        reset();
        const std::string v0 = slurp(V), s0 = slurp(S);
        const int code = run(PART + " --dry-run" + vsel);
        CHECK(code == 0 && slurp(V) == v0 && slurp(S) == s0 && !fs::exists(S + ".bak"), "--dry-run changes no file and writes no backup");
    }
    { // using the MS5611 part
        reset();
        const std::string v0 = slurp(V), s0 = slurp(S);
        const int code = run(PART + vsel);
        const std::string s1 = slurp(S);
        std::printf("        (%s)\n", slurp("/tmp/test_use_part_out.txt").find("2 change(s) made") != std::string::npos ? "2 changes made" : "different number of changes");
        Cfg cs(S);
        CHECK(code == 0 && std::fabs(cs.num("baro.noise_pa") - 1.2) < 1e-12 && std::fabs(cs.num("baro.delay_s") - 0.008) < 1e-12, "the part's numbers are in your sim file (noise 1.2 Pa, delay 0.008 s)");
        // every line that is not a baro line the part touches is unchanged
        bool same_rest = true;
        {   std::stringstream a(s0), b(s1);  std::string la, lb;
            while (std::getline(a, la) && std::getline(b, lb)) if (la != lb && la.rfind("baro.noise_pa", 0) != 0 && la.rfind("baro.delay_s", 0) != 0 && la.rfind("baro.drift", 0) != 0) same_rest = false; }
        CHECK(same_rest && slurp(V) == v0, "every other line of your files is exactly as it was (vehicle.cfg is untouched: its number was already 50)");
        CHECK(fs::exists(S + ".bak") && slurp(S + ".bak") == s0, "the old sim file was saved next to it as .bak");
        CHECK(Cfg(S).duplicates().empty() && Cfg(V).duplicates().empty(), "no key appears twice after using the part");
        CHECK(check_vehicle(Cfg(V)).ok() && BaroParams::from_cfg(Cfg(S)).noise_pa == 1.2 && baro_rate_from_cfg(Cfg(V)) == 50, "the simulator's own readers accept the new files");
        // using it a second time changes nothing
        const std::string s1b = slurp(S);
        const int code2 = run(PART + vsel);
        CHECK(code2 == 0 && slurp(S) == s1b && slurp("/tmp/test_use_part_out.txt").find("0 change(s) made") != std::string::npos, "using the same part again changes nothing (0 changes)");
    }
    { // a part may not touch other numbers
        reset();
        const std::string v0 = slurp(V), s0 = slurp(S);
        spit(T + "/evil.cfg", "# part: x\n# kind: baro\n[vehicle]\nbody.mass_kg = 0.1\n");
        const int code = run(T + "/evil.cfg" + vsel);
        CHECK(code != 0 && slurp(V) == v0 && slurp(S) == s0, "a part with a key outside its kind (body.mass_kg in a baro part) is refused and nothing is changed");
        spit(T + "/nosec.cfg", "# part: x\n# kind: baro\nbaro.noise_pa = 1\n");
        CHECK(run(T + "/nosec.cfg" + vsel) != 0, "a number before any [vehicle] or [sim] section is refused");
        spit(T + "/badsec.cfg", "# part: x\n# kind: baro\n[flight]\nbaro.noise_pa = 1\n");
        CHECK(run(T + "/badsec.cfg" + vsel) != 0, "an unknown section name is refused");
        spit(T + "/nokind.cfg", "# part: x\n[sim]\nbaro.noise_pa = 1\n");
        CHECK(run(T + "/nokind.cfg" + vsel) != 0, "a part without a '# kind:' line is refused");
    }
    { // a key the files do not have yet is added at the end
        reset();
        spit(T + "/new.cfg", "# part: test part\n# kind: baro\n[sim]\nbaro.extra_thing = 7\n");
        const int code = run(T + "/new.cfg" + vsel);
        CHECK(code == 0 && Cfg(S).num("baro.extra_thing") == 7 && slurp(S).find("# from part test part") != std::string::npos, "a number the file does not have yet is added at the end, with a note where it came from");
    }
    { // --list
        const int code = run("--list " + std::string(PARTS_DIR));
        CHECK(code == 0 && slurp("/tmp/test_use_part_out.txt").find("MS5611") != std::string::npos, "--list shows the parts in the library");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
