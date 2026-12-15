#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include "check.h"
#include "cfg_hash.h"
#include "vehicle_gen.h"        // GENERATED at build time from config/vehicle.cfg

static_assert(vehicle_cfg::loop_rate_hz > 0, "generated numbers are real compile-time constants");

static std::string real_text() { std::ifstream f(CFG_PATH);  std::stringstream ss;  ss << f.rdbuf();  return ss.str(); }
static uint64_t hash_of(const std::string& text) {
    const char* p = "/tmp/test_vehicle_gen_tmp.cfg";
    { std::ofstream f(p);  f << text; }
    return config_hash(Cfg(p));
}
static int run_tool(const std::string& in, const char* out) {
    std::string cmd = std::string(GEN_TOOL) + " " + in + " " + out + " > /dev/null";
    return std::system(cmd.c_str());
}

int main() {
    std::puts("generated vehicle header and config hash");
    Cfg c(CFG_PATH);
    const std::string good = real_text();

    { // every number in the generated header equals the number the file gives
        int wrong = 0;
        for (int i = 0; i < vehicle_cfg::number_count; ++i)
            if (vehicle_cfg::numbers[i].value != c.num(vehicle_cfg::numbers[i].key)) ++wrong;
        std::printf("        (%d numbers in the header, mass %.3f kg, max rpm %.0f, loop %.0f Hz)\n",
                    vehicle_cfg::number_count, vehicle_cfg::body_mass_kg, vehicle_cfg::motor_max_rpm, vehicle_cfg::loop_rate_hz);
        CHECK(wrong == 0, "every number in the generated header is exactly the number in vehicle.cfg");
        int numeric = 0;  for (const auto& kv : c.entries()) { char* e; std::strtod(kv.second.c_str(), &e); if (!kv.second.empty() && *e == 0) ++numeric; }
        CHECK(numeric == vehicle_cfg::number_count, "no numeric line of the file was left out");
        CHECK(vehicle_cfg::body_mass_kg == c.num("body.mass_kg") && vehicle_cfg::motor3_spin == c.num("motor3.spin"), "the named constants match too (body_mass_kg, motor3_spin)");
        CHECK(std::string(vehicle_cfg::motor0_name) == c.str("motor0.name"), "text lines become text constants (motor0_name = front_right)");
    }
    { // the simulator-only file never reaches the header
        std::ifstream f(GEN_HEADER);  std::stringstream ss;  ss << f.rdbuf();
        const std::string h = ss.str();
        CHECK(h.find("baro_noise") == std::string::npos && h.find("hard_iron") == std::string::npos && h.find("sim_seed") == std::string::npos,
              "nothing from the simulator-only file is in the generated header");
    }
    { // the hash
        const uint64_t h = config_hash(c);
        std::printf("        (hash of your vehicle.cfg: 0x%016llx)\n", (unsigned long long)h);
        CHECK(h == vehicle_cfg::config_hash, "the hash written into the header equals the hash of the file today (the build is not stale)");
        CHECK(hash_of(good + "\n# a new comment\n\n   \n") == h, "comments, blank lines and trailing spaces do not change the hash");
        // same keys, different order of lines
        std::string reversed;  { std::stringstream ss(good);  std::string line, all[1000];  int n = 0;  while (std::getline(ss, line)) all[n++] = line;
                                 for (int i = n - 1; i >= 0; --i) reversed += all[i] + "\n"; }
        CHECK(hash_of(reversed) == h, "the order of the lines does not change the hash");
        const size_t at = good.find("body.mass_kg");  const size_t eq = good.find('=', at);
        std::string changed = good.substr(0, eq + 1) + " 1.249" + good.substr(good.find('\n', eq) == std::string::npos ? good.size() : good.find('\n', eq));
        CHECK(hash_of(changed) != h, "changing one value (mass 1.248 to 1.249) changes the hash");
        CHECK(hash_of(good + "\nextra.key = 1\n") != h, "adding a key changes the hash");
    }
    { // the generator refuses a file with errors and writes nothing
        std::string bad = good + "\nmotor.max_thrust_n = 2.5\n";               // appended later = wins; 4 x 2.5 N cannot lift 1.25 kg
        const char* p = "/tmp/test_vehicle_gen_bad.cfg";  { std::ofstream f(p);  f << bad; }
        std::remove("/tmp/test_vehicle_gen_out.h");
        const int code = run_tool(p, "/tmp/test_vehicle_gen_out.h");
        std::ifstream o("/tmp/test_vehicle_gen_out.h");
        CHECK(code != 0 && !o.good(), "the generator refuses a file that fails the sanity checks (exit code not 0, no header written)");
    }
    { // same input, same output (no time stamps)
        run_tool(CFG_PATH, "/tmp/test_vehicle_gen_a.h");  run_tool(CFG_PATH, "/tmp/test_vehicle_gen_b.h");
        std::ifstream a("/tmp/test_vehicle_gen_a.h"), b("/tmp/test_vehicle_gen_b.h"), real(GEN_HEADER);
        std::stringstream sa, sb, sr;  sa << a.rdbuf();  sb << b.rdbuf();  sr << real.rdbuf();
        CHECK(!sa.str().empty() && sa.str() == sb.str() && sa.str() == sr.str(), "generating twice gives byte-identical headers, the same as the one the build made");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
