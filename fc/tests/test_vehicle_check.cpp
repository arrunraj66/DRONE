#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include "check.h"
#include "vehicle_check.h"

// The real vehicle.cfg as text, so a test can change ONE line and see what the checker says.
static std::string real_text() {
    std::ifstream f(CFG_PATH);  std::stringstream ss;  ss << f.rdbuf();  return ss.str();
}
// Replace the value of one key (the whole line "key = value" becomes "key = newvalue").
static std::string with(std::string text, const std::string& key, const std::string& value) {
    const size_t at = text.find("\n" + key + " ");
    if (at == std::string::npos) throw std::runtime_error("test bug: key not in file: " + key);
    const size_t end = text.find('\n', at + 1);
    return text.substr(0, at + 1) + key + " = " + value + text.substr(end);
}
static CheckReport run(const std::string& text) {
    const char* path = "/tmp/test_vehicle_check_tmp.cfg";
    { std::ofstream f(path);  f << text; }
    return check_vehicle(Cfg(path));
}
static bool has(const std::vector<std::string>& v, const char* piece) {
    for (const auto& s : v) if (s.find(piece) != std::string::npos) return true;
    return false;
}

int main() {
    std::puts("vehicle sanity checks");
    const std::string good = real_text();
    {
        CheckReport r = run(good);
        for (const auto& e : r.errors) std::printf("        error: %s\n", e.c_str());
        for (const auto& w : r.warnings) std::printf("        warning: %s\n", w.c_str());
        CHECK(r.ok() && r.warnings.empty(), "your real vehicle.cfg passes with no errors and no warnings");
    }
    {   CheckReport r = run(with(good, "motor.max_thrust_n", "3.0"));
        std::printf("        (thrust 3 N per motor -> %s)\n", r.errors.empty() ? "no error" : r.errors[0].c_str());
        CHECK(!r.ok() && has(r.errors, "cannot lift off"), "motors too weak to lift the drone are an ERROR"); }
    {   CheckReport r = run(with(good, "motor.max_thrust_n", "4.5"));
        CHECK(r.ok() && has(r.warnings, "very little reserve") && has(r.warnings, "hover needs"), "thrust-to-weight 1.47 is allowed but WARNS about reserve and hover throttle"); }
    {   CheckReport r = run(with(good, "motor.max_thrust_n", "100"));
        CHECK(r.ok() && has(r.warnings, "over-powered"), "a hugely over-powered drone WARNS (hover throttle under 20 %)"); }
    {   CheckReport r = run(with(good, "body.mass_kg", "1248"));
        CHECK(has(r.warnings, "grams"), "a mass of 1248 (grams typed for kilograms) WARNS"); }
    {   CheckReport r = run(with(good, "body.inertia_z_kgm2", "0.09"));
        CHECK(!r.ok() && has(r.errors, "impossible"), "an inertia larger than the other two added together is an ERROR"); }
    {   CheckReport r = run(with(good, "body.inertia_z_kgm2", "2.5"));
        CHECK(has(r.warnings, "larger than ALL the mass"), "an inertia no body of this size can have WARNS about units"); }
    {   CheckReport r = run(with(good, "motor3.spin", "1"));
        CHECK(!r.ok() && has(r.errors, "spins add up"), "three propellers turning one way is an ERROR"); }
    {   CheckReport r = run(with(good, "motor0.spin", "2"));
        CHECK(!r.ok() && has(r.errors, "motor0.spin must be"), "a spin of 2 is an ERROR"); }
    {   CheckReport r = run(with(with(good, "motor1.x_m", "0.17324"), "motor1.y_m", "0.17324"));
        CHECK(!r.ok() && has(r.errors, "less than 1 cm apart"), "two motors at the same place are an ERROR"); }
    {   CheckReport r = run(with(with(with(with(good, "motor1.x_m", "0.1"), "motor3.x_m", "0.1"), "motor0.x_m", "0.1"), "motor2.x_m", "0.1"));
        CHECK(!r.ok() && has(r.errors, "cannot control its pitch"), "all motors in front of the centre of mass is an ERROR"); }
    {   CheckReport r = run(with(good, "motor.torque_per_thrust_m", "0.3"));
        CHECK(has(r.warnings, "torque_per_thrust_m"), "a torque-per-thrust of 0.3 WARNS"); }
    {   CheckReport r = run(with(good, "motor.max_rpm", "1089"));
        CHECK(has(r.warnings, "check a digit"), "1089 rpm (a digit lost) WARNS"); }
    {   CheckReport r = run(with(good, "imu.mount_yaw_deg", "45"));
        CHECK(r.ok() && has(r.warnings, "imu.mount_yaw_deg"), "an IMU turned by 45 degrees WARNS but is allowed"); }
    {   CheckReport r = run(good + "\nloop.rate_hz = 200\n");
        std::printf("        (line added twice -> %s)\n", r.errors.empty() ? "no error" : r.errors[0].c_str());
        CHECK(!r.ok() && has(r.errors, "'loop.rate_hz' appears more than once"), "a key that appears twice in the file is an ERROR (an append run twice would do this)"); }
    {   bool threw = false;
        try { run(good.substr(0, good.find("body.mass_kg"))); } catch (const std::exception&) { threw = true; }
        CHECK(threw, "a missing key still stops loudly (no silent default)"); }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
