#include <cmath>
#include <cstdio>
#include <vector>
#include "check.h"
#include "sensors.h"

static bool near(double a, double b, double rel) { return std::fabs(a - b) <= rel * std::fabs(b); }
static std::string write_tmp(const char* text) {
    std::string path = "/tmp/test_sim_sensors_tmp.cfg";
    FILE* f = std::fopen(path.c_str(), "w");  std::fputs(text, f);  std::fclose(f);
    return path;
}
static bool refused(const char* text) {
    try { SensorParams::from_cfg(Cfg(write_tmp(text))); seed_from_cfg(Cfg(write_tmp(text))); } catch (const std::exception&) { return true; }
    return false;
}
static const char* GOOD = "sim.seed=1\nimu.gyro_noise_rads=0.002\nimu.accel_noise_ms2=0.03\nimu.gyro_bias_sigma_rads=0.005\nimu.accel_bias_sigma_ms2=0.05\n";

int main() {
    std::puts("simulated sensor settings from the file");
    Cfg c(SIM_SENSORS_PATH);
    SensorParams sp = SensorParams::from_cfg(c);
    std::printf("        (file: gyro noise %.4f, accel noise %.4f, gyro bias %.4f, accel bias %.4f, seed %llu)\n",
                sp.gyro_noise, sp.accel_noise, sp.gyro_bias_sigma, sp.accel_bias_sigma, (unsigned long long)seed_from_cfg(c));
    CHECK(sp.gyro_noise > 0 && sp.accel_noise > 0 && sp.gyro_bias_sigma > 0 && sp.accel_bias_sigma > 0, "the file really switches the sensors on (all four sizes above 0)");

    { // the noise you wrote in the file is the noise you get out (the plan's step 5 check: within 5 percent)
        ImuModel m(sp, seed_from_cfg(c));
        std::vector<double> g, a;
        for (int i = 0; i < 100000; ++i) { g.push_back(m.gyro({0, 0, 0}).x);  a.push_back(m.accel({0, 0, -9.80665}).z); }
        auto sd = [](const std::vector<double>& v) {
            double mean = 0;  for (double x : v) mean += x;  mean /= v.size();
            double q = 0;  for (double x : v) q += (x - mean) * (x - mean);
            return std::sqrt(q / (v.size() - 1)); };
        double sg = sd(g), sa = sd(a);
        std::printf("        (measured spread: gyro %.5f vs %.5f in the file, accel %.5f vs %.5f)\n", sg, sp.gyro_noise, sa, sp.accel_noise);
        CHECK(near(sg, sp.gyro_noise, 0.05),  "measured gyro noise matches the file within 5 percent");
        CHECK(near(sa, sp.accel_noise, 0.05), "measured accelerometer noise matches the file within 5 percent");
    }
    CHECK(!refused(GOOD), "a good file is accepted");
    CHECK(refused("sim.seed=1\nimu.gyro_noise_rads=-0.1\nimu.accel_noise_ms2=0.03\nimu.gyro_bias_sigma_rads=0.005\nimu.accel_bias_sigma_ms2=0.05\n"), "negative noise is refused");
    CHECK(refused("sim.seed=1\nimu.gyro_noise_rads=0.002\nimu.accel_noise_ms2=0.03\nimu.gyro_bias_sigma_rads=0.005\n"), "a missing line is refused");
    CHECK(refused("sim.seed=1.5\nimu.gyro_noise_rads=0.002\nimu.accel_noise_ms2=0.03\nimu.gyro_bias_sigma_rads=0.005\nimu.accel_bias_sigma_ms2=0.05\n"), "a seed that is not a whole number is refused");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
