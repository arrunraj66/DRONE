#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include "check.h"
#include "baro_model.h"

static bool near(double a, double b, double rel) { return std::fabs(a - b) <= rel * std::fabs(b); }
static bool same_bits(double a, double b) { return std::memcmp(&a, &b, sizeof a) == 0; }
static std::string write_tmp(const char* text) {
    std::string path = "/tmp/test_baro_model_tmp.cfg";
    FILE* f = std::fopen(path.c_str(), "w");  std::fputs(text, f);  std::fclose(f);
    return path;
}
static bool refused(const char* text) {
    try { BaroParams::from_cfg(Cfg(write_tmp(text))); } catch (const std::exception&) { return true; }
    return false;
}
static double stddev(const std::vector<double>& v) {
    double m = 0;  for (double x : v) m += x;  m /= v.size();
    double q = 0;  for (double x : v) q += (x - m) * (x - m);
    return std::sqrt(q / (v.size() - 1));
}
// Runs the model at 400 Hz (2500 us ticks) for `seconds`; height(t) gives the true height. Returns every NEW reading's pressure.
template <class F> static std::vector<double> run(BaroModel& m, double seconds, F height) {
    std::vector<double> out;
    for (uint64_t t = 2500; t <= (uint64_t)(seconds * 1e6); t += 2500)
        if (m.update(t, height((double)t * 1e-6))) out.push_back(m.sample().pressure_pa);
    return out;
}

int main() {
    std::puts("simulated barometer");
    Cfg sc(SIM_SENSORS_PATH), vc(CFG_PATH);
    BaroParams bp = BaroParams::from_cfg(sc);
    const double rate = baro_rate_from_cfg(vc);
    std::printf("        (files: rate %.0f Hz, noise %.2f Pa, drift %.2f Pa/sqrt(s), delay %.3f s, ground %.0f Pa)\n",
                rate, bp.noise_pa, bp.drift_pa_per_sqrt_s, bp.delay_s, bp.ground_pa);
    CHECK(rate == 50 && bp.noise_pa > 0 && bp.drift_pa_per_sqrt_s > 0 && bp.delay_s > 0 && bp.ground_pa != atmosphere::SEA_LEVEL_PA,
          "the files switch the barometer on, at 50 Hz, with today's ground pressure (not the standard one)");

    { // a perfect chip (all zero) reads the exact pressure
        BaroParams perfect;  perfect.ground_pa = bp.ground_pa;
        BaroModel m(perfect, rate, 1);
        auto r = run(m, 1.0, [](double) { return 12.5; });
        CHECK(r.size() == 50, "50 Hz: exactly 50 new readings in one second of 400 Hz ticks");
        CHECK(r.front() == atmosphere::pressure_at(12.5, bp.ground_pa), "a perfect chip reads exactly the pressure of the true height");
    }
    { // noise: spread of the readings matches the file (drift off so that it does not add to the spread)
        BaroParams p = bp;  p.drift_pa_per_sqrt_s = 0;  p.delay_s = 0;
        BaroModel m(p, rate, 2);
        auto r = run(m, 2000.0, [](double) { return 3.0; });                    // 100 000 readings
        double mean = 0;  for (double x : r) mean += x;  mean /= r.size();
        std::printf("        (noise measured %.3f Pa vs %.3f in the file; mean %.2f vs %.2f Pa)\n", stddev(r), p.noise_pa, mean,
                    atmosphere::pressure_at(3.0, p.ground_pa));
        CHECK(near(stddev(r), p.noise_pa, 0.05), "measured noise matches the file within 5 percent");
        CHECK(std::fabs(mean - atmosphere::pressure_at(3.0, p.ground_pa)) < 0.05, "the readings are centred on the true pressure (within 0.05 Pa)");
    }
    { // delay: climbing at 2 m/s with a 0.1 s delay, the reading shows the height from 0.1 s ago (0.2 m too low)
        BaroParams p;  p.ground_pa = bp.ground_pa;  p.delay_s = 0.1;
        BaroModel m(p, rate, 3);
        auto r = run(m, 5.0, [](double t) { return 2.0 * t; });
        double h_read = atmosphere::height_from_pressure(r.back(), p.ground_pa), h_true = 2.0 * 5.0;
        std::printf("        (climbing 2 m/s, delay 0.1 s: true %.4f m, reading says %.4f m)\n", h_true, h_read);
        CHECK(std::fabs((h_true - h_read) - 0.2) < 1e-6, "a 0.1 s delay at 2 m/s makes the reading 0.2 m behind the truth");
    }
    { // drift: random walk, size after 100 s over many chips is about sigma * sqrt(100)
        std::vector<double> end;
        for (uint64_t seed = 1; seed <= 200; ++seed) {
            BaroParams p;  p.ground_pa = bp.ground_pa;  p.drift_pa_per_sqrt_s = 0.5;
            BaroModel m(p, rate, seed);
            run(m, 100.0, [](double) { return 0.0; });
            end.push_back(m.drift_pa());
        }
        std::printf("        (drift after 100 s over 200 chips: spread %.2f Pa, expected %.2f Pa)\n", stddev(end), 0.5 * std::sqrt(100.0));
        CHECK(near(stddev(end), 0.5 * std::sqrt(100.0), 0.2), "the slow wander grows like sigma times the square root of time (within 20 percent)");
    }
    { // same seed = same numbers bit for bit; other seed = other numbers
        BaroModel a(bp, rate, 7), b(bp, rate, 7), c(bp, rate, 8);
        auto ra = run(a, 2.0, [](double t) { return t; }), rb = run(b, 2.0, [](double t) { return t; }), rc = run(c, 2.0, [](double t) { return t; });
        bool same = ra.size() == rb.size(), differ = false;
        for (size_t i = 0; same && i < ra.size(); ++i) same = same_bits(ra[i], rb[i]);
        for (size_t i = 0; i < ra.size(); ++i) differ = differ || ra[i] != rc[i];
        CHECK(same, "same seed: every reading identical bit for bit");
        CHECK(differ, "different seed: different readings");
    }
    CHECK(!refused("baro.noise_pa=2\nbaro.drift_pa_per_sqrt_s=0.5\nbaro.delay_s=0.02\nbaro.ground_pa=100800\n"), "a good file is accepted");
    CHECK(refused("baro.noise_pa=-1\nbaro.drift_pa_per_sqrt_s=0.5\nbaro.delay_s=0.02\nbaro.ground_pa=100800\n"), "negative noise is refused");
    CHECK(refused("baro.noise_pa=2\nbaro.drift_pa_per_sqrt_s=0.5\nbaro.delay_s=5\nbaro.ground_pa=100800\n"), "a delay of 5 s is refused");
    CHECK(refused("baro.noise_pa=2\nbaro.drift_pa_per_sqrt_s=0.5\nbaro.delay_s=0.02\nbaro.ground_pa=5\n"), "a ground pressure of 5 Pa is refused");
    CHECK(refused("baro.noise_pa=2\nbaro.drift_pa_per_sqrt_s=0.5\nbaro.delay_s=0.02\n"), "a missing line is refused");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
