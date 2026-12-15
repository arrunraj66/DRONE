#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include "check.h"
#include "gps_model.h"

static bool close(Vec3 a, Vec3 b, double tol) {
    return std::fabs(a.x - b.x) < tol && std::fabs(a.y - b.y) < tol && std::fabs(a.z - b.z) < tol;
}
static std::string write_tmp(const char* text) {
    std::string path = "/tmp/test_gps_model_tmp.cfg";
    FILE* f = std::fopen(path.c_str(), "w");  std::fputs(text, f);  std::fclose(f);
    return path;
}
// A complete good file with ONE line changed, to check that bad values are refused.
static bool refused_with(const char* key, const char* bad_value) {
    const char* keys[] = {"gps.origin_lat_deg", "gps.origin_lon_deg", "gps.origin_alt_m", "gps.pos_noise_h_m", "gps.pos_noise_v_m", "gps.vel_noise_ms",
                          "gps.drift_m_per_sqrt_s", "gps.delay_s", "gps.fix_after_s", "gps.satellites"};
    const char* vals[] = {"47.4", "8.5", "488", "0.4", "0.8", "0.05", "0.02", "0.15", "5", "12"};
    std::string t;
    for (int i = 0; i < 10; ++i) t += std::string(keys[i]) + " = " + (std::strcmp(keys[i], key) == 0 ? bad_value : vals[i]) + "\n";
    try { GpsParams::from_cfg(Cfg(write_tmp(t.c_str()))); } catch (const std::exception&) { return true; }
    return false;
}
static double stddev(const std::vector<double>& v) {
    double m = 0;  for (double x : v) m += x;  m /= v.size();
    double q = 0;  for (double x : v) q += (x - m) * (x - m);
    return std::sqrt(q / (v.size() - 1));
}
// A perfect-looking receiver (no noise, no delay, fix at once) for the clean checks.
static GpsParams perfect(const GpsParams& base) {
    GpsParams p;  p.origin = base.origin;  p.satellites = base.satellites;  return p;
}
// Runs a model at 400 Hz (2500 us ticks) for `seconds`; pos(t) and vel(t) give the truth. Calls on_fix for each NEW fix.
template <class P, class V, class F> static int run(GpsModel& m, double seconds, P pos, V vel, F on_fix) {
    int news = 0;
    for (uint64_t t = 2500; (double)t * 1e-6 <= seconds + 1e-9; t += 2500) {
        const double ts = (double)t * 1e-6;
        if (m.update(t, pos(ts), vel(ts))) { ++news;  on_fix(ts, m.sample()); }
    }
    return news;
}

int main() {
    std::puts("simulated GPS and the earth-to-metres maths");
    Cfg sc(SIM_SENSORS_PATH), vc(CFG_PATH);
    GpsParams ex = GpsParams::from_cfg(sc);
    const geo::Origin& o = ex.origin;

    { // the files are read
        CHECK(std::fabs(ex.pos_noise_h_m - 0.4) < 1e-12 && std::fabs(o.lat_deg - 47.397) < 1e-12 && ex.satellites == 12, "the example values are read from sim_sensors.cfg");
        CHECK(std::fabs(gps_rate_from_cfg(vc) - 10) < 1e-12, "the receiver rate (10 Hz) is read from vehicle.cfg");
        CHECK(refused_with("gps.origin_lat_deg", "91") && refused_with("gps.pos_noise_h_m", "-1") && refused_with("gps.delay_s", "3") && refused_with("gps.satellites", "2"),
              "a latitude of 91, negative noise, a 3 s delay and 2 satellites are each refused");
    }
    { // the earth maths
        double npd, epd;  geo::metres_per_degree(o.lat_deg, npd, epd);
        std::printf("        (at latitude %.3f: one degree is %.1f m north and %.1f m east)\n", o.lat_deg, npd, epd);
        // a second, independent way: the well-known series formulas for the length of a degree (written from memory)
        const double ph = o.lat_deg * geo::PI / 180.0;
        const double ref_n = 111132.92 - 559.82 * std::cos(2 * ph) + 1.175 * std::cos(4 * ph) - 0.0023 * std::cos(6 * ph);
        const double ref_e = 111412.84 * std::cos(ph) - 93.5 * std::cos(3 * ph) + 0.118 * std::cos(5 * ph);
        std::printf("        (series formulas: %.1f m north, %.1f m east)\n", ref_n, ref_e);
        CHECK(std::fabs(npd - ref_n) < 1.0 && std::fabs(epd - ref_e) < 1.0, "metres per degree agree within 1 m with the usual series formulas (one degree is about 111.2 km north and 75.5 km east here)");
        double worst = 0;
        for (int i = 0; i < 200; ++i) {
            Vec3 p{500 * std::sin(i * 1.7), 500 * std::cos(i * 2.3), -100 * std::sin(i * 0.9)};
            double lat, lon, alt;  geo::from_local(p, o, lat, lon, alt);
            Vec3 back = geo::to_local(lat, lon, alt, o);
            worst = std::fmax(worst, std::fabs(back.x - p.x) + std::fabs(back.y - p.y) + std::fabs(back.z - p.z));
        }
        CHECK(worst < 1e-6, "metres to degrees and back returns the same place (200 places within 500 m, error under 1 micrometre)");
        double lat, lon, alt;  geo::from_local({0, 0, -10}, o, lat, lon, alt);
        CHECK(std::fabs(lat - o.lat_deg) < 1e-12 && std::fabs(alt - (o.alt_m + 10)) < 1e-9, "10 m up (z = -10) is 10 m higher above sea level");
    }
    { // a perfect receiver
        GpsModel m(perfect(ex), 10, 1);
        GpsSample last;
        run(m, 1.0, [](double) { return Vec3{100, -50, -20}; }, [](double) { return Vec3{3, 0, -1}; }, [&](double, const GpsSample& s) { last = s; });
        Vec3 back = geo::to_local(last.lat_deg, last.lon_deg, last.alt_m, o);
        CHECK(last.fix_type == 3 && close(back, Vec3{100, -50, -20}, 1e-6) && close(last.vel_ned, Vec3{3, 0, -1}, 1e-12), "a perfect receiver gives exactly the true position and speed");
    }
    { // rate
        GpsModel m(perfect(ex), 10, 1);
        int news = run(m, 10.0, [](double) { return Vec3{}; }, [](double) { return Vec3{}; }, [](double, const GpsSample&) {});
        CHECK(news == 100, "10 new fixes per second (100 in 10 s of 400 Hz ticks)");
    }
    { // no fix at the start
        GpsParams p = perfect(ex);  p.fix_after_s = 5.0;  p.satellites = 12;
        GpsModel m(p, 10, 1);
        int early_fix = 0, late_nofix = 0, early_n = 0, late_n = 0;
        run(m, 8.0, [](double) { return Vec3{10, 0, 0}; }, [](double) { return Vec3{}; }, [&](double t, const GpsSample& s) {
            if (t < 4.9) { ++early_n;  if (s.fix_type != 0 || s.satellites != 0) ++early_fix; }
            if (t > 5.2) { ++late_n;   if (s.fix_type != 3 || s.satellites != 12) ++late_nofix; } });
        std::printf("        (before 4.9 s: %d messages with no fix; after 5.2 s: %d messages with a fix)\n", early_n, late_n);
        CHECK(early_n > 0 && late_n > 0 && early_fix == 0 && late_nofix == 0, "no fix and no satellites for the first 5 s, then a 3D fix with 12 satellites");
    }
    { // delay: moving north at 5 m/s, 0.15 s delay -> the fix is 0.75 m behind
        GpsParams p = perfect(ex);  p.delay_s = 0.15;
        GpsModel m(p, 10, 1);
        double behind = 0;
        run(m, 3.0, [](double t) { return Vec3{5 * t, 0, 0}; }, [](double) { return Vec3{5, 0, 0}; }, [&](double t, const GpsSample& s) {
            if (t > 2.0) behind = 5 * t - geo::to_local(s.lat_deg, s.lon_deg, s.alt_m, o).x; });
        std::printf("        (moving at 5 m/s with a 0.15 s delay: the fix is %.3f m behind the truth)\n", behind);
        CHECK(std::fabs(behind - 0.75) < 1e-6, "with a 0.15 s delay at 5 m/s the fix is 0.75 m behind");
    }
    { // noise
        GpsParams p = perfect(ex);  p.pos_noise_h_m = 0.4;  p.pos_noise_v_m = 0.8;  p.vel_noise_ms = 0.05;
        GpsModel m(p, 10, 3);
        std::vector<double> n, e, d, vn;
        run(m, 1000.0, [](double) { return Vec3{}; }, [](double) { return Vec3{}; }, [&](double, const GpsSample& s) {
            Vec3 b = geo::to_local(s.lat_deg, s.lon_deg, s.alt_m, o);  n.push_back(b.x);  e.push_back(b.y);  d.push_back(b.z);  vn.push_back(s.vel_ned.x); });
        const double sn = stddev(n), se = stddev(e), sd = stddev(d), sv = stddev(vn);
        std::printf("        (%zu fixes: spread north %.3f, east %.3f, down %.3f m, speed %.4f m/s)\n", n.size(), sn, se, sd, sv);
        CHECK(std::fabs(sn - 0.4) < 0.02 && std::fabs(se - 0.4) < 0.02 && std::fabs(sd - 0.8) < 0.04 && std::fabs(sv - 0.05) < 0.003, "the measured spreads match the file (within 5 %): 0.4, 0.4, 0.8 m and 0.05 m/s");
    }
    { // slow wander: spread after 100 s over many receivers is sigma * sqrt(100)
        std::vector<double> ends;
        for (int k = 0; k < 150; ++k) {
            GpsParams p = perfect(ex);  p.drift_m_per_sqrt_s = 0.02;
            GpsModel m(p, 10, 1000 + k);
            run(m, 100.0, [](double) { return Vec3{}; }, [](double) { return Vec3{}; }, [](double, const GpsSample&) {});
            ends.push_back(m.drift_m().x);
        }
        const double s = stddev(ends);
        std::printf("        (wander after 100 s over 150 receivers: spread %.3f m, expected %.3f m)\n", s, 0.02 * std::sqrt(100.0));
        CHECK(std::fabs(s - 0.2) < 0.03, "the slow wander grows like the square root of time: 0.2 m after 100 s (within 15 %)");
    }
    { // repeatability
        GpsParams p = ex;
        GpsModel a(p, 10, 7), b(p, 10, 7), c(p, 10, 8);
        auto still = [](double) { return Vec3{}; };
        run(a, 6.0, still, still, [](double, const GpsSample&) {});  run(b, 6.0, still, still, [](double, const GpsSample&) {});  run(c, 6.0, still, still, [](double, const GpsSample&) {});
        CHECK(std::memcmp(&a.sample().lat_deg, &b.sample().lat_deg, sizeof(double)) == 0 && std::memcmp(&a.sample().alt_m, &b.sample().alt_m, sizeof(double)) == 0, "same seed gives exactly the same fix");
        CHECK(std::memcmp(&a.sample().lat_deg, &c.sample().lat_deg, sizeof(double)) != 0, "another seed gives another fix");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
