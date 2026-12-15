#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include "check.h"
#include "mag_model.h"
#include "mount_cfg.h"

static const double D2R = 3.14159265358979 / 180.0;
static bool close(Vec3 a, Vec3 b, double tol) {
    return std::fabs(a.x - b.x) < tol && std::fabs(a.y - b.y) < tol && std::fabs(a.z - b.z) < tol;
}
static double len(Vec3 v) { return std::sqrt(dot(v, v)); }
static std::string write_tmp(const char* text) {
    std::string path = "/tmp/test_mag_model_tmp.cfg";
    FILE* f = std::fopen(path.c_str(), "w");  std::fputs(text, f);  std::fclose(f);
    return path;
}
static bool refused(const char* text) {
    try { MagParams::from_cfg(Cfg(write_tmp(text))); } catch (const std::exception&) { return true; }
    return false;
}
// Fresh model, one reading (the first one is due at 10 ms with a 100 Hz chip).
static Vec3 read_once(MagParams p, Quat q, const MagMount& mount = MagMount{}) {
    MagModel m(p, mount, 100, 1);
    m.update(10000, q);
    return m.sample().field_ut;
}

int main() {
    std::puts("simulated compass");
    Cfg sc(SIM_SENSORS_PATH), vc(CFG_PATH);
    MagParams ex = MagParams::from_cfg(sc);          // the example values in the file
    MagParams clean;                                 // a clean chip: no metal, no noise
    clean.horizontal_ut = 30;  clean.inclination_deg = 30;

    { // the files are read
        CHECK(std::fabs(ex.horizontal_ut - 30) < 1e-12 && std::fabs(ex.hard_iron_ut.y + 1.5) < 1e-12, "the example values are read from sim_sensors.cfg");
        CHECK(std::fabs(mag_rate_from_cfg(vc) - 100) < 1e-12, "the chip rate (100 Hz) is read from vehicle.cfg");
        MagMount mm = mag_mount_from_cfg(vc);
        CHECK(close(mm.offset, Vec3{0, 0, 0}, 1e-15) && std::fabs(mm.q_body_from_sensor.w - 1) < 1e-12, "the mount in vehicle.cfg starts as no turn and no offset");
    }
    { // refusing nonsense
        CHECK(refused("mag.horizontal_ut=0\nmag.declination_deg=0\nmag.inclination_deg=30\nmag.noise_ut=0\nmag.hard_iron_x_ut=0\nmag.hard_iron_y_ut=0\nmag.hard_iron_z_ut=0\n"),
              "a field strength of zero is refused");
        CHECK(refused("mag.horizontal_ut=30\nmag.declination_deg=0\nmag.inclination_deg=90\nmag.noise_ut=0\nmag.hard_iron_x_ut=0\nmag.hard_iron_y_ut=0\nmag.hard_iron_z_ut=0\n"),
              "a dip of exactly 90 degrees is refused (no horizontal field left to point north)");
        CHECK(refused("mag.horizontal_ut=30\nmag.declination_deg=0\nmag.inclination_deg=30\nmag.noise_ut=-1\nmag.hard_iron_x_ut=0\nmag.hard_iron_y_ut=0\nmag.hard_iron_z_ut=0\n"),
              "negative noise is refused");
    }
    { // the field seen from the drone
        const double down = 30 * std::tan(30 * D2R);
        Vec3 f0 = read_once(clean, from_euler(0, 0, 0));
        std::printf("        (level, nose north: x %.3f, y %.3f, z %.3f uT)\n", f0.x, f0.y, f0.z);
        CHECK(close(f0, Vec3{30, 0, down}, 1e-9), "nose north and level: the field is forward 30 and down 17.3");
        Vec3 fe = read_once(clean, from_euler(0, 0, 90 * D2R));
        CHECK(close(fe, Vec3{0, -30, down}, 1e-9), "nose east: north is now to the LEFT of the drone (y = -30)");
        Vec3 fs = read_once(clean, from_euler(0, 0, 180 * D2R));
        CHECK(close(fs, Vec3{-30, 0, down}, 1e-9), "nose south: the field is behind the drone");
        MagParams dec = clean;  dec.declination_deg = 90;
        CHECK(close(read_once(dec, from_euler(0, 0, 0)), Vec3{0, 30, down}, 1e-9), "declination 90: magnetic north is true east, so the field points to the right");
        double lo = 1e9, hi = 0;
        for (int i = 0; i < 200; ++i) {
            Quat q = normalized(Quat{std::sin(i * 1.3) + 1.5, std::cos(i * 0.7), std::sin(i * 2.1), std::cos(i * 3.3)});
            double l = len(read_once(clean, q));  lo = std::fmin(lo, l);  hi = std::fmax(hi, l);
        }
        CHECK(hi - lo < 1e-9 && std::fabs(hi - len(Vec3{30, 0, down})) < 1e-9, "turning the drone any way never changes the STRENGTH of the field (200 attitudes)");
    }
    { // mount turn and metal
        MagMount turned;  turned.q_body_from_sensor = from_euler(0, 0, 90 * D2R);          // chip turned 90 degrees about z
        Quat q = from_euler(10 * D2R, -20 * D2R, 40 * D2R);
        Vec3 truth = read_once(clean, q);                                                   // field in body axes (no mount)
        Vec3 raw   = read_once(clean, q, turned);
        CHECK(!close(raw, truth, 0.5), "a turned chip reports different numbers than the body axes");
        CHECK(close(turned.to_body(raw), truth, 1e-9), "...but the mount turns them back: the flight side sees the body-axes field again");
        MagParams metal = clean;  metal.hard_iron_ut = {2, -1.5, 3};
        Vec3 raw2 = read_once(metal, q, turned);
        CHECK(close(raw2 - raw, Vec3{2, -1.5, 3}, 1e-9), "metal on the drone adds a constant to the raw reading (in chip axes)");
        CHECK(!close(turned.to_body(raw2), truth, 0.5), "without calibration the flight side sees the wrong field");
        MagMount calibrated = turned;  calibrated.offset = {2, -1.5, 3};
        CHECK(close(calibrated.to_body(raw2), truth, 1e-9), "with the offset from calibration in vehicle.cfg the error is gone");
    }
    { // noise, rate, seed
        MagParams noisy = clean;  noisy.noise_ut = 0.3;
        MagModel m(noisy, MagMount{}, 100, 7);
        int news = 0;  std::vector<double> ex_samples;
        for (uint64_t t = 2500; t <= 10000000; t += 2500)                  // 10 s at 400 Hz
            if (m.update(t, from_euler(0, 0, 0))) { ++news;  ex_samples.push_back(m.sample().field_ut.x - 30); }
        double mean = 0;  for (double v : ex_samples) mean += v;  mean /= ex_samples.size();
        double q = 0;  for (double v : ex_samples) q += (v - mean) * (v - mean);
        const double sd = std::sqrt(q / (ex_samples.size() - 1));
        std::printf("        (10 s at 400 Hz ticks: %d new readings, noise mean %.4f, spread %.4f uT)\n", news, mean, sd);
        CHECK(news == 1000, "100 new readings per second (1000 in 10 s)");
        CHECK(std::fabs(sd - 0.3) < 0.03 && std::fabs(mean) < 0.03, "the noise has the spread set in the file (within 10 %) and no bias");
        MagModel a(noisy, MagMount{}, 100, 7), b(noisy, MagMount{}, 100, 7), c(noisy, MagMount{}, 100, 8);
        a.update(10000, from_euler(0, 0, 0));  b.update(10000, from_euler(0, 0, 0));  c.update(10000, from_euler(0, 0, 0));
        CHECK(std::memcmp(&a.sample().field_ut, &b.sample().field_ut, sizeof(Vec3)) == 0, "same seed gives exactly the same reading");
        CHECK(std::memcmp(&a.sample().field_ut, &c.sample().field_ut, sizeof(Vec3)) != 0, "another seed gives another reading");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
