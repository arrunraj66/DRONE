// show_imu: shows what YOUR IMU numbers do. The drone sits still on a bench for 10 s (level, not moving) while the simulated
// gyro and accelerometer measure it, and then it says what those errors would do to a flight code that trusts the readings.
// Usage: show_imu [--vehicle path] [--sim path] [--seed n] [--csv file]
// The numbers come from your two config files (imu.* in sim_sensors.cfg, loop.rate_hz in vehicle.cfg). Nothing in them is changed.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include "sensors.h"
#include "cfg.h"

struct Row { double t; Vec3 gyro, accel; };

int main(int argc, char** argv) {
    std::string vehicle = "config/vehicle.cfg", sim = "config/sim_sensors.cfg", csv;
    long seed_override = -1;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--vehicle" && i + 1 < argc) vehicle = argv[++i];
        else if (a == "--sim" && i + 1 < argc) sim = argv[++i];
        else if (a == "--seed" && i + 1 < argc) seed_override = std::atol(argv[++i]);
        else if (a == "--csv" && i + 1 < argc) csv = argv[++i];
        else { std::puts("usage: show_imu [--vehicle path] [--sim path] [--seed n] [--csv file]"); return 2; }
    }
    try {
        Cfg vc(vehicle), sc(sim);
        const SensorParams sp = SensorParams::from_cfg(sc);
        const double loop_hz = vc.num("loop.rate_hz");
        if (!(loop_hz >= 50 && loop_hz <= 2000)) throw std::runtime_error("loop.rate_hz must be between 50 and 2000");
        const uint64_t seed = seed_override >= 0 ? (uint64_t)seed_override : seed_from_cfg(sc);
        const double R2D = 180.0 / 3.14159265358979, G = 9.80665, dt = 1.0 / loop_hz, SECONDS = 10.0;
        const double bw = loop_hz / 2;                                         // the highest frequency a loop at this rate can see

        std::printf("show_imu: what your IMU numbers do (files: %s, %s)\n", vehicle.c_str(), sim.c_str());
        std::printf("  samples per second %.0f   gyro noise %.5f rad/s (%.4f dps) per sample = %.2f mdps/sqrt(Hz) if the band is %.0f Hz\n",
                    loop_hz, sp.gyro_noise, sp.gyro_noise * R2D, sp.gyro_noise * R2D * 1000 / std::sqrt(bw), bw);
        std::printf("  accel noise %.5f m/s2 per sample = %.0f ug/sqrt(Hz) if the band is %.0f Hz\n", sp.accel_noise, sp.accel_noise / G * 1e6 / std::sqrt(bw), bw);
        std::printf("  constant offsets picked for this run (size of the spread): gyro %.4f rad/s (%.3f dps), accel %.4f m/s2 (%.1f mg)\n",
                    sp.gyro_bias_sigma, sp.gyro_bias_sigma * R2D, sp.accel_bias_sigma, sp.accel_bias_sigma / G * 1000);
        std::printf("  The drone sits still and level for %.0f s: the true gyro is 0 and the true accelerometer is 0, 0, -9.80665 (gravity).\n\n", SECONDS);

        ImuModel chip(sp, seed);
        std::vector<Row> rows;
        const long n = (long)std::llround(SECONDS * loop_hz);
        const Vec3 truth_gyro{0, 0, 0}, truth_accel{0, 0, -G};
        for (long i = 1; i <= n; ++i) rows.push_back({i * dt, chip.gyro(truth_gyro), chip.accel(truth_accel)});

        // averages and spread
        Vec3 gm{0, 0, 0}, am{0, 0, 0};
        for (const auto& r : rows) { gm = gm + r.gyro;  am = am + r.accel; }
        gm = gm * (1.0 / n);  am = am * (1.0 / n);
        double gv = 0, av = 0;
        for (const auto& r : rows) {
            const Vec3 g = r.gyro - gm, a = r.accel - am;
            gv += g.x * g.x + g.y * g.y + g.z * g.z;  av += a.x * a.x + a.y * a.y + a.z * a.z;
        }
        const double gstd = std::sqrt(gv / (3.0 * (n - 1))), astd = std::sqrt(av / (3.0 * (n - 1)));

        // what a flight code that integrates the gyro would think after 10 s: the angle it believes the drone has turned
        Vec3 angle{0, 0, 0};
        for (const auto& r : rows) angle = angle + r.gyro * dt;
        const double drift_deg = std::max({std::fabs(angle.x), std::fabs(angle.y), std::fabs(angle.z)}) * R2D;
        const double arw_deg = sp.gyro_noise * std::sqrt(dt * SECONDS) * R2D;       // what the random noise alone adds (one standard deviation)
        const double tilt_deg = std::atan2(std::hypot(am.x, am.y), -am.z) * R2D;     // how far "down" looks tilted if the accelerometer is trusted alone

        std::printf("  second   gyro x,y,z (rad/s)                      accel x,y,z (m/s2)\n");
        for (long i = 0; i < n; i += (long)loop_hz)
            std::printf("  %6.2f   %9.5f %9.5f %9.5f      %9.4f %9.4f %9.4f\n", rows[i].t, rows[i].gyro.x, rows[i].gyro.y, rows[i].gyro.z, rows[i].accel.x, rows[i].accel.y, rows[i].accel.z);

        std::printf("\nWhat to read from this:\n");
        std::printf("  gyro: average %.5f, %.5f, %.5f rad/s (the constant offset); noise %.5f rad/s per sample (you asked for %.5f)\n", gm.x, gm.y, gm.z, gstd, sp.gyro_noise);
        std::printf("  accel: average %.4f, %.4f, %.4f m/s2 (gravity is -9.80665 on z); noise %.4f m/s2 per sample (you asked for %.4f)\n", am.x, am.y, am.z, astd, sp.accel_noise);
        std::printf("  A flight code that only integrates the gyro would think the drone turned by %.3f deg in %.0f s while it sat still\n", drift_deg, SECONDS);
        std::printf("     (the constant offset gives the biggest part; random noise alone would add about %.3f deg, one standard deviation).\n", arw_deg);
        std::printf("  An accelerometer used alone would make \"down\" look tilted by %.2f deg (offset on x and y divided by gravity).\n", tilt_deg);
        std::printf("RESULT gyro_std=%.8f accel_std=%.8f gyro_mean_x=%.8f gyro_mean_y=%.8f gyro_mean_z=%.8f accel_mean_x=%.8f accel_mean_y=%.8f accel_mean_z=%.8f drift_deg=%.6f tilt_deg=%.6f samples=%ld\n",
                    gstd, astd, gm.x, gm.y, gm.z, am.x, am.y, am.z, drift_deg, tilt_deg, n);

        if (!csv.empty()) {
            FILE* f = std::fopen(csv.c_str(), "w");
            if (!f) { std::printf("ERROR   cannot write %s\n", csv.c_str()); return 1; }
            std::fprintf(f, "time_s,gyro_x_rads,gyro_y_rads,gyro_z_rads,accel_x_ms2,accel_y_ms2,accel_z_ms2\n");
            for (const auto& r : rows) std::fprintf(f, "%.5f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f\n", r.t, r.gyro.x, r.gyro.y, r.gyro.z, r.accel.x, r.accel.y, r.accel.z);
            std::fclose(f);  std::printf("wrote %s\n", csv.c_str());
        }
        return 0;
    } catch (const std::exception& e) { std::printf("ERROR   %s\n", e.what()); return 1; }
}
