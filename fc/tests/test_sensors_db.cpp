// test_sensors_db: the sensor catalogue (piece 59b). Checks the files read cleanly, nothing is invented, and the unit helpers are right.
#include <cmath>
#include <set>
#include <string>
#include "check.h"
#include "sensors_db.h"

static bool unique_ids_with_source(const parts::Table& t) {
    std::set<std::string> ids;
    for (size_t r = 0; r < t.rows.size(); ++r)
        if (!ids.insert(t.rows[r][0]).second || t.str(r, "source").empty() || t.str(r, "tag").empty()) return false;
    return true;
}

int main() {
    std::puts("sensor catalogue (IMU, barometer, magnetometer, others)");
    parts::SensorDb db;
    CHECK(db.load(PARTS_DIR), "the four files read without an error");
    if (!db.error.empty()) std::printf("        %s\n", db.error.c_str());
    CHECK(db.imus.rows.size() >= 10, "at least 10 IMU chips");
    CHECK(db.baros.rows.size() >= 8, "at least 8 barometers");
    CHECK(db.mags.rows.size() >= 9, "at least 9 magnetometers");
    CHECK(db.others.rows.size() >= 13, "at least 13 other sensors");
    CHECK(unique_ids_with_source(db.imus) && unique_ids_with_source(db.baros) && unique_ids_with_source(db.mags) && unique_ids_with_source(db.others),
          "every row has its own id, a tag and a source");

    // sanity of what is filled in
    bool bad = false;
    for (size_t r = 0; r < db.imus.rows.size(); ++r) {
        double g = db.imus.val(r, "gyro_noise_mdps"), a = db.imus.val(r, "accel_noise_ug");
        if ((parts::known(g) && (g < 1 || g > 100)) || (parts::known(a) && (a < 20 || a > 1000))) bad = true;
    }
    CHECK(!bad, "IMU noise values are in a believable range (gyro 1-100 mdps, accel 20-1000 ug)");
    bad = false;
    for (size_t r = 0; r < db.baros.rows.size(); ++r) {
        double lo = db.baros.val(r, "p_min_hpa"), hi = db.baros.val(r, "p_max_hpa");
        if (parts::known(lo) != parts::known(hi) || (parts::known(lo) && !(lo < hi && lo >= 200 && hi <= 1300))) bad = true;
    }
    CHECK(!bad, "every barometer range is a pair, lowest below highest, inside 200-1300 hPa");
    bad = false;
    for (size_t r = 0; r < db.mags.rows.size(); ++r) {
        double xy = db.mags.val(r, "range_xy_ut");
        if (parts::known(xy) && xy < 100) bad = true;   // must at least cover Earth's field with room
    }
    CHECK(!bad, "every known compass range covers Earth's field (at least 100 uT)");
    int gnss = 0, ranger = 0, flow = 0, thermal = 0, airspeed = 0;
    for (size_t r = 0; r < db.others.rows.size(); ++r) {
        std::string k = db.others.str(r, "kind");
        gnss += (k == "gnss");  ranger += (k == "rangefinder");  flow += (k == "flow");  thermal += (k == "thermal");  airspeed += (k == "airspeed");
    }
    std::printf("        others: gnss %d, rangefinder %d, flow %d, thermal %d, airspeed %d\n", gnss, ranger, flow, thermal, airspeed);
    CHECK(gnss >= 3 && ranger >= 4 && flow >= 1 && thermal >= 2 && airspeed >= 1, "the other sensors cover GNSS, rangefinders, flow, thermal and airspeed");

    // numbers we read ourselves
    int i42 = db.imus.find("tdk_icm42688p"), b88 = db.imus.find("bosch_bmi088");
    CHECK(i42 >= 0 && b88 >= 0, "ICM-42688-P and BMI088 are listed");
    if (i42 >= 0 && b88 >= 0) {
        double g42 = db.imus.val((size_t)i42, "gyro_noise_mdps"), g88 = db.imus.val((size_t)b88, "gyro_noise_mdps");
        CHECK(g42 == 2.8 && g88 == 14, "gyro noise: 2.8 mdps/rtHz (ICM-42688-P) and 14 mdps/rtHz (BMI088)");
        CHECK(std::fabs(g88 / g42 - 5.0) < 1e-9, "...so the BMI088 gyro is 5 times noisier per root-Hz");
        CHECK(std::fabs(parts::gyro_noise_rad_s_rthz(g42) - 4.887e-5) < 1e-8, "2.8 mdps/rtHz = 4.887e-5 rad/s/rtHz");
        CHECK(std::fabs(parts::rms_from_density(g42, 100) - 28.0) < 1e-9, "...and 28 mdps rms seen at 100 Hz bandwidth");
        CHECK(std::fabs(parts::accel_noise_mps2_rthz(db.imus.val((size_t)i42, "accel_noise_ug")) - 6.8646e-4) < 1e-7, "70 ug/rtHz = 6.8646e-4 m/s2/rtHz");
    }
    int p390 = db.baros.find("bosch_bmp390");
    CHECK(p390 >= 0 && db.baros.val((size_t)p390, "rel_acc_pa") == 3, "BMP390 relative accuracy is 3 Pa");
    CHECK(p390 >= 0 && std::fabs(parts::pascal_to_metres(db.baros.val((size_t)p390, "rel_acc_pa")) - 0.2498) < 0.002, "...which is about 0.25 m of height (the Bosch page says 25 cm)");
    int ms = db.baros.find("te_ms5611");
    CHECK(ms >= 0 && !parts::known(db.baros.val((size_t)ms, "p_max_hpa")), "MS5611 range is empty here, so it reads as unknown (its numbers live in baro/ms5611.cfg)");
    int ist = db.mags.find("isentek_ist8310");
    CHECK(ist >= 0 && db.mags.val((size_t)ist, "range_xy_ut") == 1600 && db.mags.val((size_t)ist, "range_z_ut") == 2500, "IST8310 range is +-1600 uT on X/Y and +-2500 uT on Z");

    parts::SensorDb bad_db;
    CHECK(!bad_db.load("/nonexistent/folder") && !bad_db.error.empty(), "a missing folder gives an error message");

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
