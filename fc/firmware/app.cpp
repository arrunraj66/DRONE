// app.cpp: the flight code on a microcontroller, with made-up sensors for now (piece 46).
#include "app.h"
#include <new>
#include "board.h"
#include "flight.h"
#include "hal.h"

volatile FwStats g_stats;
#if defined(__arm__)                     // no heap on the board: keeps free() and malloc() out, so it links
void operator delete(void*) noexcept {}
void operator delete(void*, unsigned int) noexcept {}
#endif

namespace {

// A drone sitting still on a table, as a HAL. Real drivers replace these functions one at a time.
class HalBoard : public Hal {
public:
    uint64_t now_us() const override { return t_us_; }
    ImuSample read_imu() override {
        ImuSample s;  s.t_us = t_us_;  s.valid = true;
        s.accel = {0, 0, -9.80665};                 // level and still: the chip feels 1 g upwards (body z points down)
        return s;
    }
    BaroSample read_baro() override {
        if (t_us_ >= next_baro_us_) { next_baro_us_ = t_us_ + 20000;  baro_.t_us = t_us_;  baro_.pressure_pa = 101325.0;  baro_.valid = true; }
        return baro_;
    }
    MagSample read_mag() override {
        if (t_us_ >= next_mag_us_) { next_mag_us_ = t_us_ + 10000;  mag_.t_us = t_us_;  mag_.field_ut = {22.0, 0.0, 42.0};  mag_.valid = true; }
        return mag_;
    }
    GpsSample read_gps() override {
        if (t_us_ >= next_gps_us_) {
            next_gps_us_ = t_us_ + 100000;  gps_.t_us = t_us_;  gps_.lat_deg = 47.397;  gps_.lon_deg = 8.545;  gps_.alt_m = 488.0;
            gps_.fix_type = 3;  gps_.satellites = 12;  gps_.valid = true;
        }
        return gps_;
    }
    void write_motors(const MotorCommand& m) override { for (int i = 0; i < 4; ++i) motor_[i] = m.u[i]; }
    void advance() { t_us_ += 1000000u / BOARD_LOOP_HZ; }
    double motor(int i) const { return motor_[i]; }
private:
    uint64_t t_us_ = 0, next_baro_us_ = 0, next_mag_us_ = 0, next_gps_us_ = 0;
    BaroSample baro_;  MagSample mag_;  GpsSample gps_;
    double motor_[4] = {0, 0, 0, 0};
};

// The flight object is big; it lives in ordinary static memory, made in place (no heap).
alignas(Flight) unsigned char g_flight_mem[sizeof(Flight)];
alignas(HalBoard) unsigned char g_hal_mem[sizeof(HalBoard)];
Flight*   g_flight = nullptr;
HalBoard* g_hal = nullptr;

}  // namespace

extern "C" void app_init(void) {
    Params p;
    p.hover_throttle = BOARD_HOVER_THROTTLE;      // a stand-in; the mixer table keeps its standard X-quad default
    p.start_armed = true;                         // for the timing test the loop runs the whole armed path
    g_hal = new (g_hal_mem) HalBoard();
    g_flight = new (g_flight_mem) Flight(p);
    g_stats.step_cycles_min = 0xFFFFFFFFu;
}

extern "C" void app_tick(void) {
    g_hal->advance();
    g_flight->set_attitude_target(BOARD_HOVER_THROTTLE, 0, 0, 0);
    const uint32_t c0 = fw_cycles();
    g_flight->step(*g_hal);
    const uint32_t dt = fw_cycles() - c0;
    g_stats.step_cycles_last = dt;
    if (dt < g_stats.step_cycles_min) g_stats.step_cycles_min = dt;
    if (dt > g_stats.step_cycles_max) g_stats.step_cycles_max = dt;
    g_stats.step_cycles_sum += dt;
    for (int i = 0; i < 4; ++i) g_stats.motor[i] = (float)g_hal->motor(i);
    g_stats.armed = g_flight->armed() ? 1u : 0u;
    g_stats.ticks = g_stats.ticks + 1u;
}
