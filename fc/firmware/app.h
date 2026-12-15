// app.h: the flight code wrapped for a microcontroller (piece 46).
// app_init() once, then app_tick() 400 times a second. No hardware is touched in here, so the same file also runs
// on the computer (tests/test_fw_app.cpp). For now the sensors are made up (a drone sitting still), which is
// enough to time the whole flight loop. Real drivers replace HalBoard one sensor at a time.
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// What the loop has been doing. Read it with the debugger (print g_stats) or, later, send it over the link.
struct FwStats {
    uint32_t ticks;              // flight steps run so far
    uint32_t missed;             // ticks that came while the previous step was still running (should stay 0)
    uint32_t step_cycles_last;   // processor cycles the last flight step took
    uint32_t step_cycles_min;
    uint32_t step_cycles_max;    // the slowest one so far: this must stay well under cycles-per-tick
    uint64_t step_cycles_sum;    // divide by ticks for the average
    float    motor[4];           // the last motor commands, 0..1
    uint32_t armed;
};
extern volatile struct FwStats g_stats;

uint32_t fw_cycles(void);        // provided by the platform: a free-running cycle counter

void app_init(void);
void app_tick(void);             // one flight step (called once per tick)

#ifdef __cplusplus
}
#endif
