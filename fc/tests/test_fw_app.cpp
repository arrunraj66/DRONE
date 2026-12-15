// test_fw_app: the flight loop as the microcontroller runs it (firmware/app.cpp), checked on the computer (piece 46).
// The processor-specific parts (clock, interrupts, registers) are not here; the made-up sensors and the glue around
// the flight code are.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <new>
#include "check.h"
#include "app.h"

static uint32_t g_fake_cycles = 0;
extern "C" uint32_t fw_cycles(void) { g_fake_cycles += 700; return g_fake_cycles; }      // pretend each step takes 700 cycles

static bool g_counting = false;
static long g_allocs = 0;
void* operator new(std::size_t n) { if (g_counting) ++g_allocs;  if (void* p = std::malloc(n ? n : 1)) return p;  std::abort(); }
void  operator delete(void* p) noexcept { std::free(p); }
void  operator delete(void* p, std::size_t) noexcept { std::free(p); }

int main() {
    std::puts("the flight loop as the board runs it");
    g_counting = true;
    app_init();
    CHECK(g_stats.ticks == 0 && g_stats.step_cycles_min == 0xFFFFFFFFu, "after app_init nothing has run yet");

    for (int k = 0; k < 400 * 10; ++k) app_tick();                       // ten seconds
    g_counting = false;
    const double avg = (double)g_stats.step_cycles_sum / g_stats.ticks;
    std::printf("        (ticks %u, motors %.3f %.3f %.3f %.3f, armed %u, avg %.0f cycles)\n", g_stats.ticks,
                g_stats.motor[0], g_stats.motor[1], g_stats.motor[2], g_stats.motor[3], g_stats.armed, avg);
    CHECK(g_stats.ticks == 4000, "4000 ticks counted for 10 s at 400 Hz");
    CHECK(g_stats.armed == 1, "the drone is armed (as the timing test wants)");
    bool sane = true;  double lo = 1, hi = 0;
    for (int i = 0; i < 4; ++i) { const double m = g_stats.motor[i];  if (!std::isfinite(m) || m < 0 || m > 1) sane = false;  lo = std::fmin(lo, m);  hi = std::fmax(hi, m); }
    CHECK(sane, "the four motor commands are numbers between 0 and 1");
    CHECK(hi - lo < 0.2 && lo > 0.1, "sitting still and level: the four motors are close together and near hover");
    CHECK(g_stats.step_cycles_last == 700 && g_stats.step_cycles_min == 700 && g_stats.step_cycles_max == 700, "the cycle counts are read around the flight step only");
    CHECK(avg == 700.0, "and added up correctly");
    CHECK(g_allocs == 0, "no memory requests while running (init and 4000 steps)");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
