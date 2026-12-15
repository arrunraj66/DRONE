// main.cpp: start the processor's heartbeat and run the flight loop (piece 46).
// Uses only the processor at its power-on settings (64 MHz internal clock): no drivers yet.
#include <stdint.h>
#include "app.h"
#include "board.h"
#include "h7_regs.h"

static volatile uint32_t g_beat = 0;                // counts SysTick beats, 400 a second

extern "C" void SysTick_Handler(void) { g_beat = g_beat + 1u; }

extern "C" uint32_t fw_cycles(void) { return DWT_CYCCNT; }

static void wait_for_interrupt() {
#if defined(__arm__)
    __asm volatile("wfi");
#endif
}

static void start_cycle_counter() {
    DEMCR |= (1u << 24);                            // TRCENA: let the debug unit run
    DWT_LAR = 0xC5ACCE55u;                          // unlock key (needed on the Cortex-M7)
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1u;                                 // CYCCNTENA
}

static void start_beat() {
    SYST_RVR = BOARD_SYSCLK_HZ / BOARD_LOOP_HZ - 1u;
    SYST_CVR = 0;
    SYST_CSR = 7u;                                  // enable, interrupt on, clocked by the processor
}

#if BOARD_LED_ENABLED
static void led_start() {
    RCC_AHB4ENR |= 1u << (BOARD_LED_PORT - 'A');
    (void)RCC_AHB4ENR;                              // read back: the clock needs a moment before the port answers
    GPIO_MODER(BOARD_LED_PORT) = (GPIO_MODER(BOARD_LED_PORT) & ~(3u << (2 * BOARD_LED_PIN))) | (1u << (2 * BOARD_LED_PIN));   // output
}
static void led_toggle() {
    const uint32_t bit = 1u << BOARD_LED_PIN;
    GPIO_BSRR(BOARD_LED_PORT) = (GPIO_ODR(BOARD_LED_PORT) & bit) ? (bit << 16) : bit;
}
#endif

int main(void) {
    start_cycle_counter();
    app_init();
#if BOARD_LED_ENABLED
    led_start();
#endif
    start_beat();

    uint32_t done = g_beat;
    for (;;) {
        uint32_t now = g_beat;
        while (now == done) { wait_for_interrupt();  now = g_beat; }     // sleep until the next beat
        if (now - done > 1u) g_stats.missed = g_stats.missed + (now - done - 1u);   // a beat went by while we were busy
        done = now;
        app_tick();
#if BOARD_LED_ENABLED
        if (done % (BOARD_LOOP_HZ / 2u) == 0) led_toggle();               // blink: on half a second, off half a second
#endif
    }
}
