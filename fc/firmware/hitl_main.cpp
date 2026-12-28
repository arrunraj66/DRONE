// hitl_main.cpp: HITL firmware for STM32H753. Link: USART3, PD8 = TX, PD9 = RX, 921600 baud.
// (Nucleo-H753ZI: that is the USB serial port of the ST-Link. Cube-style board: TELEM2.)
// NO motor pin is ever set up here: the motor numbers only travel back to the PC.
// Since batch 3 the board can also answer the ground station itself (MAVLink). That code uses a little memory on
// demand, so this HITL build has a small heap in the big RAM. The flight code itself still asks for none.
#include <stdint.h>
#include <stdlib.h>
#include "h7_regs.h"
#include "hitl_app.h"

#define RCC_APB1LENR  REG32(0x58024400u + 0xE8u)
#define U3(off)       REG32(0x40004800u + (off))
#define GPIOD_AFRH    REG32(GPIO_BASE('D') + 0x24u)
constexpr uint32_t CLOCK_HZ = 64000000u, BAUD = 921600u;

alignas(HitlApp) static unsigned char g_mem[sizeof(HitlApp)];   // no heap, and never destroyed
extern "C" uint32_t cycle_count(void) { return DWT_CYCCNT; }

// A 64 KB heap for the MAVLink code (its message queue and text), in the AXI SRAM, which nothing else uses.
__attribute__((section(".axi_sram"), aligned(8))) static char g_heap[64 * 1024];
extern "C" void* _sbrk(int n) {
    static int used = 0;
    if (used + n > (int)sizeof g_heap || used + n < 0) return (void*)-1;
    char* at = g_heap + used;  used += n;  return at;
}
// plain new and delete, without the C++ library's error reporting (it would add a lot of code)
void* operator new(size_t n) { void* p = malloc(n ? n : 1);  while (!p) {}  return p; }
void* operator new[](size_t n) { return operator new(n); }
void operator delete(void* p) noexcept { free(p); }
void operator delete[](void* p) noexcept { free(p); }
void operator delete(void* p, unsigned int) noexcept { free(p); }
void operator delete[](void* p, unsigned int) noexcept { free(p); }

static void speed_up() {                                   // instruction cache on, and the cycle counter
    __asm volatile("dsb\n isb");
    REG32(0xE000EF50u) = 0;                                // throw away anything old in the cache
    __asm volatile("dsb\n isb");
    REG32(0xE000ED14u) |= 1u << 17;
    __asm volatile("dsb\n isb");
    DEMCR |= 1u << 24;  DWT_LAR = 0xC5ACCE55u;  DWT_CYCCNT = 0;  DWT_CTRL |= 1u;
}
static void uart_start() {
    RCC_AHB4ENR |= 1u << 3;                                // GPIOD clock
    RCC_APB1LENR |= 1u << 18;                              // USART3 clock
    (void)RCC_APB1LENR;
    GPIO_MODER('D') = (GPIO_MODER('D') & ~(0xFu << 16)) | (0xAu << 16);   // PD8, PD9: alternate function
    GPIOD_AFRH = (GPIOD_AFRH & ~0xFFu) | 0x77u;            // AF7 = USART3
    U3(0x0C) = (CLOCK_HZ + BAUD / 2u) / BAUD;              // baud rate
    U3(0x00) = (1u << 29) | (1u << 3) | (1u << 2);         // FIFO, transmitter, receiver
    U3(0x00) |= 1u;                                        // on
}

int main(void) {
    speed_up();
    for (char& c : g_heap) c = 0;                          // this RAM has error checking: write it once before use
    uart_start();
    HitlApp& app = *new (g_mem) HitlApp();
    app.cycles = cycle_count;
    static uint8_t out[HitlApp::OUT_MAX];
    uint32_t last = DWT_CYCCNT;
    bool lost = true;
    for (;;) {                                             // the PC waits for each reply, so polling loses nothing
        const uint32_t isr = U3(0x1C);
        if (isr & 0x0Eu) U3(0x20) = 0x0Eu;                 // clear overrun / noise / framing errors
        if (isr & (1u << 5)) {
            const size_t n = app.feed((uint8_t)U3(0x24), out);
            if (n) { last = DWT_CYCCNT;  lost = false; }
            for (size_t i = 0; i < n; ++i) { while (!(U3(0x1C) & (1u << 7))) {}  U3(0x28) = out[i]; }
        } else if (!lost && DWT_CYCCNT - last > CLOCK_HZ / 2u) { app.link_lost();  lost = true; }   // 0.5 s of silence
    }
}
