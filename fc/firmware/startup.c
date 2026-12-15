// startup.c: what runs first when the processor wakes up (piece 46).
// Order of events: the processor reads the stack pointer and the Reset_Handler address from the first two words
// of flash, then jumps to Reset_Handler. We switch on the floating point unit, point the processor at our
// interrupt table, copy the variables that have starting values from flash into RAM, clear the others, and call main.
#include <stdint.h>
#include "h7_regs.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
typedef void (*init_fn)(void);
extern init_fn __init_array_start[], __init_array_end[];
extern int main(void);

void Reset_Handler(void);
void Default_Handler(void);
void HardFault_Handler(void);

// Every handler we do not write ourselves ends up in Default_Handler (a loop you can see in the debugger).
void NMI_Handler(void)         __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)         __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)      __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)     __attribute__((weak, alias("Default_Handler")));

// The interrupt table: only the 16 entries every Cortex-M has. (Chip peripherals' interrupts come with their drivers.)
__attribute__((section(".isr_vector"), used))
void (* const g_vectors[16])(void) = {
    (void (*)(void))(&_estack),     // 0: the stack pointer the processor starts with
    Reset_Handler,                  // 1
    NMI_Handler,                    // 2
    HardFault_Handler,              // 3
    MemManage_Handler,              // 4
    BusFault_Handler,               // 5
    UsageFault_Handler,             // 6
    0, 0, 0, 0,                     // 7..10 reserved
    SVC_Handler,                    // 11
    DebugMon_Handler,               // 12
    0,                              // 13 reserved
    PendSV_Handler,                 // 14
    SysTick_Handler,                // 15
};

void Reset_Handler(void) {
    SCB_CPACR |= (0xFu << 20);                          // full access to the floating point unit (CP10 and CP11)
    __asm volatile("dsb\n isb");
    SCB_VTOR = (uint32_t)(uintptr_t)g_vectors;          // the table is where WE put it (matters once a bootloader sits before us)
    for (uint32_t *s = &_sidata, *d = &_sdata; d < &_edata;) *d++ = *s++;
    for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
    for (init_fn* f = __init_array_start; f < __init_array_end; ++f) (*f)();      // C++ objects made before main
    main();
    for (;;) {}
}

void Default_Handler(void) { for (;;) {} }

// A fault (a bad memory access, an illegal instruction ...) lands here. The numbers are kept so the debugger can show
// where it happened: print g_fault. pc is the instruction that failed.
struct Fault { uint32_t count, r0, r1, r2, r3, r12, lr, pc, psr, cfsr, hfsr, mmfar, bfar; };
volatile struct Fault g_fault;

void hardfault_c(uint32_t* s) {
    g_fault.r0 = s[0];  g_fault.r1 = s[1];  g_fault.r2 = s[2];  g_fault.r3 = s[3];
    g_fault.r12 = s[4]; g_fault.lr = s[5];  g_fault.pc = s[6];  g_fault.psr = s[7];
    g_fault.cfsr = SCB_CFSR;  g_fault.hfsr = SCB_HFSR;  g_fault.mmfar = SCB_MMFAR;  g_fault.bfar = SCB_BFAR;
    g_fault.count++;
    for (;;) {}
}
__attribute__((naked)) void HardFault_Handler(void) {
    __asm volatile("mrs r0, msp\n b hardfault_c");      // we never use a second stack, so the fault frame is on the main one
}
