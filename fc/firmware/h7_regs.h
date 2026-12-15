// h7_regs.h: the few processor registers this firmware touches, by address (piece 46).
// Written by hand so there is nothing to download. Addresses: Arm Cortex-M7 core, and ST's stm32h753xx.h
// (RCC at 0x58024400, GPIO A..K every 0x400 from 0x58020000, RCC AHB4ENR at offset 0xE0).
#pragma once
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t*)(uintptr_t)(addr))

// ---- the Arm core ----
#define SCB_VTOR      REG32(0xE000ED08u)   // where the interrupt table is
#define SCB_CPACR     REG32(0xE000ED88u)   // who may use the floating point unit
#define SCB_CFSR      REG32(0xE000ED28u)   // why a fault happened
#define SCB_HFSR      REG32(0xE000ED2Cu)
#define SCB_MMFAR     REG32(0xE000ED34u)
#define SCB_BFAR      REG32(0xE000ED38u)
#define SYST_CSR      REG32(0xE000E010u)   // SysTick: the steady beat
#define SYST_RVR      REG32(0xE000E014u)
#define SYST_CVR      REG32(0xE000E018u)
#define DEMCR         REG32(0xE000EDFCu)   // debug: switch on the cycle counter
#define DWT_CTRL      REG32(0xE0001000u)
#define DWT_CYCCNT    REG32(0xE0001004u)   // counts processor clock cycles
#define DWT_LAR       REG32(0xE0001FB0u)   // lock: the Cortex-M7 wants a key before the counter may be switched on

// ---- STM32H7 ----
#define RCC_AHB4ENR   REG32(0x58024400u + 0xE0u)             // bit 0 = GPIOA clock, bit 1 = GPIOB, ...
#define GPIO_BASE(port_letter) (0x58020000u + 0x400u * (uint32_t)((port_letter) - 'A'))
#define GPIO_MODER(port_letter) REG32(GPIO_BASE(port_letter) + 0x00u)
#define GPIO_ODR(port_letter)   REG32(GPIO_BASE(port_letter) + 0x14u)
#define GPIO_BSRR(port_letter)  REG32(GPIO_BASE(port_letter) + 0x18u)
