// board.h: the numbers that belong to YOUR board (piece 46). Edit this file; nothing else needs to change.
// Nothing here is guessed for you: a pin that is not set stays switched off.
#pragma once

// ---- the processor clock ----
// After reset the STM32H7 runs from its internal 64 MHz oscillator. This first firmware leaves it there.
// (Switching to the crystal and the PLL needs your board's crystal value and power-supply type: a later piece.)
#define BOARD_SYSCLK_HZ   64000000u

// ---- the flight loop ----
#define BOARD_LOOP_HZ     400u            // how many times a second the flight code runs (same as the simulator)

// ---- the status LED (optional) ----
// 0 = no LED used. Set to 1 and fill in the port letter and pin number of a pin that drives an LED on YOUR board.
// The LED then blinks once a second while the flight loop runs. Do not point it at a pin that is used for anything else.
#define BOARD_LED_ENABLED 0
#define BOARD_LED_PORT    'E'             // 'A' to 'K'
#define BOARD_LED_PIN     12              // 0 to 15

// ---- a stand-in number for the timing test: the motor command that would hold the drone up ----
// (On the real drone this comes from the vehicle's own numbers.)
#define BOARD_HOVER_THROTTLE 0.35
