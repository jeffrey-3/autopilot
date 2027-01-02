#pragma once

#include <stdint.h>

// Switches SYSCLK from the 4 MHz MSI reset clock to the 32 MHz HSE32
// external TCXO input on OSC_IN. Returns false if HSE32 does not start.
bool clock_init_hse32();

// Current SYSCLK frequency in Hz.
uint32_t clock_sysclk_hz();

// Busy-wait delay scaled for the current SYSCLK frequency.
void clock_delay_us(uint32_t us);
