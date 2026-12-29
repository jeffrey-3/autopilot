#pragma once

#include "platform/gpio.h"
#include "platform/uart.h"

// DRV8300 gate-driver inputs, driven as plain GPIO
extern const Gpio gate_hs_a;   // PB6
extern const Gpio gate_ls_a;   // PA6
extern const Gpio gate_hs_b;   // PA1
extern const Gpio gate_ls_b;   // PA5
extern const Gpio gate_hs_c;   // PA11
extern const Gpio gate_ls_c;   // PA8

extern const Gpio led;         // PB12 status LED
extern const Uart uart;        // USART2 on PA2 (TX) / PA3 (RX), 115200 8N1

// Initializes the board peripherals and drives all gate-driver inputs low.
// Returns false if any peripheral configuration fails.
bool board_init();
