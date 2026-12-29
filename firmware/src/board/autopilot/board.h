#pragma once

#include "platform/adc.h"
#include "platform/gpio.h"
#include "platform/i2c.h"
#include "platform/uart.h"

// Autopilot board peripherals (STM32WLE5CC)
extern const Gpio led;  // PB12 status LED
extern const Uart uart; // USART2 on PA2 (TX) / PA3 (RX), 115200 8N1
extern const I2c i2c;   // I2C1 on PB7 (SDA) / PB8 (SCL), 100 kHz
extern const Adc adc;   // PB4 (ADC1_IN3)

// Initializes all board peripherals defined above.
void board_init();
