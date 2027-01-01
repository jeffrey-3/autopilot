#pragma once

#include "platform/adc.h"
#include "platform/gpio.h"
#include "platform/uart.h"

// Controller board peripherals (STM32WLE5CC)
extern const Gpio led;          // PB12 status LED
extern const Uart uart;         // USART2 on PA2 (TX) / PA3 (RX), 115200 8N1
extern const Adc adc_throttle;  // PA10 (ADC1_IN6) throttle slider potentiometer
extern const Adc adc_joy_x;     // PB2  (ADC1_IN4) thumbstick X potentiometer
extern const Adc adc_joy_y;     // PB3  (ADC1_IN2) thumbstick Y potentiometer
extern const Gpio button;       // PA6  thumbstick button, active low (internal pull-up)
extern const Gpio left_button;  // PA11 left button, active low (internal pull-up)
extern const Gpio right_button; // PA1  right button, active low (internal pull-up)

// Initializes all board peripherals defined above.
// Returns false if any peripheral configuration fails.
bool board_init();
