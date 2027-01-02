#pragma once

#include "common/chip/esp_at.h"
#include "common/chip/lora.h"
#include "platform/adc.h"
#include "platform/gpio.h"
#include "platform/uart.h"

// Controller board peripherals (STM32WLE5CC)
extern const Gpio led;          // PB12 status LED
extern const Uart uart;         // USART2 on PA2 (TX) / PA3 (RX), 115200 8N1
extern const Uart uart_esp32;   // USART1 on PB6 (TX) / PB7 (RX), 115200 8N1, ESP32 AT firmware
extern const EspAt esp_at;      // ESP-AT Bluetooth LE driver on uart_esp32
extern const Adc adc_throttle;  // PA10 (ADC1_IN6) throttle slider potentiometer
extern const Adc adc_joy_x;     // PB2  (ADC1_IN4) thumbstick X potentiometer
extern const Adc adc_joy_y;     // PB3  (ADC1_IN2) thumbstick Y potentiometer
extern const Gpio button;       // PA6  thumbstick button, active low (internal pull-up)
extern const Gpio left_button;  // PA11 left button, active low (internal pull-up)
extern const Gpio right_button; // PA1  right button, active low (internal pull-up)
extern const Gpio rf_switch;    // PA9  LoRa T/R switch, high = RX, low = TX (board-specific)
extern const Lora lora;         // internal 900 MHz LoRa radio, 915 MHz bring-up config

// Initializes all board peripherals defined above.
// Returns false if any peripheral configuration fails.
bool board_init();
