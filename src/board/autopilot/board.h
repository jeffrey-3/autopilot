#pragma once

#include "common/chip/icm45686.h"
#include "common/chip/lora.h"
#include "common/chip/ms5611.h"
#include "common/chip/sam_m10q.h"
#include "platform/adc.h"
#include "platform/gpio.h"
#include "platform/i2c.h"
#include "platform/uart.h"

// Autopilot board peripherals (STM32WLE5CC)
extern const Gpio led;      // PB12 status LED
extern const Uart uart;     // USART2 on PA2 (TX) / PA3 (RX), 115200 8N1
extern const I2c i2c;       // I2C1 on PB7 (SDA) / PB8 (SCL), 100 kHz
extern const Adc adc;       // PB4 (ADC1_IN3)
extern const Adc adc_pa15;  // PA15 (ADC1_IN11)
extern const Adc adc_pb3;   // PB3  (ADC1_IN2)
extern const Gpio rf_switch; // PH3  LoRa T/R switch, high = RX, low = TX (board-specific)
extern const Lora lora;      // internal 900 MHz LoRa radio, 915 MHz bring-up config
extern Icm45686 imu;        // ICM45686 at I2C address 0x69
extern Ms5611 baro;         // MS5611 at I2C address 0x76
extern SamM10q gps;         // SAM-M10Q at I2C address 0x42

// Initializes all board peripherals defined above.
// Returns false if the 32 MHz clock or any peripheral configuration fails.
bool board_init();
