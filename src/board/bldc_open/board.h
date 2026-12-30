#pragma once

#include "common/chip/icm45686.h"
#include "platform/adc.h"
#include "platform/gpio.h"
#include "platform/i2c.h"
#include "platform/pwm.h"
#include "platform/uart.h"

// Motor PWM frequency. 6 kHz gives 16.5 us high-side on-time at 10 % duty.
constexpr uint32_t MOTOR_PWM_HZ = 6000;

// BEMF-sense ADC inputs (phase voltage through a 118:18 divider)
extern const Adc adc_phase_a;  // PB3  (ADC1_IN2)
extern const Adc adc_phase_b;  // PA12 (ADC1_IN8)
extern const Adc adc_phase_c;  // PB2  (ADC1_IN4)

// DRV8300 gate-driver PWM inputs
extern const Pwm pwm_hs_a;     // PB6  TIM16_CH1N (complementary output)
extern const Pwm pwm_ls_a;     // PA6  TIM16_CH1
extern const Pwm pwm_hs_b;     // PA1  TIM2_CH2
extern const Pwm pwm_ls_b;     // PA5  TIM2_CH1
extern const Pwm pwm_hs_c;     // PA11 TIM1_CH4
extern const Pwm pwm_ls_c;     // PA8  TIM1_CH1

extern const Gpio led;         // PB12 status LED
extern const Uart uart;        // USART2 on PA2 (TX) / PA3 (RX), 115200 8N1
extern const I2c i2c;          // I2C1 on PB7 (SDA) / PB8 (SCL), 100 kHz
extern Icm45686 imu;           // ICM45686 at I2C address 0x69
extern const Adc adc_battery;  // PB4 (ADC1_IN3) battery voltage divider
extern const Adc adc_current;  // PA15 (ADC1_IN11) current shunt amplifier


// Initializes the board peripherals and leaves all gate-driver inputs off.
// Returns false if any peripheral configuration fails.
bool board_init();
