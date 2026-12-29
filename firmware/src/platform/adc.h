#pragma once

#include <stdint.h>

#include "platform/gpio.h"

class Adc {
public:
    // Explicit ADC input pin. Valid pins on STM32WLE5CCU:
    //   PA10 -> IN6,  PA11 -> IN7,  PA12 -> IN8,  PA13 -> IN9,
    //   PA14 -> IN10, PA15 -> IN11, PB2  -> IN4,  PB3  -> IN2, PB4 -> IN3
    // Other pins cause init() to return false.
    constexpr Adc(Gpio::Port port, uint8_t pin) : port_(port), pin_(pin) {}

    // Configures the selected pin as analog input, enables ADC1 clock and voltage
    // regulator, runs self-calibration, enables ADC and turns on the VREFINT
    // measurement path. Returns false if the pin is invalid or a step times out.
    bool init() const;

    // Performs one 12-bit single conversion on the bound channel (ADSTART-triggered).
    // Returns true and writes the raw code to `raw` on success.
    bool read_raw(uint16_t& raw) const;

    // Converts the bound channel to millivolts using VREFINT and its factory
    // calibration value so the result is independent of VDDA.
    // Returns false on ADC timeout or invalid VREFINT reading.
    bool read_mv(uint32_t& mv) const;

private:
    bool read_channel(uint8_t channel, uint16_t& raw) const;

    Gpio::Port port_;
    uint8_t pin_;
};
