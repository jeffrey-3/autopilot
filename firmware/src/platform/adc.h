#pragma once

#include <stdint.h>

class Adc {
public:
    // PB4 is connected to ADC1_IN3 on STM32WLE5CC.
    static constexpr uint8_t PB4_CHANNEL = 3;

    constexpr explicit Adc(uint8_t channel) : channel_(channel) {}

    // Configures PB4 as analog input, enables ADC1 clock and voltage regulator,
    // runs self-calibration, enables ADC and turns on the VREFINT measurement path.
    // Returns false if any step times out.
    bool init() const;

    // Performs one 12-bit single conversion on the bound channel (0..14, ADSTART-triggered).
    // Returns true and writes the raw code to `raw` on success.
    bool read_raw(uint16_t& raw) const;

    // Converts the bound channel (0..14) to millivolts using VREFINT and its factory
    // calibration value so the result is independent of VDDA.
    // Returns false on ADC timeout or invalid VREFINT reading.
    bool read_mv(uint32_t& mv) const;

private:
    bool read_channel(uint8_t channel, uint16_t& raw) const;

    uint8_t channel_;
};
