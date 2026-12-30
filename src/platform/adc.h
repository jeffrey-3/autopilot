#pragma once

#include <stdint.h>

#include "platform/gpio.h"

class Adc {
private:
    // Returns the ADC1 input channel for a pin, or -1 if the pin has no ADC input.
    static constexpr int channel_for_pin(Gpio::Port port, uint8_t pin) {
        if (port == Gpio::Port::A) {
            if (pin >= 10U && pin <= 15U) {
                return static_cast<int>(pin - 4U); /* PA10..PA15 -> IN6..IN11 */
            }
            return -1;
        }
        if (port == Gpio::Port::B) {
            switch (pin) {
                case 2U: return 4;
                case 3U: return 2;
                case 4U: return 3;
                default: return -1;
            }
        }
        return -1;
    }

public:
    enum class SampleTime : uint8_t {
        Cycles1_5 = 0,
        Cycles3_5 = 1,
        Cycles7_5 = 2,
        Cycles12_5 = 3,
        Cycles19_5 = 4,
        Cycles39_5 = 5,
        Cycles79_5 = 6,
        Cycles160_5 = 7,
    };

    // Explicit ADC input pin. Valid pins on STM32WLE5CCU:
    //   PA10 -> IN6,  PA11 -> IN7,  PA12 -> IN8,  PA13 -> IN9,
    //   PA14 -> IN10, PA15 -> IN11, PB2  -> IN4,  PB3  -> IN2, PB4 -> IN3
    // Other pins cause init() to return false.
    constexpr Adc(Gpio::Port port, uint8_t pin)
        : port_(port), pin_(pin), channel_(static_cast<int8_t>(channel_for_pin(port, pin))) {}

    // Configures the selected pin as analog input, enables ADC1 clock (from
    // HSI16) and voltage regulator, runs self-calibration, enables ADC and
    // turns on the VREFINT measurement path. `sample_time` is applied to this
    // channel's sampling group: false uses SMP1 (default slow group, also used
    // by VREFINT), true uses SMP2 (fast group). The two groups can coexist.
    // Returns false if the pin is invalid or a step times out.
    bool init(SampleTime sample_time = SampleTime::Cycles160_5, bool fast_group = false) const;

    // Selects the bound channel in CHSELR and waits until the new selection is
    // applied. Call before start_conversion().
    bool select_channel() const;

    // Starts one 12-bit single conversion on the selected channel (ADSTART).
    bool start_conversion() const;

    // Waits for a conversion started by start_conversion() and returns its raw code.
    bool read_result(uint16_t& raw) const;

    // Selects the bound channel, performs one conversion and returns the raw
    // code. Blocks for the conversion time (about 11 us at the default sample time).
    bool read_raw(uint16_t& raw) const;

    // Reads VDDA in millivolts from VREFINT and its factory calibration value.
    bool read_supply_mv(uint32_t& vdda_mv) const;

    // Converts a raw 12-bit code from this ADC to millivolts using vdda_mv.
    uint32_t raw_to_mv(uint16_t raw, uint32_t vdda_mv) const;

    // Converts the bound channel to millivolts using VREFINT and its factory
    // calibration value so the result is independent of VDDA. Use the default
    // (long) sample time for accurate VREFINT readings.
    bool read_mv(uint32_t& mv) const;

private:
    Gpio::Port port_;
    uint8_t pin_;
    int8_t channel_;
};
