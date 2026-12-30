#pragma once

#include <stdint.h>

#include "platform/gpio.h"

class Pwm {
public:
    enum class Timer : uint8_t {
        TIM1,
        TIM2,
        TIM16,
        TIM17,
    };

    // Explicit timer, channel (1..4 for TIM1/TIM2, 1 for TIM16/TIM17), output pin,
    // frequency in Hz and optional complementary output selection. Valid output
    // pins on STM32WLE5CCU:
    //   TIM1:  CH1 PA8,  CH2 PA9,  CH3 PA10, CH4 PA11          (AF1)
    //   TIM2:  CH1 PA0/PA5/PA15, CH2 PA1/PB3, CH3 PA2, CH4 PA3 (AF1)
    //   TIM16: CH1 PA6 or PB8,  CH1N PB6                        (AF14)
    //   TIM17: CH1 PA7                                         (AF14)
    // Other combinations cause init() to return false.
    constexpr Pwm(Timer timer, uint8_t channel, Gpio::Port port, uint8_t pin,
                  uint32_t freq_hz, bool complementary = false)
        : timer_(timer),
          channel_(channel),
          port_(port),
          pin_(pin),
          freq_hz_(freq_hz),
          complementary_(complementary) {}

    // Configures the timer and pin and starts PWM with 0 per mille duty.
    // Valid frequency range is 1 Hz .. 2 MHz on the 4 MHz timer clock.
    // Returns false if the timer/channel/pin combination or frequency is invalid.
    bool init() const;

    // Sets the duty cycle in per mille (0..1000, where 1000 is 100 %).
    // Returns false if duty is greater than 1000 or the frequency is invalid.
    bool set_duty(uint16_t permille) const;

    // Enables or disables the output (disabled leaves the pin high-impedance).
    bool set_enabled(bool enabled) const;

    // Applies pending duty writes immediately (update event, resets the counter).
    bool update_now() const;

    // Waits for the next low-to-high transition of the output. Returns false if
    // the output is invalid or no edge occurs before an internal timeout.
    bool wait_high_start() const;

    // Non-blocking check: true while the output is in its high phase with at
    // least min_remaining_ticks (4 MHz timer ticks, 0.25 us each) left before
    // the falling edge. Used to start an ADC sample inside the PWM on-time.
    bool on_time_active(uint32_t min_remaining_ticks) const;

private:
    Timer timer_;
    uint8_t channel_;
    Gpio::Port port_;
    uint8_t pin_;
    uint32_t freq_hz_;
    bool complementary_;
};
