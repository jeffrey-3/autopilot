#pragma once

#include <stdint.h>

// Sensorless six-step BLDC motor control using BEMF zero-crossing detection.
class BldcMotor {
public:
    // Runs the motor at 10 % throttle. Starts with rotor alignment and forced
    // commutation, then switches to BEMF zero-crossing control. Never returns.
    void run();

private:
    enum class Mode : uint8_t {
        Align,
        Forced,
        Closed,
    };

    void advance();
    bool measure_neutral();
    bool sample_floating(uint16_t& raw) const;

    uint8_t step_;
    Mode mode_;
    uint16_t neutral_;
    bool neutral_valid_;
    uint32_t step_start_;
    uint32_t step_period_;
    uint32_t forced_period_;
    uint32_t commutate_at_;
    uint32_t blank_until_;
    uint32_t neutral_at_;
    uint32_t prev_sample_at_;
    bool deadline_valid_;
    bool have_prev_;
    bool prev_above_;
};
