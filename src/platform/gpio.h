#pragma once

#include <stdint.h>

class Gpio {
public:
    /* Values match the GPIO clock-enable bit positions in RCC_AHB2ENR */
    enum class Port : uint8_t {
        A = 0,
        B = 1,
        C = 2,
        H = 7,
    };

    constexpr Gpio(Port port, uint8_t pin) : port_(port), pin_(pin) {}

    void init_output() const;
    /* Configures the pin as a high-impedance input with no pull resistor. */
    void init_input() const;
    /* Configures the pin as an input with the internal pull-up resistor. */
    void init_input_pullup() const;
    void set() const;
    void clear() const;
    void toggle() const;
    bool read() const;

private:
    Port port_;
    uint8_t pin_;
};
