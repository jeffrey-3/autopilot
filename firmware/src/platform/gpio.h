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

    Gpio(Port port, uint8_t pin);

    void init_output() const;
    void set() const;
    void clear() const;
    void toggle() const;
    bool read() const;

private:
    Port port_;
    uint8_t pin_;
};
