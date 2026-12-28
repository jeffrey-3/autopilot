#pragma once

#include <stdint.h>

namespace gpio {

/* Values match the GPIO clock-enable bit positions in RCC_AHB2ENR */
enum class Port : uint8_t {
    A = 0,
    B = 1,
    C = 2,
    H = 7,
};

void init_output(Port port, uint8_t pin);
void set(Port port, uint8_t pin);
void clear(Port port, uint8_t pin);
void toggle(Port port, uint8_t pin);
bool read(Port port, uint8_t pin);

} // namespace gpio
