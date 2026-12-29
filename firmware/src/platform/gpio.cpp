#include "platform/gpio.h"

#include "platform/registers.h"

namespace {

uint32_t port_base(gpio::Port port) {
    switch (port) {
        case gpio::Port::A: return GPIOA_BASE;
        case gpio::Port::B: return GPIOB_BASE;
        case gpio::Port::C: return GPIOC_BASE;
        case gpio::Port::H: return GPIOH_BASE;
    }
    return GPIOA_BASE;
}

void enable_clock(gpio::Port port) {
    RCC_AHB2ENR |= (1UL << static_cast<uint8_t>(port));
    (void)RCC_AHB2ENR; /* dummy read to ensure clock enable takes effect */
}

} // namespace

namespace gpio {

void init_output(Port port, uint8_t pin) {
    enable_clock(port);

    const uint32_t base = port_base(port);
    const uint32_t shift = static_cast<uint32_t>(pin) * 2U;
    GPIO_MODER(base) = (GPIO_MODER(base) & ~(3UL << shift)) |
                       (GPIO_MODER_MODE_OUTPUT << shift);
}

void set(Port port, uint8_t pin) {
    GPIO_BSRR(port_base(port)) = (1UL << pin);
}

void clear(Port port, uint8_t pin) {
    GPIO_BSRR(port_base(port)) = (1UL << (pin + 16));
}

void toggle(Port port, uint8_t pin) {
    const uint32_t base = port_base(port);
    GPIO_ODR(base) ^= (1UL << pin);
}

bool read(Port port, uint8_t pin) {
    return (GPIO_IDR(port_base(port)) & (1UL << pin)) != 0;
}

} // namespace gpio
