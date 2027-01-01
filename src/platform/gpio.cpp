#include "platform/gpio.h"

#include "platform/registers.h"

namespace {

uint32_t port_base(Gpio::Port port) {
    switch (port) {
        case Gpio::Port::A: return GPIOA_BASE;
        case Gpio::Port::B: return GPIOB_BASE;
        case Gpio::Port::C: return GPIOC_BASE;
        case Gpio::Port::H: return GPIOH_BASE;
    }
    return GPIOA_BASE;
}

} // namespace

void Gpio::init_output() const {
    RCC_AHB2ENR |= (1UL << static_cast<uint8_t>(port_));
    (void)RCC_AHB2ENR; /* dummy read to ensure clock enable takes effect */

    const uint32_t base = port_base(port_);
    const uint32_t shift = static_cast<uint32_t>(pin_) * 2U;
    GPIO_MODER(base) = (GPIO_MODER(base) & ~(3UL << shift)) |
                       (GPIO_MODER_MODE_OUTPUT << shift);
}

void Gpio::init_input() const {
    RCC_AHB2ENR |= (1UL << static_cast<uint8_t>(port_));
    (void)RCC_AHB2ENR; /* dummy read to ensure clock enable takes effect */

    const uint32_t base = port_base(port_);
    const uint32_t shift = static_cast<uint32_t>(pin_) * 2U;
    GPIO_MODER(base) &= ~(3UL << shift);
    GPIO_PUPDR(base) &= ~(3UL << shift);
}

void Gpio::init_input_pullup() const {
    RCC_AHB2ENR |= (1UL << static_cast<uint8_t>(port_));
    (void)RCC_AHB2ENR; /* dummy read to ensure clock enable takes effect */

    const uint32_t base = port_base(port_);
    const uint32_t shift = static_cast<uint32_t>(pin_) * 2U;
    GPIO_MODER(base) &= ~(3UL << shift);
    GPIO_PUPDR(base) = (GPIO_PUPDR(base) & ~(3UL << shift)) |
                       (GPIO_PUPDR_PULLUP << shift);
}

void Gpio::set() const {
    GPIO_BSRR(port_base(port_)) = (1UL << pin_);
}

void Gpio::clear() const {
    GPIO_BSRR(port_base(port_)) = (1UL << (pin_ + 16U));
}

void Gpio::toggle() const {
    const uint32_t base = port_base(port_);
    GPIO_ODR(base) ^= (1UL << pin_);
}

bool Gpio::read() const {
    return (GPIO_IDR(port_base(port_)) & (1UL << pin_)) != 0;
}
