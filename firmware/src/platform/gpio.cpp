#include "platform/gpio.h"

#include "platform/registers.h"

namespace {

volatile uint32_t& reg(uint32_t port_addr, uint32_t offset) {
    return *reinterpret_cast<volatile uint32_t*>(port_addr + offset);
}

uint32_t port_base(gpio::Port port) {
    switch (port) {
        case gpio::Port::A: return 0x48000000UL;
        case gpio::Port::B: return 0x48000400UL;
        case gpio::Port::C: return 0x48000800UL;
        case gpio::Port::H: return 0x48001C00UL;
    }
    return 0x48000000UL;
}

constexpr uint32_t kModerOffset = 0x00UL;
constexpr uint32_t kIdrOffset   = 0x10UL;
constexpr uint32_t kOdrOffset   = 0x14UL;
constexpr uint32_t kBsrrOffset  = 0x18UL;

void enable_clock(gpio::Port port) {
    RCC_AHB2ENR |= (1UL << static_cast<uint8_t>(port));
    (void)RCC_AHB2ENR; /* dummy read to ensure clock enable takes effect */
}

} // namespace

namespace gpio {

void init_output(Port port, uint8_t pin) {
    enable_clock(port);

    const uint32_t shift = pin * 2;
    volatile uint32_t& moder = reg(port_base(port), kModerOffset);
    moder = (moder & ~(3UL << shift)) | (1UL << shift); /* output mode */
}

void set(Port port, uint8_t pin) {
    reg(port_base(port), kBsrrOffset) = (1UL << pin);
}

void clear(Port port, uint8_t pin) {
    reg(port_base(port), kBsrrOffset) = (1UL << (pin + 16));
}

void toggle(Port port, uint8_t pin) {
    volatile uint32_t& odr = reg(port_base(port), kOdrOffset);
    odr ^= (1UL << pin);
}

bool read(Port port, uint8_t pin) {
    return (reg(port_base(port), kIdrOffset) & (1UL << pin)) != 0;
}

} // namespace gpio
