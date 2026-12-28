#include "platform/gpio.h"

int main(void) {
    constexpr gpio::Port led_port = gpio::Port::B;
    constexpr uint8_t led_pin = 12;

    gpio::init_output(led_port, led_pin);

    for (;;) {
        gpio::toggle(led_port, led_pin);
        for (volatile uint32_t i = 0; i < 200000; ++i) {
            __asm volatile("nop");
        }
    }
}
