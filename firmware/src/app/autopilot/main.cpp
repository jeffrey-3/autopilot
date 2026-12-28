#include "platform/gpio.h"
#include "platform/i2c.h"
#include "platform/uart.h"

namespace {

void print_hex8(uint8_t value) {
    constexpr char hex[] = "0123456789ABCDEF";
    uart::write_char(hex[(value >> 4) & 0x0F]);
    uart::write_char(hex[value & 0x0F]);
}

void run_i2c_sweep(void) {
    uint8_t found = 0;
    uart::write("I2C sweep:");
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        if (i2c::probe(addr)) {
            uart::write(" 0x");
            print_hex8(addr);
            ++found;
        }
    }
    if (found == 0) {
        uart::write(" none");
    }
    uart::write("\r\n");
}

} // namespace

int main(void) {
    constexpr gpio::Port led_port = gpio::Port::B;
    constexpr uint8_t led_pin = 12;

    gpio::init_output(led_port, led_pin);
    uart::init(115200);
    i2c::init();

    for (;;) {
        gpio::toggle(led_port, led_pin);
        uart::write("hello world\r\n");
        run_i2c_sweep();
        for (volatile uint32_t i = 0; i < 200000; ++i) {
            __asm volatile("nop");
        }
    }
}
