#include "board/autopilot/board.h"

const Gpio led(Gpio::Port::B, 12);
const Uart uart(Uart::Peripheral::USART2, Gpio::Port::A, 2, Gpio::Port::A, 3, 115200);
const I2c i2c(Gpio::Port::B, 7, Gpio::Port::B, 8);
const Adc adc(Adc::PB4_CHANNEL);

void board_init() {
    led.init_output();
    uart.init();
    i2c.init();
    adc.init();
}
