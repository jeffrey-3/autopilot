#include "board/autopilot/board.h"

const Gpio led(Gpio::Port::B, 12);
const Uart uart(Uart::Peripheral::USART2, 115200);
const I2c i2c{};
const Adc adc(Adc::PB4_CHANNEL);

void board_init() {
    led.init_output();
    uart.init();
    i2c.init();
    adc.init();
}
