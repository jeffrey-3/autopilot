#include "board/autopilot/board.h"

const Gpio led(Gpio::Port::B, 12);
const Uart uart(Uart::Peripheral::USART2, Gpio::Port::A, 2, Gpio::Port::A, 3, 115200);
const I2c i2c(Gpio::Port::B, 7, Gpio::Port::B, 8);
const Adc adc(Gpio::Port::B, 4);
const Adc adc_pa15(Gpio::Port::A, 15);
const Adc adc_pb3(Gpio::Port::B, 3);
Icm45686 imu(i2c, 0x69);
Ms5611 baro(i2c, 0x76);
SamM10q gps(i2c, 0x42);

void board_init() {
    led.init_output();
    uart.init();
    i2c.init();
    adc.init();
    adc_pa15.init();
    adc_pb3.init();
}
