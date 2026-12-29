#include "board/autopilot/board.h"

namespace {

constexpr uint8_t IMU_I2C_ADDR  = 0x69;
constexpr uint8_t BARO_I2C_ADDR = 0x76;
constexpr uint8_t GPS_I2C_ADDR  = 0x42;

} // namespace

const Gpio led(Gpio::Port::B, 12);
const Uart uart(Uart::Peripheral::USART2, Gpio::Port::A, 2, Gpio::Port::A, 3, 115200);
const I2c i2c(Gpio::Port::B, 7, Gpio::Port::B, 8);
const Adc adc(Adc::PB4_CHANNEL);
Icm45686 imu(i2c, IMU_I2C_ADDR);
Ms5611 baro(i2c, BARO_I2C_ADDR);
SamM10q gps(i2c, GPS_I2C_ADDR);

void board_init() {
    led.init_output();
    uart.init();
    i2c.init();
    adc.init();
}
