#include "board/autopilot/board.h"

#include "platform/clock.h"

const Gpio led(Gpio::Port::B, 12);
const Uart uart(Uart::Peripheral::USART2, Gpio::Port::A, 2, Gpio::Port::A, 3, 115200);
const I2c i2c(Gpio::Port::B, 7, Gpio::Port::B, 8);
const Adc adc(Gpio::Port::B, 4);
const Adc adc_pa15(Gpio::Port::A, 15);
const Adc adc_pb3(Gpio::Port::B, 3);
const Gpio rf_switch(Gpio::Port::H, 3); // board-specific T/R switch: high = RX, low = TX
const Lora lora(rf_switch, false);      // tx_high = false: TX drives PH3 low
Icm45686 imu(i2c, 0x69);
Ms5611 baro(i2c, 0x76);
SamM10q gps(i2c, 0x42);

bool board_init() {
    const bool clock_ok = clock_init_hse32();

    led.init_output();

    // Default the LoRa T/R switch to RX (PH3 high) until the radio transmits.
    rf_switch.init_output();
    rf_switch.set();

    bool ok = uart.init();
    ok = i2c.init() && ok;
    ok = adc.init() && ok;
    ok = adc_pa15.init() && ok;
    ok = adc_pb3.init() && ok;
    return clock_ok && ok;
}
