#include "board/controller/board.h"

#include "platform/clock.h"

const Gpio led(Gpio::Port::B, 12);
const Uart uart(Uart::Peripheral::USART2, Gpio::Port::A, 2, Gpio::Port::A, 3, 115200);
const Uart uart_esp32(Uart::Peripheral::USART1, Gpio::Port::B, 6, Gpio::Port::B, 7, 115200);
const EspAt esp_at(uart_esp32, &uart);
const Adc adc_throttle(Gpio::Port::A, 10);
const Adc adc_joy_x(Gpio::Port::B, 2);
const Adc adc_joy_y(Gpio::Port::B, 3);
const Gpio button(Gpio::Port::A, 6);
const Gpio left_button(Gpio::Port::A, 11);
const Gpio right_button(Gpio::Port::A, 1);
const Gpio rf_switch(Gpio::Port::A, 9); // board-specific T/R switch: high = RX, low = TX
const Lora lora(rf_switch, false);      // tx_high = false: TX drives PA9 low

bool board_init() {
    const bool clock_ok = clock_init_hse32();

    led.init_output();
    button.init_input_pullup();
    left_button.init_input_pullup();
    right_button.init_input_pullup();

    // Default the LoRa T/R switch to RX (PA9 high) until the radio transmits.
    rf_switch.init_output();
    rf_switch.set();

    bool ok = uart.init();
    ok = uart_esp32.init() && ok;
    ok = adc_throttle.init() && ok;
    ok = adc_joy_x.init() && ok;
    ok = adc_joy_y.init() && ok;
    return clock_ok && ok;
}
