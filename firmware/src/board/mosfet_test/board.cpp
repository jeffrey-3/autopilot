#include "board/mosfet_test/board.h"

const Gpio gate_hs_a(Gpio::Port::B, 6);
const Gpio gate_ls_a(Gpio::Port::A, 6);
const Gpio gate_hs_b(Gpio::Port::A, 1);
const Gpio gate_ls_b(Gpio::Port::A, 5);
const Gpio gate_hs_c(Gpio::Port::A, 11);
const Gpio gate_ls_c(Gpio::Port::A, 8);

const Gpio led(Gpio::Port::B, 12);
const Uart uart(Uart::Peripheral::USART2, Gpio::Port::A, 2, Gpio::Port::A, 3, 115200);

bool board_init() {
    led.init_output();

    bool ok = uart.init();

    gate_hs_a.init_output();
    gate_ls_a.init_output();
    gate_hs_b.init_output();
    gate_ls_b.init_output();
    gate_hs_c.init_output();
    gate_ls_c.init_output();

    gate_hs_a.clear();
    gate_ls_a.clear();
    gate_hs_b.clear();
    gate_ls_b.clear();
    gate_hs_c.clear();
    gate_ls_c.clear();
    return ok;
}
