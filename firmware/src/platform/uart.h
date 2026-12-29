#pragma once

#include <stdint.h>

#include "platform/gpio.h"

class Uart {
public:
    enum class Peripheral : uint8_t {
        USART1,
        USART2,
        LPUART1,
    };

    // USART2 on PA2 (TX) / PA3 (RX) (the default board serial port).
    explicit Uart(uint32_t baud_rate = 115200);

    // Uses the default TX/RX pins for `peripheral`:
    //   USART1 -> PA9 / PA10, USART2 -> PA2 / PA3, LPUART1 -> PA2 / PA3.
    Uart(Peripheral peripheral, uint32_t baud_rate = 115200);

    // Explicit TX/RX pins. Valid combinations on STM32WLE5CCU:
    //   USART1:  TX PA9 or PB6,  RX PA10 or PB7 (AF7)
    //   USART2:  TX PA2,         RX PA3         (AF7)
    //   LPUART1: TX PA2,         RX PA3         (AF8)
    // Unsupported combinations cause init() to return false.
    Uart(Peripheral peripheral, Gpio::Port tx_port, uint8_t tx_pin,
         Gpio::Port rx_port, uint8_t rx_pin, uint32_t baud_rate = 115200);

    // Configures 8N1 on the selected peripheral and pins using the 4 MHz reset
    // PCLK kernel clock. Returns false if the peripheral/pins/baud rate are invalid.
    bool init() const;
    void write_char(char c) const;
    void write(const char* s) const;

private:
    Peripheral peripheral_;
    Gpio::Port tx_port_;
    uint8_t tx_pin_;
    Gpio::Port rx_port_;
    uint8_t rx_pin_;
    uint32_t baud_rate_;
};
