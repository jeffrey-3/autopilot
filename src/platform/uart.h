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

    // Explicit TX/RX pins. Valid combinations on STM32WLE5CCU:
    //   USART1:  TX PA9 or PB6,  RX PA10 or PB7 (AF7)
    //   USART2:  TX PA2,         RX PA3         (AF7)
    //   LPUART1: TX PA2,         RX PA3         (AF8)
    // Unsupported combinations cause init() to return false.
    constexpr Uart(Peripheral peripheral, Gpio::Port tx_port, uint8_t tx_pin,
                   Gpio::Port rx_port, uint8_t rx_pin, uint32_t baud_rate = 115200)
        : peripheral_(peripheral),
          tx_port_(tx_port),
          tx_pin_(tx_pin),
          rx_port_(rx_port),
          rx_pin_(rx_pin),
          baud_rate_(baud_rate) {}

    // Configures 8N1 on the selected peripheral and pins using the current SYSCLK
    // as PCLK kernel clock. Returns false if the peripheral/pins/baud rate are invalid.
    // Interrupt-driven: received bytes are buffered until read_char() takes them.
    bool init() const;

    // Queues a byte for transmission without waiting; drops it if the TX buffer is full.
    void write_char(char c) const;
    void write(const char* s) const;

    // Non-blocking: stores the oldest received byte in c. Returns false if none is buffered.
    bool read_char(char& c) const;

private:
    Peripheral peripheral_;
    Gpio::Port tx_port_;
    uint8_t tx_pin_;
    Gpio::Port rx_port_;
    uint8_t rx_pin_;
    uint32_t baud_rate_;
};
