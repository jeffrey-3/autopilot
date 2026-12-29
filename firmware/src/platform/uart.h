#pragma once

#include <stdint.h>

class Uart {
public:
    explicit Uart(uint32_t baud_rate = 115200);

    // Configures USART2 on PA2 (TX) and PA3 (RX), 8N1, using the 4 MHz reset clock.
    void init() const;
    void write_char(char c) const;
    void write(const char* s) const;

private:
    uint32_t baud_rate_;
};
