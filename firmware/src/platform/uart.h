#pragma once

#include <stdint.h>

namespace uart {

// Configures USART2 on PA2 (TX) and PA3 (RX), 8N1, using the 4 MHz reset clock.
void init(uint32_t baud_rate = 115200);
void write_char(char c);
void write(const char* s);

} // namespace uart
