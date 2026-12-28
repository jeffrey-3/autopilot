#pragma once

#include <stdint.h>

namespace i2c {

// Configures I2C1 on PB7 (SDA) and PB8 (SCL) for 100 kHz standard mode.
void init();

// Probes a 7-bit address with START + address + STOP only (no data bytes written).
// Returns true if a slave acknowledges the address.
bool probe(uint8_t addr);

} // namespace i2c
