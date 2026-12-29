#pragma once

#include <stdint.h>

class I2c;

namespace ms5611 {

struct Sample {
    float pressure_pa; // compensated pressure in Pascals (1 Pa = 0.01 mbar/hPa)
    float temp_c;      // compensated sensor temperature in °C
};

// Resets and initializes an MS5611-01BA03-50 at 7-bit I2C address `addr`.
// Address is 0x76 when CSB is tied high, 0x77 when CSB is tied low (and PS high for I2C).
// Reads the 8 PROM words and verifies the factory CRC-4 before marking init successful.
// Requires `i2c` to be initialized. Returns true on success.
bool init(const I2c& i2c, uint8_t addr = 0x76);

// Performs one blocking pressure (D1) and temperature (D2) conversion at OSR 4096
// (~22 ms total) and computes compensated pressure (Pa) and temperature (°C).
// Returns false on I2C communication error or invalid ADC output. Uses address from init().
bool read(Sample& out);

} // namespace ms5611
