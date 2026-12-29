#pragma once

#include <stdint.h>

class I2c;

namespace icm45686 {

struct Sample {
    float ax, ay, az; // accelerometer in g (full scale ±16 g)
    float gx, gy, gz; // gyroscope in deg/s (full scale ±2000 deg/s)
    float temp_c;     // die temperature in °C
};

// Soft-resets and configures the sensor at 7-bit I2C address `addr` (0x69).
// Enables accelerometer (±16 g, 200 Hz) and gyroscope (±2000 deg/s, 200 Hz) in low-noise mode.
// Requires `i2c` to be initialized. Returns true on success.
bool init(const I2c& i2c, uint8_t addr = 0x69);

// Reads accelerometer, gyroscope, and temperature from sensor data registers.
// Returns false on I2C communication error. Uses the address from the last successful call to init().
bool read(Sample& out);

} // namespace icm45686
