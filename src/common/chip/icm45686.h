#pragma once

#include <stdint.h>

class I2c;

class Icm45686 {
public:
    struct Sample {
        float ax, ay, az; // accelerometer in g (full scale ±16 g)
        float gx, gy, gz; // gyroscope in deg/s (full scale ±2000 deg/s)
        float temp_c;     // die temperature in °C
    };

    // Binds the driver to an initialized I2C bus and a 7-bit address (default 0x69).
    constexpr Icm45686(const I2c& i2c, uint8_t addr = 0x69)
        : i2c_(i2c), addr_(static_cast<uint8_t>(addr & 0x7FU)) {}

    // Soft-resets and configures the sensor.
    // Enables accelerometer (±16 g, 200 Hz) and gyroscope (±2000 deg/s, 200 Hz) in low-noise mode.
    // Returns true on success.
    bool init() const;

    // Reads accelerometer, gyroscope, and temperature from sensor data registers.
    // Returns false on I2C communication error.
    bool read(Sample& out) const;

    // Reads only the temperature registers (2 bytes, faster than read()).
    // Returns false on I2C communication error.
    bool read_temperature(float& temp_c) const;

private:
    const I2c& i2c_;
    uint8_t addr_;
};
