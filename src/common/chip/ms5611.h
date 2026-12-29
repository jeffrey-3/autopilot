#pragma once

#include <stdint.h>

class I2c;

class Ms5611 {
public:
    struct Sample {
        float pressure_pa; // compensated pressure in Pascals (1 Pa = 0.01 mbar/hPa)
        float temp_c;      // compensated sensor temperature in °C
    };

    // Binds the driver to an initialized I2C bus and a 7-bit address (default 0x76).
    // Address is 0x76 when CSB is tied high, 0x77 when CSB is tied low (and PS high for I2C).
    Ms5611(const I2c& i2c, uint8_t addr = 0x76)
        : i2c_(i2c), addr_(static_cast<uint8_t>(addr & 0x7FU)) {}

    // Resets and initializes the sensor.
    // Reads the 8 PROM words and verifies the factory CRC-4 before marking init successful.
    // Returns true on success.
    bool init();

    // Performs one blocking pressure (D1) and temperature (D2) conversion at OSR 4096
    // (~22 ms total) and computes compensated pressure (Pa) and temperature (°C).
    // Returns false if init() has not succeeded, on I2C error, or on invalid ADC output.
    bool read(Sample& out) const;

private:
    bool read_prom_word(uint8_t index, uint16_t& out) const;
    bool read_adc(uint8_t convert_cmd, uint32_t& out) const;

    const I2c& i2c_;
    uint8_t addr_;
    uint16_t c_[8]; /* C1..C6 stored at c_[1]..c_[6] */
    bool cal_valid_ = false;
};
