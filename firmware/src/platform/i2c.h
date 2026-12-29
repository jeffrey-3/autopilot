#pragma once

#include <stdint.h>

#include "platform/gpio.h"

class I2c {
public:
    // Explicit SDA/SCL pins. Valid combinations on STM32WLE5CCU (AF4):
    //   SDA: PA10 or PB7
    //   SCL: PA9, PB6 or PB8
    // Other combinations cause init() to return false.
    constexpr I2c(Gpio::Port sda_port, uint8_t sda_pin,
                  Gpio::Port scl_port, uint8_t scl_pin)
        : sda_port_(sda_port),
          sda_pin_(sda_pin),
          scl_port_(scl_port),
          scl_pin_(scl_pin) {}

    // Configures I2C1 on the selected pins for 100 kHz standard mode.
    // Returns false if the pin combination is invalid.
    bool init() const;

    // Probes a 7-bit address with START + address + STOP only (no data bytes written).
    // Returns true if a slave acknowledges the address.
    bool probe(uint8_t addr) const;

    // Writes a single byte to register `reg` of device `addr` (7-bit address).
    bool write_reg(uint8_t addr, uint8_t reg, uint8_t value) const;

    // Writes `len` bytes starting at register `reg` of device `addr` (len must be <= 254).
    bool write_regs(uint8_t addr, uint8_t reg, const uint8_t* data, uint32_t len) const;

    // Reads `len` bytes starting at register `reg` from device `addr` (1..255 bytes).
    // Sends the register address byte then a repeated START followed by the read.
    bool read_regs(uint8_t addr, uint8_t reg, uint8_t* data, uint32_t len) const;

    // Writes `len` raw bytes with no register byte (1..255 bytes), ending with STOP.
    bool write(uint8_t addr, const uint8_t* data, uint32_t len) const;

    // Reads `len` raw bytes with no register byte (1..255 bytes) using a fresh START
    // with read direction, NACK on the last byte and STOP.
    bool read(uint8_t addr, uint8_t* data, uint32_t len) const;

private:
    Gpio::Port sda_port_;
    uint8_t sda_pin_;
    Gpio::Port scl_port_;
    uint8_t scl_pin_;
};
