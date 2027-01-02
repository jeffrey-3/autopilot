#pragma once

#include <stdint.h>

#include "platform/gpio.h"

// Driver for the STM32WLE5 internal sub-GHz radio in LoRa mode.
// Bring-up configuration: 915 MHz (900 MHz ISM band), SF7, BW 125 kHz,
// CR 4/5, CRC on, explicit header, private sync word 0x1424, and the lowest
// TX power (+22 dBm maximum on the high-power PA RFO_HP).
// tr_switch is the board T/R switch control pin: tx_high = true means the pin
// is high in TX mode and low in RX mode.
class Lora {
public:
    constexpr Lora(const Gpio& tr_switch, bool tx_high = true)
        : tr_switch_(tr_switch), tx_high_(tx_high) {}

    // Resets, wakes, and configures the radio. Leaves it in standby mode.
    bool init() const;

    // Sends one LoRa packet and waits for TX done (blocks up to about 2 s).
    bool send(const uint8_t* data, uint8_t len) const;

    // Enters continuous receive mode.
    bool start_receive() const;

    // Checks for a received packet without blocking. Returns true when a
    // packet is available. len gets the number of bytes copied into data
    // (up to max_len), rssi_dbm gets the packet RSSI, and crc_ok reports the
    // payload CRC result.
    bool poll_receive(uint8_t* data, uint8_t& len, uint8_t max_len,
                      int16_t& rssi_dbm, bool& crc_ok) const;

private:
    void set_tx_switch(bool tx) const;
    bool wait_busy() const;
    bool spi_transfer(uint8_t tx, uint8_t& rx) const;
    bool write_command(uint8_t opcode, const uint8_t* params,
                       uint32_t len) const;
    bool read_command(uint8_t opcode, uint8_t* data, uint32_t len) const;
    bool write_buffer(uint8_t offset, const uint8_t* data,
                      uint32_t len) const;
    bool read_buffer(uint8_t offset, uint8_t* data, uint32_t len) const;
    bool write_register(uint16_t addr, uint8_t value) const;
    bool set_standby() const;
    bool clear_irq() const;
    bool get_irq(uint16_t& irq) const;

    const Gpio& tr_switch_;
    bool tx_high_;
};
