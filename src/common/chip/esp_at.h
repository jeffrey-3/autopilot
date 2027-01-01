#pragma once

#include <stdint.h>

class Uart;

// Driver for an ESP32 module running Espressif ESP-AT firmware on a UART
// (115200 8N1). Configures the module as a Bluetooth LE server and enters
// Bluetooth LE SPP transparent transmission mode so data written to the UART
// is sent to the connected Bluetooth peer (for example a PC).
class EspAt {
public:
    // debug: optional UART that receives a copy of every byte from the ESP32
    // during AT commands (useful to see the AT replies on the PC console).
    constexpr EspAt(const Uart& uart, const Uart* debug = nullptr)
        : uart_(uart), debug_(debug) {}

    // Sends "AT" and waits for "OK". Retries a few times so the module has
    // time to finish booting. Returns true on success.
    bool init() const;

    // Configures the ESP32 over AT commands (after a reset to clear any
    // state left by a previous controller run):
    //   AT+RST                  reset the module, wait for "ready"
    //   AT+BLEINIT=2            Bluetooth LE server
    //   AT+BLEGATTSSRVCRE       create GATT services
    //   AT+BLEGATTSSRVSTART     start GATT services
    //   AT+BLESPPCFG=1,1,6,1,5  TX = char 6 (0xC305 notify), RX = char 5
    //   AT+BLEADVDATA=...       advertise the name "ESP-AT" and service 0xA002
    //   AT+BLEADVSTART          start advertising
    // Returns false if any command fails or returns ERROR.
    bool enable_bluetooth() const;

    // Sends AT+BLESPP to enter Bluetooth LE SPP transparent mode. The ESP32
    // returns ERROR until a Bluetooth LE client has connected and enabled
    // notifications, so call this repeatedly until it returns true.
    bool enter_spp() const;

    // Writes a string to the ESP32 UART. In SPP mode the bytes go out over
    // Bluetooth; otherwise they are read as AT commands by the ESP32.
    void write(const char* s) const;

    // Reads one byte received from the ESP32, if available.
    bool read_char(char& c) const;

private:
    bool command(const char* cmd, uint32_t timeout_ms) const;
    bool wait_ok(uint32_t timeout_ms) const;
    bool wait_ready(uint32_t timeout_ms) const;
    void drain_rx() const;

    const Uart& uart_;
    const Uart* debug_;
};
