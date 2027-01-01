#include "common/chip/esp_at.h"

#include "platform/uart.h"

namespace {

// Coarse busy-wait calibrated for the 4 MHz MSI core clock (same as the other
// chip drivers; no timer is configured by this driver).
void delay_us(uint32_t us) {
    uint32_t count = us + (us / 2U);
    __asm volatile(
        "1:\n"
        "subs %0, %0, #1\n"
        "bne 1b\n"
        : "+r"(count)
        :
        : "cc");
}

constexpr uint32_t AT_TIMEOUT_MS = 500UL;
constexpr uint32_t BLE_TIMEOUT_MS = 2000UL; // BLE init/start can take a while
constexpr uint32_t POLL_STEP_US = 1000UL;
constexpr uint32_t INIT_RETRIES = 5UL;
constexpr uint32_t INIT_RETRY_DELAY_US = 200000UL;

} // namespace

void EspAt::drain_rx() const {
    char c = 0;
    while (uart_.read_char(c)) {
    }
}

bool EspAt::wait_ok(uint32_t timeout_ms) const {
    // Last five received characters, used to match response keywords.
    char hist[5] = {0, 0, 0, 0, 0};
    for (uint32_t elapsed = 0; elapsed < timeout_ms; ++elapsed) {
        char c = 0;
        while (uart_.read_char(c)) {
            if (debug_ != nullptr) {
                debug_->write_char(c);
            }
            hist[0] = hist[1];
            hist[1] = hist[2];
            hist[2] = hist[3];
            hist[3] = hist[4];
            hist[4] = c;
            if (hist[3] == 'O' && hist[4] == 'K') {
                return true;
            }
            if (hist[0] == 'E' && hist[1] == 'R' && hist[2] == 'R' &&
                hist[3] == 'O' && hist[4] == 'R') {
                return false;
            }
            if (hist[1] == 'F' && hist[2] == 'A' && hist[3] == 'I' &&
                hist[4] == 'L') {
                return false;
            }
        }
        delay_us(POLL_STEP_US);
    }
    return false;
}

bool EspAt::command(const char* cmd, uint32_t timeout_ms) const {
    drain_rx();
    uart_.write(cmd);
    uart_.write("\r\n");
    return wait_ok(timeout_ms);
}

bool EspAt::wait_ready(uint32_t timeout_ms) const {
    // Match "ready", which ESP-AT prints when the reset is complete.
    char hist[5] = {0, 0, 0, 0, 0};
    for (uint32_t elapsed = 0; elapsed < timeout_ms; ++elapsed) {
        char c = 0;
        while (uart_.read_char(c)) {
            if (debug_ != nullptr) {
                debug_->write_char(c);
            }
            hist[0] = hist[1];
            hist[1] = hist[2];
            hist[2] = hist[3];
            hist[3] = hist[4];
            hist[4] = c;
            if (hist[0] == 'r' && hist[1] == 'e' && hist[2] == 'a' &&
                hist[3] == 'd' && hist[4] == 'y') {
                return true;
            }
        }
        delay_us(POLL_STEP_US);
    }
    return false;
}

bool EspAt::init() const {
    for (uint32_t attempt = 0; attempt < INIT_RETRIES; ++attempt) {
        if (command("AT", AT_TIMEOUT_MS)) {
            return true;
        }
        delay_us(INIT_RETRY_DELAY_US);
    }
    return false;
}

bool EspAt::enable_bluetooth() const {
    if (!init()) {
        return false;
    }
    // An ESP32 that was not power-cycled keeps the Bluetooth state from the
    // previous controller run. Reset it so the commands below start clean.
    if (!command("AT+RST", AT_TIMEOUT_MS)) {
        return false;
    }
    if (!wait_ready(3000UL)) {
        return false;
    }
    if (!command("AT+BLEINIT=2", BLE_TIMEOUT_MS)) {
        return false;
    }
    if (!command("AT+BLEGATTSSRVCRE", BLE_TIMEOUT_MS)) {
        return false;
    }
    if (!command("AT+BLEGATTSSRVSTART", BLE_TIMEOUT_MS)) {
        return false;
    }
    // Default ESP-AT service 1: characteristic 6 (UUID 0xC305, notify) for
    // TX, characteristic 5 (UUID 0xC304, write) for RX. The PC client must
    // enable notifications on 0xC305, otherwise AT+BLESPP returns ERROR.
    if (!command("AT+BLESPPCFG=1,1,6,1,5", AT_TIMEOUT_MS)) {
        return false;
    }
    // Advertising data: flags (02 01 06), complete name "ESP-AT" (07 09
    // 45 53 50 2D 41 54), 16-bit service UUID 0xA002 (03 03 02 A0).
    if (!command("AT+BLEADVDATA=\"02010607094553502D4154030302A0\"", AT_TIMEOUT_MS)) {
        return false;
    }
    if (!command("AT+BLEADVSTART", AT_TIMEOUT_MS)) {
        return false;
    }
    return true;
}

bool EspAt::enter_spp() const {
    return command("AT+BLESPP", AT_TIMEOUT_MS);
}

void EspAt::write(const char* s) const {
    uart_.write(s);
}

bool EspAt::read_char(char& c) const {
    return uart_.read_char(c);
}
