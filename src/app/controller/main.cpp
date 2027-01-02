#include "board/controller/board.h"
#include "platform/registers.h"

namespace {

// Telemetry link over Bluetooth LE SPP (ESP-AT on USART1, 115200 8N1,
// CR/LF terminated ASCII lines), 10 Hz. USART2 on PA2/PA3 is used only for
// status messages.
//   controller -> PC: "THR <n>"    throttle potentiometer, raw 12-bit ADC code 0..4095
//                "JX <n>"     thumbstick X potentiometer, raw 12-bit ADC code
//                "JY <n>"     thumbstick Y potentiometer, raw 12-bit ADC code
//                "BTN <0|1>"  thumbstick button, 1 = pressed (PA6 pulled low)
//                "LBTN <0|1>" left button, 1 = pressed (PA11 pulled low)
//                "RBTN <0|1>" right button, 1 = pressed (PA1 pulled low)
constexpr uint32_t REPORT_PERIOD_MS = 100UL;    // 10 Hz telemetry report
constexpr uint32_t LORA_TX_PERIOD_MS = 5000UL;  // 5 s LoRa bring-up beacon

volatile uint32_t system_ms = 0U;

uint32_t millis() {
    return system_ms;
}

void delay_ms(uint32_t ms) {
    const uint32_t start = millis();
    while ((uint32_t)(millis() - start) < ms) {
    }
}

void send_value(const EspAt& bt, const char* tag, uint32_t value) {
    char line[24];
    uint32_t n = 0;
    while (tag[n] != '\0' && n < sizeof(line) - 4U) {
        line[n] = tag[n];
        ++n;
    }
    char digits[10];
    uint32_t d = sizeof(digits);
    do {
        digits[--d] = static_cast<char>('0' + (value % 10U));
        value /= 10U;
    } while (value != 0U);
    while (d < sizeof(digits)) {
        line[n++] = digits[d++];
    }
    line[n++] = '\r';
    line[n++] = '\n';
    line[n] = '\0';
    bt.write(line);
}

void print_uint(const Uart& out, uint32_t value) {
    char digits[11];
    uint32_t i = sizeof(digits) - 1U;
    digits[i] = '\0';
    do {
        digits[--i] = static_cast<char>('0' + (value % 10U));
        value /= 10U;
    } while (value != 0U);
    out.write(&digits[i]);
}

void print_int(const Uart& out, int32_t value) {
    if (value < 0) {
        out.write("-");
        value = -value;
    }
    print_uint(out, static_cast<uint32_t>(value));
}

void print_hex(const Uart& out, const uint8_t* data, uint8_t len) {
    static const char hex[] = "0123456789ABCDEF";
    for (uint8_t i = 0U; i < len; ++i) {
        if (i != 0U) {
            out.write_char(' ');
        }
        out.write_char(hex[(data[i] >> 4) & 0x0FU]);
        out.write_char(hex[data[i] & 0x0FU]);
    }
}

uint8_t build_lora_packet(char* out, uint32_t seq) {
    const char prefix[] = "CTRL LORA ";
    uint8_t n = 0;
    for (uint32_t i = 0U; prefix[i] != '\0'; ++i) {
        out[n++] = prefix[i];
    }
    char digits[10];
    uint32_t d = sizeof(digits);
    do {
        digits[--d] = static_cast<char>('0' + (seq % 10U));
        seq /= 10U;
    } while (seq != 0U);
    while (d < sizeof(digits)) {
        out[n++] = digits[d++];
    }
    return n;
}

} // namespace

extern "C" void SysTick_Handler(void) {
    ++system_ms;
}

int main(void) {
    if (!board_init()) {
        uart.write("controller board init failed\r\n");
        for (;;) {
        }
    }

    // SysTick interrupt at 1 ms from the 32 MHz HSE32 core clock.
    SYST_RVR = 32000UL - 1UL;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_ENABLE | SYST_CSR_TICKINT | SYST_CSR_CLKSOURCE;

    uart.write("controller: ready\r\n");

    const bool bt_ok = esp_at.enable_bluetooth();
    if (bt_ok) {
        uart.write("ESP32: BLE advertising, waiting for PC\r\n");
    } else {
        uart.write("ESP32: BLE init failed\r\n");
    }
    // 900 MHz LoRa bring-up: 915 MHz, SF7 BW125, -9 dBm HP PA minimum power.
    const bool lora_ok = lora.init();
    if (lora_ok) {
        uart.write("LoRa: ready 915 MHz SF7 BW125 -9 dBm\r\n");
        if (!lora.start_receive()) {
            uart.write("LoRa: RX start failed\r\n");
        }
    } else {
        uart.write("LoRa: init failed\r\n");
    }
    uint32_t lora_seq = 0;

    bool spp_ready = false;
    uint32_t loops = 0;
    uint32_t last_lora_tx_ms = 0;
    bool lora_tx_once = false;

    for (;;) {
        led.toggle();

        uint16_t throttle = 0;
        uint16_t joy_x = 0;
        uint16_t joy_y = 0;

        const bool thr_ok = adc_throttle.read_raw(throttle);
        if (!thr_ok) {
            (void)adc_throttle.init();
        }
        const bool jx_ok = adc_joy_x.read_raw(joy_x);
        if (!jx_ok) {
            (void)adc_joy_x.init();
        }
        const bool jy_ok = adc_joy_y.read_raw(joy_y);
        if (!jy_ok) {
            (void)adc_joy_y.init();
        }

        if (thr_ok && jx_ok && jy_ok) {
            if (spp_ready) {
                send_value(esp_at, "THR ", throttle);
                send_value(esp_at, "JX ", joy_x);
                send_value(esp_at, "JY ", joy_y);
                send_value(esp_at, "BTN ", button.read() ? 0U : 1U);
                send_value(esp_at, "LBTN ", left_button.read() ? 0U : 1U);
                send_value(esp_at, "RBTN ", right_button.read() ? 0U : 1U);
            }
        } else {
            uart.write("input read error\r\n");
        }

        // LoRa bring-up: send a short packet every 5 s of real time, listen
        // in between, and report TX/RX status on USART2.
        if (lora_ok) {
            const uint32_t now_ms = millis();
            if (!lora_tx_once ||
                (uint32_t)(now_ms - last_lora_tx_ms) >= LORA_TX_PERIOD_MS) {
                char packet[24];
                const uint8_t packet_len = build_lora_packet(packet, lora_seq);
                if (lora.send(reinterpret_cast<const uint8_t*>(packet),
                              packet_len)) {
                    uart.write("LoRa: TX ok\r\n");
                } else {
                    uart.write("LoRa: TX failed\r\n");
                }
                ++lora_seq;
                lora_tx_once = true;
                last_lora_tx_ms = millis();
                if (!lora.start_receive()) {
                    uart.write("LoRa: RX start failed\r\n");
                }
            }

            uint8_t rx_data[32];
            uint8_t rx_len = 0U;
            int16_t rssi_dbm = 0;
            bool crc_ok = false;
            if (lora.poll_receive(rx_data, rx_len,
                                  static_cast<uint8_t>(sizeof(rx_data)),
                                  rssi_dbm, crc_ok)) {
                uart.write("LoRa: RX ");
                if (!crc_ok) {
                    uart.write("CRCERR ");
                }
                print_hex(uart, rx_data, rx_len);
                uart.write(" RSSI ");
                print_int(uart, rssi_dbm);
                uart.write(" dBm\r\n");
            }
        }

        // ESP32 link (USART1 on PB6 TX / PB7 RX): enter BLE SPP transparent
        // mode once the PC connects and enables notifications, then send
        // telemetry over Bluetooth.
        if (bt_ok && !spp_ready && (loops % 10U) == 0U) {
            spp_ready = esp_at.enter_spp();
            if (spp_ready) {
                uart.write("ESP32: BLE SPP ready\r\n");
            }
        }
        ++loops;

        delay_ms(REPORT_PERIOD_MS);
    }
}
