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
constexpr uint32_t REPORT_PERIOD_US = 100000UL; // 10 Hz telemetry report

// SysTick runs from the 32 MHz HSE32 core clock (set in board_init) with a
// free-running 24-bit counter.
constexpr uint32_t TICKS_PER_US = 32;
constexpr uint32_t TIME_MASK = 0x00FFFFFFUL;

uint32_t now_ticks() {
    return (0UL - SYST_CVR) & TIME_MASK;
}

void delay_us(uint32_t us) {
    const uint32_t start = now_ticks();
    const uint32_t wait = us * TICKS_PER_US;
    while (((now_ticks() - start) & TIME_MASK) < wait) {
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

} // namespace

int main(void) {
    if (!board_init()) {
        uart.write("controller board init failed\r\n");
        for (;;) {
        }
    }

    // SysTick as a free-running 4 MHz time base (no interrupt).
    SYST_RVR = TIME_MASK;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_ENABLE | SYST_CSR_CLKSOURCE;

    uart.write("controller: ready\r\n");

    const bool bt_ok = esp_at.enable_bluetooth();
    if (bt_ok) {
        uart.write("ESP32: BLE advertising, waiting for PC\r\n");
    } else {
        uart.write("ESP32: BLE init failed\r\n");
    }
    bool spp_ready = false;
    uint32_t loops = 0;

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

        delay_us(REPORT_PERIOD_US);
    }
}
