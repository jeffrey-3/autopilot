#include "board/controller/board.h"
#include "platform/registers.h"

namespace {

// Telemetry link (USART2 on PA2 TX / PA3 RX, 115200 8N1, CR/LF terminated
// ASCII lines), 10 Hz:
//   board -> PC: "THR <n>"    throttle potentiometer, raw 12-bit ADC code 0..4095
//                "JX <n>"     thumbstick X potentiometer, raw 12-bit ADC code
//                "JY <n>"     thumbstick Y potentiometer, raw 12-bit ADC code
//                "BTN <0|1>"  thumbstick button, 1 = pressed (PA6 pulled low)
//                "LBTN <0|1>" left button, 1 = pressed (PA11 pulled low)
//                "RBTN <0|1>" right button, 1 = pressed (PA1 pulled low)
constexpr uint32_t REPORT_PERIOD_US = 100000UL; // 10 Hz telemetry report

// SysTick runs from the 4 MHz core clock with a free-running 24-bit counter.
constexpr uint32_t TICKS_PER_US = 4;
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

void print_uint(const Uart& uart, uint32_t value) {
    char buf[10];
    uint32_t i = sizeof(buf);
    do {
        buf[--i] = static_cast<char>('0' + (value % 10U));
        value /= 10U;
    } while (value != 0U);
    while (i < sizeof(buf)) {
        uart.write_char(buf[i++]);
    }
}

void send_value(const Uart& uart, const char* tag, uint32_t value) {
    uart.write(tag);
    print_uint(uart, value);
    uart.write("\r\n");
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

    uart.write("controller: UART telemetry ready\r\n");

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
            send_value(uart, "THR ", throttle);
            send_value(uart, "JX ", joy_x);
            send_value(uart, "JY ", joy_y);
            send_value(uart, "BTN ", button.read() ? 0U : 1U);
            send_value(uart, "LBTN ", left_button.read() ? 0U : 1U);
            send_value(uart, "RBTN ", right_button.read() ? 0U : 1U);
        } else {
            uart.write("input read error\r\n");
        }

        // ESP32 link (USART1 on PB6 TX / PB7 RX): enter BLE SPP transparent
        // mode once the PC connects and enables notifications, then send
        // hello world over Bluetooth.
        if (bt_ok && !spp_ready && (loops % 10U) == 0U) {
            spp_ready = esp_at.enter_spp();
            if (spp_ready) {
                uart.write("ESP32: BLE SPP ready\r\n");
            }
        }
        ++loops;
        if (spp_ready) {
            esp_at.write("hello world\r\n");
        }

        delay_us(REPORT_PERIOD_US);
    }
}
