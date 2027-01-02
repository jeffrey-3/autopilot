#include "board/autopilot/board.h"
#include "platform/clock.h"
#include "platform/pwm.h"

namespace {

void print_int(const Uart& uart, int32_t value) {
    char buf[12];
    uint32_t u = static_cast<uint32_t>(value);
    if (value < 0) {
        uart.write_char('-');
        u = 0U - u;
    }
    uint32_t i = sizeof(buf);
    do {
        buf[--i] = static_cast<char>('0' + (u % 10U));
        u /= 10U;
    } while (u != 0U);
    while (i < sizeof(buf)) {
        uart.write_char(buf[i++]);
    }
}

void print_fixed2(const Uart& uart, float value) {
    if (value < 0.0f) {
        uart.write_char('-');
        value = -value;
    }
    int32_t whole = static_cast<int32_t>(value);
    int32_t frac = static_cast<int32_t>((value - static_cast<float>(whole)) * 100.0f + 0.5f);
    if (frac >= 100) {
        whole += 1;
        frac -= 100;
    }
    print_int(uart, whole);
    uart.write_char('.');
    uart.write_char(static_cast<char>('0' + frac / 10));
    uart.write_char(static_cast<char>('0' + frac % 10));
}

void print_sample(const Uart& uart, const Icm45686::Sample& s) {
    uart.write("a(g): ");
    print_fixed2(uart, s.ax);
    uart.write(" ");
    print_fixed2(uart, s.ay);
    uart.write(" ");
    print_fixed2(uart, s.az);
    uart.write("  g(dps): ");
    print_fixed2(uart, s.gx);
    uart.write(" ");
    print_fixed2(uart, s.gy);
    uart.write(" ");
    print_fixed2(uart, s.gz);
    uart.write("  T(C): ");
    print_fixed2(uart, s.temp_c);
    uart.write("\r\n");
}

void print_baro_sample(const Uart& uart, const Ms5611::Sample& s) {
    uart.write("baro P(hPa): ");
    print_fixed2(uart, s.pressure_pa * 0.01f);
    uart.write("  T(C): ");
    print_fixed2(uart, s.temp_c);
    uart.write("\r\n");
}

void print_padded_u32(const Uart& uart, uint32_t value, uint32_t digits) {
    char buf[10];
    for (uint32_t i = 0; i < digits; ++i) {
        buf[digits - 1U - i] = static_cast<char>('0' + (value % 10U));
        value /= 10U;
    }
    for (uint32_t i = 0; i < digits; ++i) {
        uart.write_char(buf[i]);
    }
}

void print_voltage(const Uart& uart, const char* name, uint32_t mv) {
    uart.write("adc ");
    uart.write(name);
    uart.write(" voltage: ");
    print_int(uart, static_cast<int32_t>(mv));
    uart.write(" mV (");
    print_int(uart, static_cast<int32_t>(mv / 1000U));
    uart.write_char('.');
    print_padded_u32(uart, mv % 1000U, 3);
    uart.write(" V)\r\n");
}

void print_coord_e7(const Uart& uart, int32_t e7) {
    uint32_t u = static_cast<uint32_t>(e7);
    if (e7 < 0) {
        uart.write_char('-');
        u = 0U - u;
    }
    print_int(uart, static_cast<int32_t>(u / 10000000UL));
    uart.write_char('.');
    print_padded_u32(uart, u % 10000000UL, 7);
}

void print_gps_sample(const Uart& uart, const SamM10q::Sample& s) {
    uart.write("gps fix:");
    print_int(uart, s.fix_type);
    uart.write(" ok:");
    print_int(uart, s.fix_ok ? 1 : 0);
    uart.write(" sats:");
    print_int(uart, s.num_sv);
    uart.write(" lat:");
    print_coord_e7(uart, s.lat_e7);
    uart.write(" lon:");
    print_coord_e7(uart, s.lon_e7);
    uart.write(" alt(m):");
    print_fixed2(uart, s.alt_m);
    uart.write(" hAcc(m):");
    print_fixed2(uart, s.h_acc_m);
    uart.write("\r\n");

    uart.write("gps UTC:");
    print_padded_u32(uart, s.year, 4);
    uart.write_char('-');
    print_padded_u32(uart, s.month, 2);
    uart.write_char('-');
    print_padded_u32(uart, s.day, 2);
    uart.write_char(' ');
    print_padded_u32(uart, s.hour, 2);
    uart.write_char(':');
    print_padded_u32(uart, s.min, 2);
    uart.write_char(':');
    print_padded_u32(uart, s.sec, 2);
    uart.write("  vel N/E/D(m/s):");
    print_fixed2(uart, s.vel_n);
    uart.write(" ");
    print_fixed2(uart, s.vel_e);
    uart.write(" ");
    print_fixed2(uart, s.vel_d);
    uart.write("  head(deg):");
    print_fixed2(uart, s.head_deg);
    uart.write("\r\n");
}

void print_hex(const Uart& uart, const uint8_t* data, uint8_t len) {
    static const char hex[] = "0123456789ABCDEF";
    for (uint8_t i = 0U; i < len; ++i) {
        if (i != 0U) {
            uart.write_char(' ');
        }
        uart.write_char(hex[(data[i] >> 4) & 0x0FU]);
        uart.write_char(hex[data[i] & 0x0FU]);
    }
}

uint8_t build_lora_reply(char* out, uint32_t seq) {
    const char prefix[] = "AUTO ACK ";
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

// Finds "JX <n>" in a received packet and returns the raw joystick value
// (clamped to 0..4095).
bool parse_joystick_x(const uint8_t* data, uint8_t len, uint16_t& value) {
    for (uint8_t i = 0U; (i + 3U) <= len; ++i) {
        if ((data[i] == 'J') && (data[i + 1U] == 'X') &&
            (data[i + 2U] == ' ')) {
            uint32_t v = 0U;
            bool any = false;
            for (uint8_t j = static_cast<uint8_t>(i + 3U); j < len; ++j) {
                if ((data[j] < '0') || (data[j] > '9')) {
                    break;
                }
                v = v * 10U + static_cast<uint32_t>(data[j] - '0');
                if (v > 4095U) {
                    v = 4095U;
                }
                any = true;
            }
            if (any) {
                value = static_cast<uint16_t>(v);
                return true;
            }
        }
    }
    return false;
}

// SG90 servo: 50 Hz PWM on PA9 (TIM1_CH2), 500..2500 us pulse for 0..180 deg.
const Pwm servo(Pwm::Timer::TIM1, 2, Gpio::Port::A, 9, 50);

} // namespace

int main(void) {
    if (!board_init()) {
        uart.write("autopilot board init failed\r\n");
        for (;;) {
        }
    }

    uart.write("hello world\r\n");

    // 900 MHz LoRa bring-up: start listening before the slow sensor init so
    // the controller's first beacon is not missed.
    const bool lora_ok = lora.init();
    if (lora_ok) {
        uart.write("LoRa: ready 915 MHz SF7 BW125 +22 dBm\r\n");
        if (!lora.start_receive()) {
            uart.write("LoRa: RX start failed\r\n");
        }
    } else {
        uart.write("LoRa: init failed\r\n");
    }
    uint32_t lora_reply_seq = 0;

    bool imu_ok = imu.init();
    uart.write(imu_ok ? "ICM45686 init OK at 0x69\r\n" : "ICM45686 init failed at 0x69\r\n");

    bool baro_ok = baro.init();
    uart.write(baro_ok ? "MS5611 init OK at 0x76\r\n" : "MS5611 init failed at 0x76\r\n");

    bool gps_ok = gps.init();
    uart.write(gps_ok ? "SAM-M10Q init OK at 0x42\r\n" : "SAM-M10Q init failed at 0x42\r\n");

    bool adc_ok = adc.init();
    uart.write(adc_ok ? "ADC init OK (PB4 ADC_IN3)\r\n" : "ADC init failed\r\n");

    bool adc_pa15_ok = adc_pa15.init();
    uart.write(adc_pa15_ok ? "ADC init OK (PA15 ADC_IN11)\r\n" : "ADC PA15 init failed\r\n");

    bool adc_pb3_ok = adc_pb3.init();
    uart.write(adc_pb3_ok ? "ADC init OK (PB3 ADC_IN2)\r\n" : "ADC PB3 init failed\r\n");

    bool servo_ok = servo.init();
    uart.write(servo_ok ? "Servo PWM init OK (PA9 TIM1_CH2)\r\n" : "Servo PWM init failed\r\n");

    for (;;) {
        led.toggle();

        if (lora_ok) {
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
                print_int(uart, static_cast<int32_t>(rssi_dbm));
                uart.write(" dBm\r\n");

                // Move the servo from the controller's joystick X value:
                // 0..4095 maps to 0..180 deg (25..125 per mille, 500..2500 us).
                uint16_t jx = 0U;
                if (crc_ok && parse_joystick_x(rx_data, rx_len, jx) &&
                    servo_ok) {
                    const uint16_t permille = static_cast<uint16_t>(
                        25U + (static_cast<uint32_t>(jx) * 100U + 2047U) / 4095U);
                    if (!servo.set_duty(permille)) {
                        uart.write("Servo PWM set duty failed\r\n");
                        servo_ok = false;
                    }
                }

                char reply[24];
                const uint8_t reply_len = build_lora_reply(reply, lora_reply_seq);
                if (lora.send(reinterpret_cast<const uint8_t*>(reply),
                              reply_len)) {
                    uart.write("LoRa: TX reply ok\r\n");
                } else {
                    uart.write("LoRa: TX reply failed\r\n");
                }
                ++lora_reply_seq;
                if (!lora.start_receive()) {
                    uart.write("LoRa: RX start failed\r\n");
                }
            }
        }

        if (!imu_ok) {
            imu_ok = imu.init();
            uart.write(imu_ok ? "ICM45686 init OK at 0x69\r\n" : "ICM45686 init retry failed\r\n");
        } else {
            Icm45686::Sample s;
            if (imu.read(s)) {
                print_sample(uart, s);
            } else {
                uart.write("IMU read error\r\n");
                imu_ok = false;
            }
        }

        if (!baro_ok) {
            baro_ok = baro.init();
            uart.write(baro_ok ? "MS5611 init OK at 0x76\r\n" : "MS5611 init retry failed\r\n");
        } else {
            Ms5611::Sample b;
            if (baro.read(b)) {
                print_baro_sample(uart, b);
            } else {
                uart.write("MS5611 read error\r\n");
                baro_ok = false;
            }
        }

        if (!gps_ok) {
            gps_ok = gps.init();
            uart.write(gps_ok ? "SAM-M10Q init OK at 0x42\r\n" : "SAM-M10Q init retry failed\r\n");
        } else {
            SamM10q::Sample g;
            if (gps.read(g)) {
                print_gps_sample(uart, g);
            } else {
                uart.write("SAM-M10Q read error\r\n");
                gps_ok = false;
            }
        }

        if (!adc_ok) {
            adc_ok = adc.init();
            uart.write(adc_ok ? "ADC init OK (PB4 ADC_IN3)\r\n" : "ADC init retry failed\r\n");
        } else {
            uint32_t mv = 0;
            if (adc.read_mv(mv)) {
                print_voltage(uart, "PB4", mv);
            } else {
                uart.write("ADC read error\r\n");
                adc_ok = false;
            }
        }

        if (!adc_pa15_ok) {
            adc_pa15_ok = adc_pa15.init();
            uart.write(adc_pa15_ok ? "ADC init OK (PA15 ADC_IN11)\r\n" : "ADC PA15 init retry failed\r\n");
        } else {
            uint32_t mv = 0;
            if (adc_pa15.read_mv(mv)) {
                print_voltage(uart, "PA15", mv);
            } else {
                uart.write("ADC PA15 read error\r\n");
                adc_pa15_ok = false;
            }
        }

        if (!adc_pb3_ok) {
            adc_pb3_ok = adc_pb3.init();
            uart.write(adc_pb3_ok ? "ADC init OK (PB3 ADC_IN2)\r\n" : "ADC PB3 init retry failed\r\n");
        } else {
            uint32_t mv = 0;
            if (adc_pb3.read_mv(mv)) {
                print_voltage(uart, "PB3", mv);
            } else {
                uart.write("ADC PB3 read error\r\n");
                adc_pb3_ok = false;
            }
        }

        uart.write("\r\n");
        clock_delay_us(100000UL);
    }
}
