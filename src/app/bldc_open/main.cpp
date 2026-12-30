#include "board/bldc_open/board.h"
#include "platform/registers.h"

namespace {

constexpr uint16_t THROTTLE_PERMILLE = 100; // 10 % duty on the high side

// Open-loop timing. Commutation stays forced; BEMF zero crossings are only
// counted for telemetry. The speed ramp is slow: 10 ms down to 2 ms in 4 us
// steps, about 12 s from start to the final 500 steps/s.
constexpr uint32_t ALIGN_US = 1000000UL;       // 1 s rotor alignment
constexpr uint32_t STEP_START_US = 10000UL;    // first ramp step period
constexpr uint32_t STEP_MIN_US = 2000UL;       // final step period (500 steps/s)
constexpr uint32_t STEP_DEC_US = 4UL;          // period decrease per step

// Telemetry link (USART2, 115200 8N1, CR/LF terminated ASCII lines):
//   PC -> board: "M 1" motor on, "M 0" motor off
//   board -> PC: "T <degC>" IMU temperature (10 Hz), "V <V>" battery voltage
//                (10 Hz), "I <A>" battery current (10 Hz), "Z <n>" BEMF
//                zero-cross detections per second (10 Hz), "M <0|1>" motor
//                state (1 Hz)
// The UART is interrupt-driven (see platform/uart.cpp): the main loop only
// moves bytes to and from ring buffers, so UART traffic never stalls timing.
constexpr uint32_t TEMP_PERIOD_US = 100000UL;   // 10 Hz telemetry report

// Fast ADC oversampling: the current shunt sees spikes at the 6 kHz motor PWM
// rate, so take many short samples and average them over each 100 ms report.
// One raw conversion blocks for ~11 us, which is far below the 2 ms minimum
// motor step; motor deadlines stay absolute so timing does not drift.
constexpr uint32_t CURRENT_SAMPLE_US = 200UL;   // 5 kHz, 500 samples per report
constexpr uint32_t VOLTAGE_SAMPLE_US = 1000UL;  // 1 kHz, 100 samples per report

// Battery sense: PB4 sees Vbat through a 118:18 divider. The phase sense
// inputs (PB3 = A, PA12 = B, PB2 = C) use the same 118:18 divider.
constexpr uint32_t BATTERY_DIV_NUM = 118UL;
constexpr uint32_t BATTERY_DIV_DEN = 18UL;

// BEMF zero-cross detection. The floating phase is sampled during the
// high-side PWM on-time and compared with Vbat/2 (scaled by 118:18 for the
// phase divider). A small hysteresis rejects noise near the crossing.
//
// Sampling waits for the next PWM rising edge (at most one PWM period). To
// protect motor timing, a sample is skipped when the next commutation step is
// closer than two PWM periods; the wait plus conversion (~190 us) then always
// finishes before the step deadline.
constexpr uint32_t PWM_PERIOD_US = 1000000UL / MOTOR_PWM_HZ;
constexpr uint32_t BEMF_SKIP_BEFORE_STEP_US = 2UL * PWM_PERIOD_US;
constexpr uint16_t BEMF_HYST_RAW = 4U;          // ADC counts around Vbat/2
// Current sense: PA15 sees a 1 mOhm shunt amplified 50 V/V -> 50 mV/A.
constexpr uint32_t CURRENT_MV_PER_A = 50UL;
constexpr uint32_t STATE_PERIOD_US = 1000000UL; // 1 Hz motor state report
constexpr uint32_t IMU_RETRY_US = 1000000UL;    // IMU init retry period
constexpr uint32_t CMD_MAX = 16;

// SysTick runs from the 4 MHz core clock with a free-running 24-bit counter.
constexpr uint32_t TICKS_PER_US = 4;
constexpr uint32_t TIME_MASK = 0x00FFFFFFUL;
constexpr uint32_t TIME_HALF = 0x00800000UL;

constexpr uint32_t us_to_ticks(uint32_t us) {
    return us * TICKS_PER_US;
}

struct Step {
    uint8_t high;
    uint8_t low;
    uint8_t floating;
    bool rising; // BEMF zero-cross direction on the floating phase
};

// Standard six-step commutation sequence:
//   step 0: A+ B- (C floats, falling)
//   step 1: A+ C- (B floats, rising)
//   step 2: B+ C- (A floats, falling)
//   step 3: B+ A- (C floats, rising)
//   step 4: C+ A- (B floats, falling)
//   step 5: C+ B- (A floats, rising)
constexpr Step STEPS[6] = {
    {0, 1, 2, false},
    {0, 2, 1, true},
    {1, 2, 0, false},
    {1, 0, 2, true},
    {2, 0, 1, false},
    {2, 1, 0, true},
};

const Pwm& high_pwm(uint8_t phase) {
    switch (phase) {
        case 0: return pwm_hs_a;
        case 1: return pwm_hs_b;
        default: return pwm_hs_c;
    }
}

const Pwm& low_pwm(uint8_t phase) {
    switch (phase) {
        case 0: return pwm_ls_a;
        case 1: return pwm_ls_b;
        default: return pwm_ls_c;
    }
}

const Adc& phase_adc(uint8_t phase) {
    switch (phase) {
        case 0: return adc_phase_a;
        case 1: return adc_phase_b;
        default: return adc_phase_c;
    }
}

uint32_t now_ticks() {
    return (0UL - SYST_CVR) & TIME_MASK;
}

bool reached(uint32_t now, uint32_t deadline) {
    return ((now - deadline) & TIME_MASK) < TIME_HALF;
}

void delay_nops_1us() {
    __asm volatile("nop\nnop\nnop\nnop" :::);
}

void delay_nops_2us() {
    __asm volatile("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop" :::);
}

void outputs_off() {
    (void)pwm_hs_a.set_enabled(false);
    (void)pwm_ls_a.set_enabled(false);
    (void)pwm_hs_b.set_enabled(false);
    (void)pwm_ls_b.set_enabled(false);
    (void)pwm_hs_c.set_enabled(false);
    (void)pwm_ls_c.set_enabled(false);
}

// Turns all outputs off (break-before-make), then switches to the given step:
// high-side switch PWM on one phase, low-side switch on another, third floating.
void apply_step(uint8_t step) {
    outputs_off();
    delay_nops_2us();

    const Step& s = STEPS[step];
    // Only write duty on active outputs: TIM16 CH1 and CH1N share CCR1.
    (void)high_pwm(s.high).set_duty(THROTTLE_PERMILLE);
    (void)low_pwm(s.low).set_duty(1000U);
    // CCR preload would keep the old duty for up to one PWM period; apply now.
    (void)high_pwm(s.high).update_now();
    (void)low_pwm(s.low).update_now();
    (void)high_pwm(s.high).set_enabled(true);
    (void)low_pwm(s.low).set_enabled(true);
}

enum class MotorState : uint8_t {
    Off,
    Align,
    Ramp,
};

// Non-blocking open-loop run: align, then ramp step period 10 ms down to 2 ms.
// update() never waits: all timing is checked against the SysTick time base.
struct Motor {
    MotorState state = MotorState::Off;
    uint8_t step = 0;
    uint32_t period = 0;
    uint32_t align_until = 0;
    uint32_t next_step_at = 0;
    uint32_t step_started_at = 0;
    uint32_t step_period = 0;

    bool is_on() const {
        return state != MotorState::Off;
    }

    bool is_ramping() const {
        return state == MotorState::Ramp;
    }

    void start(uint32_t now) {
        step = 0;
        apply_step(step);
        align_until = now + us_to_ticks(ALIGN_US);
        step_started_at = now;
        step_period = us_to_ticks(STEP_START_US);
        state = MotorState::Align;
        led.set();
    }

    void stop() {
        outputs_off();
        state = MotorState::Off;
        led.clear();
    }

    void update(uint32_t now) {
        if (state == MotorState::Align && reached(now, align_until)) {
            state = MotorState::Ramp;
            period = us_to_ticks(STEP_START_US);
            step_period = period;
            next_step_at = now; // advance to step 1 right away
            step_started_at = now;
        }
        if (state != MotorState::Ramp || !reached(now, next_step_at)) {
            return;
        }

        step = static_cast<uint8_t>((step + 1U) % 6U);
        apply_step(step);
        step_started_at = now;

        // Absolute deadlines keep the commutation rate correct even when an
        // I2C temperature read delays a step by a fraction of a millisecond.
        next_step_at += period;
        if (reached(now, next_step_at + period)) {
            next_step_at = now + period; // stalled for over a period: drop the misses
        }
        step_period = period;

        const uint32_t min_period = us_to_ticks(STEP_MIN_US);
        const uint32_t dec = us_to_ticks(STEP_DEC_US);
        if (period > min_period) {
            period = (period - min_period > dec) ? (period - dec) : min_period;
        }
    }
};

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

void send_value(const char* tag, float value) {
    uart.write(tag);
    print_fixed2(uart, value);
    uart.write("\r\n");
}

void send_temp(float temp_c) {
    send_value("T ", temp_c);
}

void send_motor(bool on) {
    uart.write(on ? "M 1\r\n" : "M 0\r\n");
}

bool parse_motor(const char* cmd, bool& on) {
    if (cmd[0] == 'M' && cmd[1] == ' ' && (cmd[2] == '0' || cmd[2] == '1') &&
        cmd[3] == '\0') {
        on = (cmd[2] == '1');
        return true;
    }
    return false;
}

} // namespace

int main(void) {
    if (!board_init()) {
        uart.write("bldc_open board init failed\r\n");
        for (;;) {
        }
    }

    // SysTick as a free-running 4 MHz time base (no interrupt).
    SYST_RVR = TIME_MASK;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_ENABLE | SYST_CSR_CLKSOURCE;

    uart.write("bldc_open: UART telemetry ready, motor off\r\n");

    bool imu_ok = imu.init();
    uint32_t now = now_ticks();
    uint32_t next_temp_at = now;
    uint32_t next_current_at = now;
    uint32_t next_voltage_at = now;
    uint32_t next_state_at = now + us_to_ticks(STATE_PERIOD_US);
    uint32_t imu_retry_at = now + us_to_ticks(IMU_RETRY_US);
    uint32_t vdda_mv = 0U;
    uint32_t current_sum = 0U, current_count = 0U;
    uint32_t battery_sum = 0U, battery_count = 0U;

    // BEMF zero-cross detection state (open-loop commutation is unchanged).
    uint32_t neutral_raw = 0U;      // raw ADC threshold for Vbat/2
    bool neutral_valid = false;
    uint32_t bemf_count = 0U;       // crossings in the current 100 ms window
    uint8_t bemf_step = 0xFFU;
    bool bemf_have_prev = false;
    bool bemf_prev_above = false;
    bool bemf_detected = false;

    Motor motor;
    char cmd[CMD_MAX];
    uint32_t cmd_len = 0;

    send_motor(false);

    for (;;) {
        now = now_ticks();

        // Dashboard commands (bytes come from the UART RX ring: never waits).
        char c = 0;
        while (uart.read_char(c)) {
            if (c == '\r' || c == '\n') {
                if (cmd_len > 0U) {
                    cmd[cmd_len] = '\0';
                    bool on = false;
                    if (parse_motor(cmd, on)) {
                        if (on && !motor.is_on()) {
                            motor.start(now_ticks());
                        } else if (!on && motor.is_on()) {
                            motor.stop();
                        }
                        // Start each run with fresh zero-cross state.
                        bemf_step = 0xFFU;
                        bemf_have_prev = false;
                        bemf_detected = false;
                        bemf_count = 0U;
                        send_motor(motor.is_on());
                    }
                    cmd_len = 0;
                }
            } else if (cmd_len < CMD_MAX - 1U) {
                cmd[cmd_len++] = c;
            } else {
                cmd_len = 0; // overlong line: drop it
            }
        }

        motor.update(now);

        // BEMF zero-cross detection. The floating phase is sampled inside the
        // high-side PWM on-time after a quarter-step blanking time and compared
        // with the Vbat/2 threshold. The PWM rising edge makes the sample land
        // early in the 16.5 us on-time. Sampling is skipped near a commutation
        // deadline so a wait of up to one PWM period cannot delay a motor step.
        if (!motor.is_ramping()) {
            bemf_step = 0xFFU;
            bemf_have_prev = false;
            bemf_detected = false;
        } else {
            if (motor.step != bemf_step) {
                bemf_step = motor.step;
                bemf_have_prev = false;
                bemf_detected = false;
            }
            const uint32_t elapsed = (now - motor.step_started_at) & TIME_MASK;
            const bool past_blanking = elapsed >= motor.step_period / 4U;
            const uint32_t until_step = (motor.next_step_at - now) & TIME_MASK;
            const bool safe_before_step =
                until_step >= us_to_ticks(BEMF_SKIP_BEFORE_STEP_US);
            const Step& s = STEPS[motor.step];
            if (neutral_valid && past_blanking && safe_before_step) {
                const Adc& adc = phase_adc(s.floating);
                uint16_t raw = 0;
                // Select the channel first, then wait for the high-side pulse so
                // the conversion samples near the start of the PWM on-time.
                bool ok = adc.select_channel() && high_pwm(s.high).wait_high_start();
                if (ok) {
                    delay_nops_1us();
                    ok = adc.start_conversion() && adc.read_result(raw);
                }
                if (ok) {
                    bool above;
                    if (!bemf_have_prev) {
                        above = raw > neutral_raw;
                        bemf_have_prev = true;
                    } else {
                        above = bemf_prev_above;
                        if (static_cast<uint32_t>(raw) > neutral_raw + BEMF_HYST_RAW) {
                            above = true;
                        } else if (static_cast<uint32_t>(raw) + BEMF_HYST_RAW < neutral_raw) {
                            above = false;
                        }
                        if (!bemf_detected) {
                            const bool crossed = s.rising ? (!bemf_prev_above && above)
                                                          : (bemf_prev_above && !above);
                            if (crossed) {
                                bemf_detected = true;
                                bemf_count++;
                            }
                        }
                    }
                    bemf_prev_above = above;
                }
            }
        }

        // Fast raw sampling for the current shunt (5 kHz) and battery divider
        // (1 kHz). Each pass blocks for one conversion only, so motor steps
        // stay on time; averages are formed over the 100 ms telemetry window.
        if (reached(now, next_current_at)) {
            next_current_at += us_to_ticks(CURRENT_SAMPLE_US);
            if (reached(now, next_current_at)) {
                next_current_at = now + us_to_ticks(CURRENT_SAMPLE_US);
            }
            uint16_t raw = 0;
            if (adc_current.read_raw(raw)) {
                current_sum += raw;
                current_count++;
            }
        }
        if (reached(now, next_voltage_at)) {
            next_voltage_at += us_to_ticks(VOLTAGE_SAMPLE_US);
            if (reached(now, next_voltage_at)) {
                next_voltage_at = now + us_to_ticks(VOLTAGE_SAMPLE_US);
            }
            uint16_t raw = 0;
            if (adc_battery.read_raw(raw)) {
                battery_sum += raw;
                battery_count++;
            }
        }

        // Telemetry report, 10 Hz: averaged voltage/current and IMU temperature.
        if (reached(now, next_temp_at)) {
            next_temp_at += us_to_ticks(TEMP_PERIOD_US);
            if (reached(now, next_temp_at)) {
                next_temp_at = now + us_to_ticks(TEMP_PERIOD_US);
            }
            if (!imu_ok) {
                // IMU init blocks for tens of ms, so only retry with the motor off.
                if (!motor.is_on() && reached(now, imu_retry_at)) {
                    imu_ok = imu.init();
                    imu_retry_at = now_ticks() + us_to_ticks(IMU_RETRY_US);
                }
            }
            if (imu_ok) {
                float temp_c = 0.0f;
                if (imu.read_temperature(temp_c)) {
                    send_temp(temp_c);
                } else {
                    imu_ok = false;
                    imu_retry_at = now_ticks() + us_to_ticks(IMU_RETRY_US);
                }
            }

            // Report the averages of the window that just ended.
            if (vdda_mv != 0U && battery_count > 0U) {
                const uint32_t avg_raw =
                    (battery_sum + battery_count / 2U) / battery_count;
                const uint32_t pin_mv =
                    adc_battery.raw_to_mv(static_cast<uint16_t>(avg_raw), vdda_mv);
                const uint32_t battery_mv =
                    (pin_mv * BATTERY_DIV_NUM + BATTERY_DIV_DEN / 2UL) / BATTERY_DIV_DEN;
                send_value("V ", static_cast<float>(battery_mv) / 1000.0f);

                // Zero crossing of the floating phase is Vbat/2. Convert that
                // actual voltage through the phase 118:18 divider to an ADC
                // code so the phase samples can be compared without a division
                // in the sampling path.
                const uint32_t neutral_mv = battery_mv / 2U;
                neutral_raw = (neutral_mv * BATTERY_DIV_DEN * 4095UL +
                               (vdda_mv * BATTERY_DIV_NUM) / 2UL) /
                              (vdda_mv * BATTERY_DIV_NUM);
                neutral_valid = true;
            } else if (battery_count == 0U) {
                (void)adc_battery.init();
            }
            if (vdda_mv != 0U && current_count > 0U) {
                const uint32_t avg_raw =
                    (current_sum + current_count / 2U) / current_count;
                const uint32_t mv =
                    adc_current.raw_to_mv(static_cast<uint16_t>(avg_raw), vdda_mv);
                send_value("I ", static_cast<float>(mv) / static_cast<float>(CURRENT_MV_PER_A));
            } else if (current_count == 0U) {
                (void)adc_current.init();
            }

            // Zero-cross detections in the last 100 ms window -> per second.
            send_value("Z ", static_cast<float>(bemf_count * 10U));
            bemf_count = 0U;

            battery_sum = 0U;
            battery_count = 0U;
            current_sum = 0U;
            current_count = 0U;

            // Refresh VDDA once per window for the raw-to-mV conversion.
            uint32_t vdda = 0U;
            if (adc_current.read_supply_mv(vdda)) {
                vdda_mv = vdda;
            } else {
                vdda_mv = 0U;
                neutral_valid = false;
                (void)adc_current.init();
            }
        }

        // Motor state report, 1 Hz (keeps the dashboard in sync after restarts).
        if (reached(now, next_state_at)) {
            next_state_at += us_to_ticks(STATE_PERIOD_US);
            if (reached(now, next_state_at)) {
                next_state_at = now + us_to_ticks(STATE_PERIOD_US);
            }
            send_motor(motor.is_on());
        }
    }
}
