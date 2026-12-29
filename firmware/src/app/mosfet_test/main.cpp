#include "board/mosfet_test/board.h"
#include "platform/registers.h"

namespace {

// SysTick runs from the 4 MHz MSI core clock, 24-bit down counter.
constexpr uint32_t CORE_CLOCK_HZ = 4000000UL;
constexpr uint32_t TICKS_MASK = 0x00FFFFFFUL;
constexpr uint32_t MAX_DELAY_MS = 3000UL; // one 24-bit SysTick span is 4.19 s
constexpr uint32_t STATE_HOLD_MS = 2000UL;

void delay_ms(uint32_t ms) {
    while (ms > 0UL) {
        const uint32_t chunk = (ms > MAX_DELAY_MS) ? MAX_DELAY_MS : ms;
        SYST_RVR = TICKS_MASK;
        SYST_CVR = 0UL;
        const uint32_t target = chunk * (CORE_CLOCK_HZ / 1000UL);
        while (((0UL - SYST_CVR) & TICKS_MASK) < target) {
        }
        ms -= chunk;
    }
}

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

// Break-before-make: turn every gate-driver input off and let it settle.
void all_off() {
    (void)pwm_hs_a.set_enabled(false);
    (void)pwm_ls_a.set_enabled(false);
    (void)pwm_hs_b.set_enabled(false);
    (void)pwm_ls_b.set_enabled(false);
    (void)pwm_hs_c.set_enabled(false);
    (void)pwm_ls_c.set_enabled(false);
    __asm volatile("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop" :::);
}

// Holds one phase high-side switch on at 100 % duty; all other outputs off.
void set_high(uint8_t phase) {
    all_off();
    const Pwm& p = high_pwm(phase);
    (void)p.set_duty(1000U);
    (void)p.update_now();
    (void)p.set_enabled(true);
}

// Turns one phase high-side switch off and holds low-side switch on at 100 %.
void set_low(uint8_t phase) {
    all_off();
    const Pwm& p = low_pwm(phase);
    (void)p.set_duty(1000U);
    (void)p.update_now();
    (void)p.set_enabled(true);
}

// Both outputs off; the phase is floating.
void set_float(uint8_t) {
    all_off();
}

void write_state(char phase, const char* state) {
    uart.write_char(phase);
    uart.write_char(' ');
    uart.write(state);
    uart.write("\r\n");
}

} // namespace

int main(void) {
    if (!board_init()) {
        uart.write("mosfet_test board init failed\r\n");
        for (;;) {
        }
    }

    SYST_RVR = TICKS_MASK;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_ENABLE | SYST_CSR_CLKSOURCE;

    uart.write("mosfet_test: A/B/C high, float, low, 2 s each\r\n");

    const char phase_name[3] = {'A', 'B', 'C'};
    for (;;) {
        for (uint8_t phase = 0; phase < 3U; ++phase) {
            set_high(phase);
            write_state(phase_name[phase], "high");
            delay_ms(STATE_HOLD_MS);
            led.toggle();

            set_float(phase);
            write_state(phase_name[phase], "float");
            delay_ms(STATE_HOLD_MS);
            led.toggle();

            set_low(phase);
            write_state(phase_name[phase], "low");
            delay_ms(STATE_HOLD_MS);
            led.toggle();
        }
    }
}
