#include "board/mosfet_test/board.h"
#include "platform/registers.h"

namespace {

// SysTick runs from the 4 MHz MSI core clock, 24-bit down counter.
constexpr uint32_t CORE_CLOCK_HZ = 4000000UL;
constexpr uint32_t TICKS_MASK = 0x00FFFFFFUL;
constexpr uint32_t MAX_DELAY_MS = 3000UL; // one 24-bit SysTick span is 4.19 s
constexpr uint32_t STATE_HOLD_MS = 5000UL;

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

// Turns all three high-side switches on at 100 % duty; low sides off.
void set_all_high() {
    all_off();
    (void)pwm_hs_a.set_duty(1000U);
    (void)pwm_hs_b.set_duty(1000U);
    (void)pwm_hs_c.set_duty(1000U);
    (void)pwm_hs_a.update_now();
    (void)pwm_hs_b.update_now();
    (void)pwm_hs_c.update_now();
    (void)pwm_hs_a.set_enabled(true);
    (void)pwm_hs_b.set_enabled(true);
    (void)pwm_hs_c.set_enabled(true);
}

// Turns all three low-side switches on at 100 % duty; high sides off.
void set_all_low() {
    all_off();
    (void)pwm_ls_a.set_duty(1000U);
    (void)pwm_ls_b.set_duty(1000U);
    (void)pwm_ls_c.set_duty(1000U);
    (void)pwm_ls_a.update_now();
    (void)pwm_ls_b.update_now();
    (void)pwm_ls_c.update_now();
    (void)pwm_ls_a.set_enabled(true);
    (void)pwm_ls_b.set_enabled(true);
    (void)pwm_ls_c.set_enabled(true);
}

// All six outputs off; every phase is floating.
void set_all_float() {
    all_off();
}

void write_state(const char* state) {
    uart.write("all ");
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

    uart.write("mosfet_test: all A/B/C high, float, low, 5 s each\r\n");

    for (;;) {
        set_all_high();
        write_state("high");
        delay_ms(STATE_HOLD_MS);
        led.toggle();

        set_all_float();
        write_state("float");
        delay_ms(STATE_HOLD_MS);
        led.toggle();

        set_all_low();
        write_state("low");
        delay_ms(STATE_HOLD_MS);
        led.toggle();
    }
}
