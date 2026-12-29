#include "board/bldc_open/board.h"
#include "platform/registers.h"

namespace {

constexpr uint16_t THROTTLE_PERMILLE = 100; // 10 % duty on the high side

// Open-loop timing. The rotor is not sensed at all.
constexpr uint32_t ALIGN_US = 1000000UL;       // 1 s rotor alignment
constexpr uint32_t STEP_START_US = 10000UL;    // first ramp step period
constexpr uint32_t STEP_MIN_US = 2000UL;       // final step period (500 steps/s)
constexpr uint32_t STEP_DEC_US = 10UL;         // period decrease per step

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
};

// Standard six-step commutation sequence:
//   step 0: A+ B-
//   step 1: A+ C-
//   step 2: B+ C-
//   step 3: B+ A-
//   step 4: C+ A-
//   step 5: C+ B-
constexpr Step STEPS[6] = {
    {0, 1},
    {0, 2},
    {1, 2},
    {1, 0},
    {2, 0},
    {2, 1},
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

uint32_t now_ticks() {
    return (0UL - SYST_CVR) & TIME_MASK;
}

bool reached(uint32_t now, uint32_t deadline) {
    return ((now - deadline) & TIME_MASK) < TIME_HALF;
}

void wait_until(uint32_t deadline) {
    while (!reached(now_ticks(), deadline)) {
    }
}

void delay_nops_2us() {
    __asm volatile("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop" :::);
}

// Turns all outputs off (break-before-make), then switches to the given step:
// high-side switch PWM on one phase, low-side switch on another, third floating.
void apply_step(uint8_t step) {
    (void)pwm_hs_a.set_enabled(false);
    (void)pwm_ls_a.set_enabled(false);
    (void)pwm_hs_b.set_enabled(false);
    (void)pwm_ls_b.set_enabled(false);
    (void)pwm_hs_c.set_enabled(false);
    (void)pwm_ls_c.set_enabled(false);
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

    uart.write("bldc_open: align 1 s, ramp 10 ms to 2 ms per step, 10 % duty\r\n");

    uint8_t step = 0;
    apply_step(step);

    // Hold step 0 so the rotor moves to a known position.
    wait_until(now_ticks() + us_to_ticks(ALIGN_US));

    uint32_t period = us_to_ticks(STEP_START_US);
    const uint32_t min_period = us_to_ticks(STEP_MIN_US);
    const uint32_t dec = us_to_ticks(STEP_DEC_US);

    for (;;) {
        step = static_cast<uint8_t>((step + 1U) % 6U);
        apply_step(step);
        led.toggle();

        wait_until(now_ticks() + period);

        if (period > min_period) {
            period = (period - min_period > dec) ? (period - dec) : min_period;
        }
    }
}
