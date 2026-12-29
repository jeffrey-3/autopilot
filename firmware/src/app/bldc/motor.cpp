#include "app/bldc/motor.h"

#include "board/bldc/board.h"
#include "platform/registers.h"

namespace {

constexpr uint16_t THROTTLE_PERMILLE = 100; // 10 % throttle

// SysTick runs from the 4 MHz core clock with a free-running 24-bit counter.
constexpr uint32_t TICKS_PER_US = 4;
constexpr uint32_t TIME_MASK = 0x00FFFFFFUL;
constexpr uint32_t TIME_HALF = 0x00800000UL;

constexpr uint32_t us_to_ticks(uint32_t us) {
    return us * TICKS_PER_US;
}

constexpr uint32_t ALIGN_US = 200000UL;       // rotor alignment time
constexpr uint32_t FORCED_START_US = 20000UL; // first forced step period
constexpr uint32_t FORCED_MIN_US = 2500UL;    // fastest forced step period
constexpr uint32_t FORCED_RAMP_US = 100UL;    // period decrease per step
constexpr uint32_t NEUTRAL_REFRESH_US = 20000UL;
constexpr uint32_t NEUTRAL_REFRESH_MIN_STEP_US = 4000UL;
constexpr uint32_t MIN_STEP_US = 500UL;
constexpr uint32_t MAX_STEP_US = 200000UL;
constexpr uint32_t ZC_TIMEOUT_FACTOR = 2UL; // step timeouts = 2 x step period

constexpr uint32_t PWM_PERIOD_US = 1000000UL / MOTOR_PWM_HZ;
constexpr uint32_t SKIP_SAMPLE_BEFORE_COMMUTATE_US = 2UL * PWM_PERIOD_US;

struct Step {
    uint8_t high;
    uint8_t low;
    uint8_t floating;
    bool rising; // BEMF zero-crossing direction on the floating phase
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

uint32_t elapsed_since(uint32_t now, uint32_t start) {
    return (now - start) & TIME_MASK;
}

uint32_t clamp_period(uint32_t ticks) {
    const uint32_t min_ticks = us_to_ticks(MIN_STEP_US);
    const uint32_t max_ticks = us_to_ticks(MAX_STEP_US);
    if (ticks < min_ticks) {
        return min_ticks;
    }
    if (ticks > max_ticks) {
        return max_ticks;
    }
    return ticks;
}

void delay_nops_1us() {
    __asm volatile("nop\nnop\nnop\nnop" :::);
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

// Samples `adc` during the high-side PWM on-time of `hpwm`. The ADC channel
// must already be selected. wait_high_start() returns at the start of the high
// pulse, so the conversion samples well inside the on-time; read_result() may
// finish after the pulse because the ADC holds the sampled voltage.
bool sample_selected(const Pwm& hpwm, const Adc& adc, uint16_t& raw) {
    if (!hpwm.wait_high_start()) {
        return false;
    }
    delay_nops_1us();
    if (!adc.start_conversion()) {
        return false;
    }
    return adc.read_result(raw);
}

} // namespace

bool BldcMotor::measure_neutral() {
    const Step& s = STEPS[step_];
    const Adc& high_adc = phase_adc(s.high);
    const Adc& float_adc = phase_adc(s.floating);
    const uint32_t now = now_ticks();
    neutral_at_ = now;

    uint16_t raw = 0;
    bool ok = high_adc.select_channel();
    if (ok) {
        ok = sample_selected(high_pwm(s.high), high_adc, raw);
    }
    // Always restore the floating-phase selection for zero-crossing samples.
    ok = float_adc.select_channel() && ok;
    if (!ok) {
        return false;
    }

    // During PWM on-time: high phase is at VBUS, low phase near 0 V, so the
    // floating phase crosses VBUS/2 at zero crossing.
    neutral_ = static_cast<uint16_t>(raw / 2U);
    neutral_valid_ = true;
    return true;
}

bool BldcMotor::sample_floating(uint16_t& raw) const {
    const Step& s = STEPS[step_];
    return sample_selected(high_pwm(s.high), phase_adc(s.floating), raw);
}

void BldcMotor::advance() {
    const uint32_t now = now_ticks();
    const uint32_t elapsed = elapsed_since(now, step_start_);

    if (mode_ == Mode::Closed) {
        step_period_ = clamp_period(elapsed);
    } else if (mode_ == Mode::Align) {
        mode_ = Mode::Forced;
        forced_period_ = us_to_ticks(FORCED_START_US);
    }

    step_ = static_cast<uint8_t>((step_ + 1U) % 6U);
    apply_step(step_);
    const Step& s = STEPS[step_];
    (void)phase_adc(s.floating).select_channel();

    step_start_ = now;
    have_prev_ = false;
    deadline_valid_ = false;

    if (mode_ == Mode::Forced) {
        step_period_ = forced_period_;
        commutate_at_ = now + forced_period_;
        deadline_valid_ = true;

        const uint32_t ramp = us_to_ticks(FORCED_RAMP_US);
        const uint32_t min_period = us_to_ticks(FORCED_MIN_US);
        if (forced_period_ > min_period + ramp) {
            forced_period_ -= ramp;
        } else {
            forced_period_ = min_period;
        }
    }

    blank_until_ = now + step_period_ / 4U;

    // Refresh VBUS/2 only at low speed so the measurement does not delay
    // zero-crossing samples at high electrical speed.
    if (mode_ != Mode::Align &&
        step_period_ >= us_to_ticks(NEUTRAL_REFRESH_MIN_STEP_US) &&
        elapsed_since(now, neutral_at_) >= us_to_ticks(NEUTRAL_REFRESH_US)) {
        (void)measure_neutral();
    }
}

void BldcMotor::run() {
    // SysTick as a free-running 4 MHz time base (no interrupt).
    SYST_RVR = TIME_MASK;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_ENABLE | SYST_CSR_CLKSOURCE;

    step_ = 0;
    mode_ = Mode::Align;
    apply_step(step_);
    (void)phase_adc(STEPS[step_].floating).select_channel();

    step_start_ = now_ticks();
    step_period_ = us_to_ticks(FORCED_START_US);
    forced_period_ = step_period_;
    neutral_ = 0;
    neutral_valid_ = false;
    neutral_at_ = 0;
    prev_sample_at_ = 0;
    deadline_valid_ = true;
    commutate_at_ = step_start_ + us_to_ticks(ALIGN_US);
    blank_until_ = step_start_;
    have_prev_ = false;
    prev_above_ = false;

    for (;;) {
        const uint32_t now = now_ticks();

        if (deadline_valid_ && reached(now, commutate_at_)) {
            advance();
            continue;
        }

        if (mode_ == Mode::Align) {
            if (!neutral_valid_) {
                (void)measure_neutral();
            }
            continue;
        }

        if (mode_ == Mode::Closed) {
            if (deadline_valid_) {
                continue; // waiting for the ZC-derived commutation time
            }
            if (elapsed_since(now, step_start_) > step_period_ * ZC_TIMEOUT_FACTOR) {
                // Lost sync: fall back to forced commutation at the same period.
                mode_ = Mode::Forced;
                uint32_t p = step_period_;
                const uint32_t min_period = us_to_ticks(FORCED_MIN_US);
                const uint32_t max_period = us_to_ticks(FORCED_START_US);
                if (p < min_period) p = min_period;
                if (p > max_period) p = max_period;
                forced_period_ = p;
                advance();
                continue;
            }
        }

        // Do not start a sample that could overrun a scheduled commutation.
        if (deadline_valid_ &&
            ((commutate_at_ - now) & TIME_MASK) < us_to_ticks(SKIP_SAMPLE_BEFORE_COMMUTATE_US)) {
            continue;
        }

        if (!neutral_valid_) {
            (void)measure_neutral();
            continue;
        }

        if (!reached(now, blank_until_)) {
            continue; // wait until the demagnetization blanking time ends
        }

        uint16_t raw = 0;
        if (!sample_floating(raw)) {
            continue;
        }
        const uint32_t sample_at = now_ticks();

        const bool above = raw > neutral_;
        if (have_prev_) {
            const bool rising = STEPS[step_].rising;
            const bool crossed = rising ? (!prev_above_ && above) : (prev_above_ && !above);
            if (crossed) {
                // The crossing lies between the two samples; use their midpoint.
                const uint32_t interval = elapsed_since(sample_at, prev_sample_at_);
                const uint32_t zc_at = prev_sample_at_ + interval / 2U;
                commutate_at_ = zc_at + step_period_ / 2U; // wait 30 electrical degrees
                deadline_valid_ = true;
                mode_ = Mode::Closed;
                continue;
            }
        }
        prev_above_ = above;
        prev_sample_at_ = sample_at;
        have_prev_ = true;
    }
}
