#include "platform/pwm.h"

#include "platform/registers.h"

namespace {

// MSI runs at 4 MHz out of reset; AHB and APB1/APB2 prescalers are /1, so the
// timer kernel clock is 4 MHz (APB prescaler = 1 means timer clock = PCLK).
constexpr uint32_t TIMER_CLOCK_HZ = 4000000UL;
constexpr uint32_t MAX_ARR = 65534UL; /* leave room for 100 % duty (CCR = ARR + 1) */

constexpr uint32_t AF1_TIM = 1UL;
constexpr uint32_t AF14_TIM = 14UL;

uint32_t port_base(Gpio::Port port) {
    switch (port) {
        case Gpio::Port::A: return GPIOA_BASE;
        case Gpio::Port::B: return GPIOB_BASE;
        case Gpio::Port::C: return GPIOC_BASE;
        case Gpio::Port::H: return GPIOH_BASE;
    }
    return 0U;
}

uint32_t timer_base(Pwm::Timer timer) {
    switch (timer) {
        case Pwm::Timer::TIM1:  return TIM1_BASE;
        case Pwm::Timer::TIM2:  return TIM2_BASE;
        case Pwm::Timer::TIM16: return TIM16_BASE;
        case Pwm::Timer::TIM17: return TIM17_BASE;
    }
    return 0U;
}

bool is_advanced_timer(Pwm::Timer timer) {
    return timer != Pwm::Timer::TIM2;
}

uint32_t timer_af(Pwm::Timer timer) {
    return (timer == Pwm::Timer::TIM1 || timer == Pwm::Timer::TIM2) ? AF1_TIM : AF14_TIM;
}

bool pin_matches(Pwm::Timer timer, uint8_t channel, Gpio::Port port, uint8_t pin,
                 bool complementary) {
    if (complementary) {
        return timer == Pwm::Timer::TIM16 && channel == 1U &&
               port == Gpio::Port::B && pin == 6U;
    }
    switch (timer) {
    case Pwm::Timer::TIM1:
        return port == Gpio::Port::A &&
               ((channel == 1U && pin == 8U) || (channel == 2U && pin == 9U) ||
                (channel == 3U && pin == 10U) || (channel == 4U && pin == 11U));
    case Pwm::Timer::TIM2:
        if (port == Gpio::Port::A) {
            if (channel == 1U) return pin == 0U || pin == 5U || pin == 15U;
            if (channel == 2U) return pin == 1U;
            if (channel == 3U) return pin == 2U;
            if (channel == 4U) return pin == 3U;
        }
        if (port == Gpio::Port::B) {
            if (channel == 2U) return pin == 3U;
        }
        return false;
    case Pwm::Timer::TIM16:
        return channel == 1U &&
               ((port == Gpio::Port::A && pin == 6U) ||
                (port == Gpio::Port::B && pin == 8U));
    case Pwm::Timer::TIM17:
        return channel == 1U && port == Gpio::Port::A && pin == 7U;
    }
    return false;
}

// Chooses prescaler and auto-reload values for the requested frequency.
// Returns false if the frequency is out of range for a 16-bit timer.
bool compute_timing(uint32_t freq_hz, uint32_t& psc, uint32_t& arr) {
    if (freq_hz == 0UL || freq_hz > TIMER_CLOCK_HZ / 2UL) {
        return false;
    }

    uint32_t presc = 0;
    uint32_t ticks = (TIMER_CLOCK_HZ + freq_hz / 2UL) / freq_hz;
    while (ticks > MAX_ARR + 1UL) {
        if (presc == 0xFFFFUL) {
            return false;
        }
        ++presc;
        const uint32_t denom = freq_hz * (presc + 1UL);
        ticks = (TIMER_CLOCK_HZ + denom / 2UL) / denom;
    }
    if (ticks < 2UL) {
        return false;
    }

    psc = presc;
    arr = ticks - 1UL;
    return true;
}

void configure_af_pin(Gpio::Port port, uint8_t pin, uint32_t af) {
    const uint32_t base = port_base(port);
    const uint32_t shift = static_cast<uint32_t>(pin) * 2U;

    RCC_AHB2ENR |= (1UL << static_cast<uint32_t>(port));
    (void)RCC_AHB2ENR; /* dummy read to ensure clock enable takes effect */

    GPIO_MODER(base) = (GPIO_MODER(base) & ~(3UL << shift)) |
                       (GPIO_MODER_MODE_AF << shift);
    GPIO_OTYPER(base) &= ~(1UL << pin); /* push-pull */
    GPIO_OSPEEDR(base) = (GPIO_OSPEEDR(base) & ~(3UL << shift)) |
                         (GPIO_OSPEEDR_HIGH << shift);
    GPIO_PUPDR(base) &= ~(3UL << shift); /* no pull-up/down */

    const uint32_t afr_shift = static_cast<uint32_t>(pin % 8U) * 4U;
    if (pin < 8U) {
        GPIO_AFRL(base) = (GPIO_AFRL(base) & ~(0xFUL << afr_shift)) | (af << afr_shift);
    } else {
        GPIO_AFRH(base) = (GPIO_AFRH(base) & ~(0xFUL << afr_shift)) | (af << afr_shift);
    }
}

void enable_timer_clock(Pwm::Timer timer) {
    switch (timer) {
    case Pwm::Timer::TIM1:
        RCC_APB2ENR |= RCC_APB2ENR_TIM1EN;
        (void)RCC_APB2ENR;
        break;
    case Pwm::Timer::TIM2:
        RCC_APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
        (void)RCC_APB1ENR1;
        break;
    case Pwm::Timer::TIM16:
        RCC_APB2ENR |= RCC_APB2ENR_TIM16EN;
        (void)RCC_APB2ENR;
        break;
    case Pwm::Timer::TIM17:
        RCC_APB2ENR |= RCC_APB2ENR_TIM17EN;
        (void)RCC_APB2ENR;
        break;
    }
}

} // namespace

bool Pwm::init() const {
    const uint32_t base = timer_base(timer_);
    if (base == 0U || port_base(port_) == 0U || channel_ < 1U || channel_ > 4U) {
        return false;
    }
    if (!pin_matches(timer_, channel_, port_, pin_, complementary_)) {
        return false;
    }

    uint32_t psc = 0;
    uint32_t arr = 0;
    if (!compute_timing(freq_hz_, psc, arr)) {
        return false;
    }

    enable_timer_clock(timer_);
    configure_af_pin(port_, pin_, timer_af(timer_));

    TIM_CR1(base) &= ~TIM_CR1_CEN;

    /* Output compare mode: PWM mode 1 (high while CNT < CCR), preload enabled. */
    const uint32_t ccmr_offset = (channel_ <= 2U) ? TIM_CCMR1_OFFSET : TIM_CCMR2_OFFSET;
    const uint32_t ccmr_shift = static_cast<uint32_t>((channel_ - 1U) % 2U) * 8U;
    const uint32_t ccmr_ocm_shift = ccmr_shift + 4U;
    const uint32_t ccmr_ocpe_bit = 1UL << (ccmr_shift + 3U);
    REG32(base + ccmr_offset) =
        (REG32(base + ccmr_offset) & ~(0x7UL << ccmr_ocm_shift)) | ccmr_ocpe_bit |
        (TIM_OCM_PWM1 << ccmr_ocm_shift);

    /* Output enable. When only OCxN is enabled (CCxE=0, CCxNE=1), the timer does
       not invert the reference: with CCxNP=0 the pin follows OCxREF, so the
       pin is high while CNT < CCR, the same as the main outputs. */
    const uint32_t ccer_shift = static_cast<uint32_t>(channel_ - 1U) * 4U;
    if (complementary_) {
        const uint32_t n_shift = ccer_shift + 2U;
        TIM_CCER(base) = (TIM_CCER(base) & ~(0x3UL << n_shift)) | (1UL << n_shift);
    } else {
        TIM_CCER(base) = (TIM_CCER(base) & ~(0x3UL << ccer_shift)) | (1UL << ccer_shift);
    }

    /* Advanced timers need main output enable (BDTR.MOE). */
    if (is_advanced_timer(timer_)) {
        TIM_BDTR(base) |= TIM_BDTR_MOE;
    }

    TIM_PSC(base) = psc;
    TIM_ARR(base) = arr;
    TIM_CCR(base, channel_) = 0;

    /* Load PSC/ARR/CCR preloads immediately, then start the counter. */
    TIM_EGR(base) = TIM_EGR_UG;
    TIM_CR1(base) = TIM_CR1_ARPE | TIM_CR1_CEN;
    return true;
}

bool Pwm::set_duty(uint16_t permille) const {
    const uint32_t base = timer_base(timer_);
    if (base == 0U || channel_ < 1U || channel_ > 4U || permille > 1000U) {
        return false;
    }

    uint32_t psc = 0;
    uint32_t arr = 0;
    if (!compute_timing(freq_hz_, psc, arr)) {
        return false;
    }

    /* PWM mode 1: CCR = ARR + 1 gives 100 % high (CNT < CCR always true). */
    const uint32_t ccr = ((arr + 1UL) * static_cast<uint32_t>(permille)) / 1000UL;
    TIM_CCR(base, channel_) = ccr;
    return true;
}

bool Pwm::set_enabled(bool enabled) const {
    const uint32_t base = timer_base(timer_);
    if (base == 0U || channel_ < 1U || channel_ > 4U) {
        return false;
    }

    const uint32_t shift = static_cast<uint32_t>(channel_ - 1U) * 4U +
                           (complementary_ ? 2U : 0U);
    const uint32_t bit = 1UL << shift;
    if (enabled) {
        TIM_CCER(base) |= bit;
    } else {
        TIM_CCER(base) &= ~bit;
    }
    return true;
}

bool Pwm::update_now() const {
    const uint32_t base = timer_base(timer_);
    if (base == 0U) {
        return false;
    }
    TIM_EGR(base) = TIM_EGR_UG;
    return true;
}

bool Pwm::on_time_active(uint32_t min_remaining_ticks) const {
    const uint32_t base = timer_base(timer_);
    if (base == 0U || channel_ < 1U || channel_ > 4U) {
        return false;
    }
    const uint32_t ccr = TIM_CCR(base, channel_) & 0xFFFFUL;
    const uint32_t cnt = TIM_CNT(base) & 0xFFFFUL;
    return cnt < ccr && (ccr - cnt) >= min_remaining_ticks;
}

bool Pwm::wait_high_start() const {
    const uint32_t base = timer_base(timer_);
    if (base == 0U || channel_ < 1U || channel_ > 4U) {
        return false;
    }
    const uint32_t ccr = TIM_CCR(base, channel_);
    if (ccr == 0U) {
        return false;
    }

    uint32_t guard = 1000000UL;
    while ((TIM_CNT(base) & 0xFFFFUL) < ccr) {
        if (guard-- == 0UL) {
            return false;
        }
    }
    while ((TIM_CNT(base) & 0xFFFFUL) >= ccr) {
        if (guard-- == 0UL) {
            return false;
        }
    }
    return true;
}
