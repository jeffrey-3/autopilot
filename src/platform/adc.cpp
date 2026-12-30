#include "platform/adc.h"

#include "platform/registers.h"

namespace {

uint32_t port_base(Gpio::Port port) {
    switch (port) {
        case Gpio::Port::A: return GPIOA_BASE;
        case Gpio::Port::B: return GPIOB_BASE;
        case Gpio::Port::C: return GPIOC_BASE;
        case Gpio::Port::H: return GPIOH_BASE;
    }
    return 0U;
}

// Channel 13 is VREFINT (enabled via ADC common CCR VREFEN).
constexpr uint8_t VREF_INT_CHANNEL = 13;
constexpr uint32_t VREF_CAL_MV     = 3300UL;
constexpr uint32_t ADC_FULL_SCALE  = 4095UL; /* 12-bit full-scale code (ST convention) */

constexpr uint32_t POLL_TIMEOUT = 100000UL;

// Coarse busy-wait calibrated for the 4 MHz MSI core clock (~1.1 us per requested us).
void delay_us(uint32_t us) {
    uint32_t count = us + (us / 2U);
    __asm volatile(
        "1:\n"
        "subs %0, %0, #1\n"
        "bne 1b\n"
        : "+r"(count)
        :
        : "cc");
}

bool wait_cr_clear(uint32_t mask) {
    uint32_t timeout = POLL_TIMEOUT;
    while (ADC1_CR & mask) {
        if (timeout-- == 0) {
            return false;
        }
    }
    return true;
}

bool disable_adc() {
    uint32_t cr = ADC1_CR;
    if (cr & ADC_CR_ADSTART) {
        ADC1_CR = (cr & ~ADC_CR_RS_MASK) | ADC_CR_ADSTP;
        if (!wait_cr_clear(ADC_CR_ADSTART)) {
            return false;
        }
    }
    cr = ADC1_CR;
    if (cr & ADC_CR_ADEN) {
        ADC1_CR = (cr & ~ADC_CR_RS_MASK) | ADC_CR_ADDIS;
        if (!wait_cr_clear(ADC_CR_ADEN)) {
            return false;
        }
    }
    return wait_cr_clear(ADC_CR_ADCAL);
}

__attribute__((always_inline)) inline bool select_channel(uint8_t channel) {
    if (channel > 14U) {
        return false;
    }

    uint32_t cr = ADC1_CR;
    if ((cr & ADC_CR_ADEN) == 0U) {
        return false;
    }
    if ((cr & ADC_CR_ADSTART) && !wait_cr_clear(ADC_CR_ADSTART)) {
        cr = ADC1_CR;
        ADC1_CR = (cr & ~ADC_CR_RS_MASK) | ADC_CR_ADSTP;
        (void)wait_cr_clear(ADC_CR_ADSTART);
        return false;
    }

    // Clear CCRDY before changing channel selection, then wait for CCRDY before ADSTART.
    ADC1_ISR    = ADC_ISR_CCRDY | ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    ADC1_CHSELR = 1UL << channel;

    uint32_t timeout = POLL_TIMEOUT;
    while ((ADC1_ISR & ADC_ISR_CCRDY) == 0) {
        if (timeout-- == 0) {
            return false;
        }
    }
    return true;
}

__attribute__((always_inline)) inline bool start_conversion() {
    uint32_t cr = ADC1_CR;
    if ((cr & ADC_CR_ADEN) == 0U) {
        return false;
    }
    ADC1_ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    cr = ADC1_CR;
    ADC1_CR = (cr & ~ADC_CR_RS_MASK) | ADC_CR_ADSTART;
    return true;
}

__attribute__((always_inline)) inline bool read_result(uint16_t& raw) {
    uint32_t timeout = POLL_TIMEOUT;
    while ((ADC1_ISR & ADC_ISR_EOC) == 0) {
        if (timeout-- == 0) {
            uint32_t cr = ADC1_CR;
            ADC1_CR = (cr & ~ADC_CR_RS_MASK) | ADC_CR_ADSTP;
            (void)wait_cr_clear(ADC_CR_ADSTART);
            return false;
        }
    }

    raw = static_cast<uint16_t>(ADC1_DR & 0xFFFFUL);
    ADC1_ISR = ADC_ISR_EOS | ADC_ISR_OVR;
    return true;
}

bool convert_channel(uint8_t channel, uint16_t& raw) {
    return select_channel(channel) && start_conversion() && read_result(raw);
}

} // namespace

bool Adc::init(SampleTime sample_time, bool fast_group) const {
    const uint32_t base = port_base(port_);
    if (channel_ < 0 || base == 0U) {
        return false;
    }

    RCC_AHB2ENR |= (1UL << static_cast<uint32_t>(port_));
    RCC_APB2ENR |= RCC_APB2ENR_ADCEN;
    volatile uint32_t clock_sync = RCC_AHB2ENR | RCC_APB2ENR;
    (void)clock_sync; /* dummy reads so clock enables take effect */

    if (!disable_adc()) {
        return false;
    }

    // Use HSI16 (16 MHz) as asynchronous ADC kernel clock, prescaler /1.
    RCC_CR |= RCC_CR_HSION;
    uint32_t timeout = POLL_TIMEOUT;
    while ((RCC_CR & RCC_CR_HSIRDY) == 0U) {
        if (timeout-- == 0U) {
            return false;
        }
    }
    RCC_CCIPR = (RCC_CCIPR & ~RCC_CCIPR_ADCSEL_MASK) | RCC_CCIPR_ADCSEL_HSI;

    const uint32_t pin_shift = static_cast<uint32_t>(pin_) * 2U;
    GPIO_MODER(base) = (GPIO_MODER(base) & ~(3UL << pin_shift)) |
                       (GPIO_MODER_MODE_ANALOG << pin_shift);
    GPIO_PUPDR(base) &= ~(3UL << pin_shift); /* no internal pull-up/down */

    // Enable ADC voltage regulator and wait tADCVREG_STUP (>=20 us, margin added).
    uint32_t cr = ADC1_CR;
    ADC1_CR = (cr & ~ADC_CR_RS_MASK) | ADC_CR_ADVREGEN;
    delay_us(30);
    if ((ADC1_CR & ADC_CR_ADVREGEN) == 0) {
        return false;
    }

    // CFGR1 = 0: single conversion, software trigger, 12-bit right-aligned,
    // CHSELRMOD = 0 (bit per channel in CHSELR), DMA and AUTOFF disabled.
    ADC1_CFGR1 = 0;
    ADC1_CFGR2 = 0; /* asynchronous clock, no additional prescaling */

    // Map this channel to SMP1 (slow) or SMP2 (fast). Keep the other group and
    // the other channels' selections so slow and fast channels can coexist.
    uint32_t smpr = ADC1_SMPR;
    const uint32_t sel_bit = 1UL << (ADC_SMPR_SMPSEL_Pos + static_cast<uint32_t>(channel_));
    if (fast_group) {
        smpr = (smpr & ~ADC_SMPR_SMP2_MASK) |
               (static_cast<uint32_t>(sample_time) << ADC_SMPR_SMP2_Pos);
        smpr |= sel_bit;
    } else {
        smpr = (smpr & ~ADC_SMPR_SMP1_MASK) | static_cast<uint32_t>(sample_time);
        smpr &= ~sel_bit;
    }
    ADC1_SMPR = smpr;

    ADC1_CCR = (ADC1_CCR & ~ADC_CCR_PRESC_MASK) | ADC_CCR_VREFEN;
    delay_us(20); /* VREFINT startup (~12 us required) */

    // Self-calibration: ADEN = 0, ADVREGEN = 1, AUTOFF = 0, DMAEN = 0.
    ADC1_ISR = ADC_ISR_EOCAL | ADC_ISR_ADRDY | ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    cr = ADC1_CR;
    ADC1_CR = (cr & ~ADC_CR_RS_MASK) | ADC_CR_ADCAL;
    if (!wait_cr_clear(ADC_CR_ADCAL)) {
        return false;
    }
    ADC1_ISR = ADC_ISR_EOCAL;

    // Calibration logic can clear ADEN if set within 4 fADC cycles of calibration;
    // delay first and re-assert ADEN until ADRDY is seen (ST HAL workaround).
    delay_us(5);
    ADC1_ISR = ADC_ISR_ADRDY;
    timeout = POLL_TIMEOUT;
    for (;;) {
        cr = ADC1_CR;
        if ((cr & ADC_CR_ADEN) == 0) {
            ADC1_CR = (cr & ~ADC_CR_RS_MASK) | ADC_CR_ADEN;
        }
        if ((ADC1_ISR & ADC_ISR_ADRDY) && (ADC1_CR & ADC_CR_ADEN)) {
            break;
        }
        if (timeout-- == 0) {
            return false;
        }
    }

    delay_us(20); /* let VREFINT path settle with ADC enabled */
    return true;
}

bool Adc::select_channel() const {
    if (channel_ < 0) {
        return false;
    }
    return ::select_channel(static_cast<uint8_t>(channel_));
}

bool Adc::start_conversion() const {
    if (channel_ < 0) {
        return false;
    }
    return ::start_conversion();
}

bool Adc::read_result(uint16_t& raw) const {
    if (channel_ < 0) {
        return false;
    }
    return ::read_result(raw);
}

bool Adc::read_raw(uint16_t& raw) const {
    if (channel_ < 0) {
        return false;
    }
    return convert_channel(static_cast<uint8_t>(channel_), raw);
}

bool Adc::read_supply_mv(uint32_t& vdda_mv) const {
    uint16_t vref_raw = 0;
    // Plausible VREFINT window (VDDA ~1.24 V to ~4.95 V) rejects glitches and
    // guarantees vdda_mv * raw stays well inside uint32_t.
    if (!convert_channel(VREF_INT_CHANNEL, vref_raw) || vref_raw < 1000U || vref_raw > 4000U) {
        return false;
    }

    const uint32_t vref_cal =
        static_cast<uint32_t>(*reinterpret_cast<const volatile uint16_t*>(VREFINT_CAL_ADDR));
    // VREF+ (mV) = 3300 mV * VREFINT_CAL / VREFINT_DATA.
    vdda_mv = VREF_CAL_MV;
    if (vref_cal != 0U && vref_cal != 0xFFFFU) {
        vdda_mv = (VREF_CAL_MV * vref_cal + vref_raw / 2U) / vref_raw;
    }
    return true;
}

uint32_t Adc::raw_to_mv(uint16_t raw, uint32_t vdda_mv) const {
    return (vdda_mv * static_cast<uint32_t>(raw) + ADC_FULL_SCALE / 2U) / ADC_FULL_SCALE;
}

bool Adc::read_mv(uint32_t& mv) const {
    uint32_t vdda_mv = 0;
    uint16_t raw = 0;
    if (!read_supply_mv(vdda_mv) || !read_raw(raw)) {
        return false;
    }
    mv = raw_to_mv(raw, vdda_mv);
    return true;
}
