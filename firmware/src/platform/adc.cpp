#include "platform/adc.h"

#include "platform/registers.h"

namespace {

constexpr uint8_t PB4_PIN = 4;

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

} // namespace

Adc::Adc(uint8_t channel) : channel_(channel) {}

bool Adc::init() const {
    RCC_AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    RCC_APB2ENR |= RCC_APB2ENR_ADCEN;
    volatile uint32_t clock_sync = RCC_AHB2ENR | RCC_APB2ENR;
    (void)clock_sync; /* dummy reads so clock enables take effect */

    const uint32_t pin_shift = static_cast<uint32_t>(PB4_PIN) * 2U;
    GPIO_MODER(GPIOB_BASE) = (GPIO_MODER(GPIOB_BASE) & ~(3UL << pin_shift)) |
                             (GPIO_MODER_MODE_ANALOG << pin_shift);
    GPIO_PUPDR(GPIOB_BASE) &= ~(3UL << pin_shift); /* no internal pull-up/down */

    if (!disable_adc()) {
        return false;
    }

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
    ADC1_CFGR2 = ADC_CFGR2_CKMODE_PCLK_DIV2;
    ADC1_SMPR  = ADC_SMPR_SMP1_MAX;

    ADC1_CCR |= ADC_CCR_VREFEN;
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
    uint32_t timeout = POLL_TIMEOUT;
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

bool Adc::read_raw(uint16_t& raw) const {
    return read_channel(channel_, raw);
}

bool Adc::read_channel(uint8_t channel, uint16_t& raw) const {
    if (channel > 14U) {
        return false;
    }

    uint32_t cr = ADC1_CR;
    if ((cr & ADC_CR_ADEN) == 0) {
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

    cr = ADC1_CR;
    ADC1_CR = (cr & ~ADC_CR_RS_MASK) | ADC_CR_ADSTART;

    timeout = POLL_TIMEOUT;
    while ((ADC1_ISR & ADC_ISR_EOC) == 0) {
        if (timeout-- == 0) {
            cr = ADC1_CR;
            ADC1_CR = (cr & ~ADC_CR_RS_MASK) | ADC_CR_ADSTP;
            (void)wait_cr_clear(ADC_CR_ADSTART);
            return false;
        }
    }

    raw = static_cast<uint16_t>(ADC1_DR & 0xFFFFUL);
    ADC1_ISR = ADC_ISR_EOS | ADC_ISR_OVR;
    return true;
}

bool Adc::read_mv(uint32_t& mv) const {
    uint16_t vref_raw = 0;
    // Plausible VREFINT window (VDDA ~1.24 V to ~4.95 V) rejects glitches and
    // guarantees vdda_mv * raw stays well inside uint32_t.
    if (!read_channel(VREF_INT_CHANNEL, vref_raw) || vref_raw < 1000U || vref_raw > 4000U) {
        return false;
    }

    const uint32_t vref_cal =
        static_cast<uint32_t>(*reinterpret_cast<const volatile uint16_t*>(VREFINT_CAL_ADDR));
    // VREF+ (mV) = 3300 mV * VREFINT_CAL / VREFINT_DATA.
    uint32_t vdda_mv = VREF_CAL_MV;
    if (vref_cal != 0U && vref_cal != 0xFFFFU) {
        vdda_mv = (VREF_CAL_MV * vref_cal + vref_raw / 2U) / vref_raw;
    }

    uint16_t raw = 0;
    if (!read_raw(raw)) {
        return false;
    }

    mv = (vdda_mv * static_cast<uint32_t>(raw) + ADC_FULL_SCALE / 2U) / ADC_FULL_SCALE;
    return true;
}
