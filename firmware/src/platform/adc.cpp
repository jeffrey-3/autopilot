#include "platform/adc.h"

namespace {

constexpr uint32_t kRccBase   = 0x58000000UL;
constexpr uint32_t kGpiobBase = 0x48000400UL;
constexpr uint32_t kAdcBase   = 0x40012400UL;

// RCC register offsets from 0x58000000
constexpr uint32_t kAhb2enrOffset = 0x4CUL;
constexpr uint32_t kApb2enrOffset = 0x60UL;

constexpr uint32_t kGpioben = (1UL << 1); // RCC_AHB2ENR GPIOB clock enable
constexpr uint32_t kAdcen   = (1UL << 9); // RCC_APB2ENR ADC clock enable

// GPIO register offsets
constexpr uint32_t kModerOffset = 0x00UL;
constexpr uint32_t kPupdrOffset = 0x0CUL;

constexpr uint8_t kPb4Pin = 4;

// ADC register offsets (STM32WL uses the CHSELR/CFGR1/SMPR layout; ISR is rc_w1, no ICR)
constexpr uint32_t kIsrOffset    = 0x00UL;
constexpr uint32_t kCrOffset     = 0x08UL;
constexpr uint32_t kCfgr1Offset  = 0x0CUL;
constexpr uint32_t kCfgr2Offset  = 0x10UL;
constexpr uint32_t kSmprOffset   = 0x14UL;
constexpr uint32_t kChselrOffset = 0x28UL;
constexpr uint32_t kDrOffset     = 0x40UL;
constexpr uint32_t kCcrOffset    = 0x308UL; // ADC common configuration register

// ISR flags (cleared by writing 1 directly to ISR, never by read-modify-write)
constexpr uint32_t kIsrAdrdy = (1UL << 0);
constexpr uint32_t kIsrEoc   = (1UL << 2);
constexpr uint32_t kIsrEos   = (1UL << 3);
constexpr uint32_t kIsrOvr   = (1UL << 4);
constexpr uint32_t kIsrEocal = (1UL << 11);
constexpr uint32_t kIsrCcrdy = (1UL << 13);

// CR bits
constexpr uint32_t kCrAden     = (1UL << 0);
constexpr uint32_t kCrAddis    = (1UL << 1);
constexpr uint32_t kCrAdstart  = (1UL << 2);
constexpr uint32_t kCrAdstp    = (1UL << 4);
constexpr uint32_t kCrAdvregen = (1UL << 28);
constexpr uint32_t kCrAdcal    = (1UL << 31);

// Bits with HW property "rs" (write 0 has no effect; ST masks these on CR writes)
constexpr uint32_t kCrRsMask =
    kCrAdcal | kCrAden | kCrAddis | kCrAdstart | kCrAdstp;

// CFGR2 CKMODE[1:0] at bits 31:30: 01 = PCLK/2 synchronous clock (2 MHz at 4 MHz PCLK2).
constexpr uint32_t kCkmodePclkDiv2 = (1UL << 30);

// SMPR SMP1[2:0] = 0b111 (160.5 ADC cycles); SMPSEL = 0 so all channels use SMP1.
constexpr uint32_t kSmprSmp1Max = 7UL;

// ADC common CCR VREFEN (enables VREFINT buffer on channel 13)
constexpr uint32_t kCcrVrefen = (1UL << 22);

constexpr uint8_t kVrefIntChannel = 13;
constexpr uint32_t kVrefCalAddr   = 0x1FFF75AAUL; // factory VREFINT raw at 3300 mV, 30 degC
constexpr uint32_t kVrefCalMv     = 3300UL;
constexpr uint32_t kAdcFullScale  = 4095UL;       // 12-bit full-scale code (ST convention)

constexpr uint32_t kPollTimeout = 100000UL;

volatile uint32_t& rcc_reg(uint32_t offset) {
    return *reinterpret_cast<volatile uint32_t*>(kRccBase + offset);
}

volatile uint32_t& gpio_reg(uint32_t offset) {
    return *reinterpret_cast<volatile uint32_t*>(kGpiobBase + offset);
}

volatile uint32_t& adc_reg(uint32_t offset) {
    return *reinterpret_cast<volatile uint32_t*>(kAdcBase + offset);
}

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
    uint32_t timeout = kPollTimeout;
    while (adc_reg(kCrOffset) & mask) {
        if (timeout-- == 0) {
            return false;
        }
    }
    return true;
}

bool disable_adc() {
    uint32_t cr = adc_reg(kCrOffset);
    if (cr & kCrAdstart) {
        adc_reg(kCrOffset) = (cr & ~kCrRsMask) | kCrAdstp;
        if (!wait_cr_clear(kCrAdstart)) {
            return false;
        }
    }
    cr = adc_reg(kCrOffset);
    if (cr & kCrAden) {
        adc_reg(kCrOffset) = (cr & ~kCrRsMask) | kCrAddis;
        if (!wait_cr_clear(kCrAden)) {
            return false;
        }
    }
    return wait_cr_clear(kCrAdcal);
}

} // namespace

namespace adc {

bool init() {
    rcc_reg(kAhb2enrOffset) |= kGpioben;
    rcc_reg(kApb2enrOffset) |= kAdcen;
    volatile uint32_t clock_sync = rcc_reg(kAhb2enrOffset) | rcc_reg(kApb2enrOffset);
    (void)clock_sync; /* dummy reads so clock enables take effect */

    const uint32_t pin_shift = static_cast<uint32_t>(kPb4Pin) * 2U;
    volatile uint32_t& moder = gpio_reg(kModerOffset);
    moder = (moder & ~(3UL << pin_shift)) | (3UL << pin_shift); /* analog mode */
    volatile uint32_t& pupdr = gpio_reg(kPupdrOffset);
    pupdr &= ~(3UL << pin_shift); /* no internal pull-up/down */

    if (!disable_adc()) {
        return false;
    }

    // Enable ADC voltage regulator and wait tADCVREG_STUP (>=20 us, margin added).
    uint32_t cr = adc_reg(kCrOffset);
    adc_reg(kCrOffset) = (cr & ~kCrRsMask) | kCrAdvregen;
    delay_us(30);
    if ((adc_reg(kCrOffset) & kCrAdvregen) == 0) {
        return false;
    }

    // CFGR1 = 0: single conversion, software trigger, 12-bit right-aligned,
    // CHSELRMOD = 0 (bit per channel in CHSELR), DMA and AUTOFF disabled.
    adc_reg(kCfgr1Offset) = 0;
    adc_reg(kCfgr2Offset) = kCkmodePclkDiv2;
    adc_reg(kSmprOffset)  = kSmprSmp1Max;

    adc_reg(kCcrOffset) |= kCcrVrefen;
    delay_us(20); /* VREFINT startup (~12 us required) */

    // Self-calibration: ADEN = 0, ADVREGEN = 1, AUTOFF = 0, DMAEN = 0.
    adc_reg(kIsrOffset) = kIsrEocal | kIsrAdrdy | kIsrEoc | kIsrEos | kIsrOvr;
    cr = adc_reg(kCrOffset);
    adc_reg(kCrOffset) = (cr & ~kCrRsMask) | kCrAdcal;
    if (!wait_cr_clear(kCrAdcal)) {
        return false;
    }
    adc_reg(kIsrOffset) = kIsrEocal;

    // Calibration logic can clear ADEN if set within 4 fADC cycles of calibration;
    // delay first and re-assert ADEN until ADRDY is seen (ST HAL workaround).
    delay_us(5);
    adc_reg(kIsrOffset) = kIsrAdrdy;
    uint32_t timeout = kPollTimeout;
    for (;;) {
        cr = adc_reg(kCrOffset);
        if ((cr & kCrAden) == 0) {
            adc_reg(kCrOffset) = (cr & ~kCrRsMask) | kCrAden;
        }
        if ((adc_reg(kIsrOffset) & kIsrAdrdy) && (adc_reg(kCrOffset) & kCrAden)) {
            break;
        }
        if (timeout-- == 0) {
            return false;
        }
    }

    delay_us(20); /* let VREFINT path settle with ADC enabled */
    return true;
}

bool read_raw(uint8_t channel, uint16_t& raw) {
    if (channel > 14U) {
        return false;
    }

    uint32_t cr = adc_reg(kCrOffset);
    if ((cr & kCrAden) == 0) {
        return false;
    }
    if ((cr & kCrAdstart) && !wait_cr_clear(kCrAdstart)) {
        cr = adc_reg(kCrOffset);
        adc_reg(kCrOffset) = (cr & ~kCrRsMask) | kCrAdstp;
        (void)wait_cr_clear(kCrAdstart);
        return false;
    }

    // Clear CCRDY before changing channel selection, then wait for CCRDY before ADSTART.
    adc_reg(kIsrOffset)    = kIsrCcrdy | kIsrEoc | kIsrEos | kIsrOvr;
    adc_reg(kChselrOffset) = 1UL << channel;

    uint32_t timeout = kPollTimeout;
    while ((adc_reg(kIsrOffset) & kIsrCcrdy) == 0) {
        if (timeout-- == 0) {
            return false;
        }
    }

    cr = adc_reg(kCrOffset);
    adc_reg(kCrOffset) = (cr & ~kCrRsMask) | kCrAdstart;

    timeout = kPollTimeout;
    while ((adc_reg(kIsrOffset) & kIsrEoc) == 0) {
        if (timeout-- == 0) {
            cr = adc_reg(kCrOffset);
            adc_reg(kCrOffset) = (cr & ~kCrRsMask) | kCrAdstp;
            (void)wait_cr_clear(kCrAdstart);
            return false;
        }
    }

    raw = static_cast<uint16_t>(adc_reg(kDrOffset) & 0xFFFFUL);
    adc_reg(kIsrOffset) = kIsrEos | kIsrOvr;
    return true;
}

bool read_mv(uint8_t channel, uint32_t& mv) {
    uint16_t vref_raw = 0;
    // Plausible VREFINT window (VDDA ~1.24 V to ~4.95 V) rejects glitches and
    // guarantees vdda_mv * raw stays well inside uint32_t.
    if (!read_raw(kVrefIntChannel, vref_raw) || vref_raw < 1000U || vref_raw > 4000U) {
        return false;
    }

    const uint32_t vref_cal =
        static_cast<uint32_t>(*reinterpret_cast<const volatile uint16_t*>(kVrefCalAddr));
    // VREF+ (mV) = 3300 mV * VREFINT_CAL / VREFINT_DATA.
    uint32_t vdda_mv = kVrefCalMv;
    if (vref_cal != 0U && vref_cal != 0xFFFFU) {
        vdda_mv = (kVrefCalMv * vref_cal + vref_raw / 2U) / vref_raw;
    }

    uint16_t raw = 0;
    if (!read_raw(channel, raw)) {
        return false;
    }

    mv = (vdda_mv * static_cast<uint32_t>(raw) + kAdcFullScale / 2U) / kAdcFullScale;
    return true;
}

} // namespace adc
