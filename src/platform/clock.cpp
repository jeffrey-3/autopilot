#include "platform/clock.h"

#include "platform/registers.h"

namespace {

constexpr uint32_t MSI_RESET_HZ = 4000000UL;
constexpr uint32_t HSI16_HZ = 16000000UL;
constexpr uint32_t HSE32_HZ = 32000000UL;
constexpr uint32_t STARTUP_TIMEOUT = 1000000UL;

// The busy-wait loop below is calibrated for the 4 MHz MSI clock.
constexpr uint32_t DELAY_BASE_HZ = 4000000UL;

} // namespace

uint32_t clock_sysclk_hz() {
    const uint32_t sws = RCC_CFGR & RCC_CFGR_SWS_MASK;
    if (sws == RCC_CFGR_SWS_HSE32) {
        return (RCC_CR & RCC_CR_HSEPRE) ? (HSE32_HZ / 2UL) : HSE32_HZ;
    }
    if (sws == RCC_CFGR_SWS_HSI16) {
        return HSI16_HZ;
    }
    return MSI_RESET_HZ;
}

bool clock_init_hse32() {
    if (clock_sysclk_hz() == HSE32_HZ) {
        return true;
    }

    // 32 MHz in voltage range 1 (reset default) needs one flash wait state
    // (RM0461 table 5: 0 WS up to 18 MHz, 1 WS up to 36 MHz). Set it before
    // raising the clock frequency.
    FLASH_ACR = (FLASH_ACR & ~FLASH_ACR_LATENCY_MASK) | FLASH_ACR_LATENCY_1WS;
    while ((FLASH_ACR & FLASH_ACR_LATENCY_MASK) != FLASH_ACR_LATENCY_1WS) {
    }

    // HSE32 must be off while HSEBYPPWR is changed. HSEBYPPWR selects the
    // external TCXO clock input on OSC_IN; it also selects VDDTCXO on PB0,
    // which is not connected on this board (the TCXO is powered from 3.3 V).
    RCC_CR &= ~(RCC_CR_HSEON | RCC_CR_HSEBYPPWR | RCC_CR_HSEPRE);
    RCC_CR |= RCC_CR_HSEBYPPWR;
    RCC_CR |= RCC_CR_HSEON;

    uint32_t timeout = STARTUP_TIMEOUT;
    while ((RCC_CR & RCC_CR_HSERDY) == 0U) {
        if (timeout-- == 0U) {
            return false;
        }
    }

    // Switch SYSCLK to HSE32 (32 MHz, HSEPRE = 0, prescalers /1).
    RCC_CFGR = (RCC_CFGR & ~RCC_CFGR_SW_MASK) | RCC_CFGR_SW_HSE32;
    timeout = STARTUP_TIMEOUT;
    while ((RCC_CFGR & RCC_CFGR_SWS_MASK) != RCC_CFGR_SWS_HSE32) {
        if (timeout-- == 0U) {
            return false;
        }
    }
    return true;
}

void clock_delay_us(uint32_t us) {
    const uint32_t scale = clock_sysclk_hz() / DELAY_BASE_HZ;
    uint32_t count = (us + (us / 2U)) * scale;
    if (count == 0U) {
        return;
    }
    __asm volatile(
        "1:\n"
        "subs %0, %0, #1\n"
        "bne 1b\n"
        : "+r"(count)
        :
        : "cc");
}
