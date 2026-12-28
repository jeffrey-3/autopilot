#include "platform/uart.h"

#include "platform/registers.h"

namespace {

constexpr uint32_t kGpioaBase  = 0x48000000UL;
constexpr uint32_t kUsart2Base = 0x40004400UL;

constexpr uint32_t kGpioaen  = (1UL << 0);
constexpr uint32_t kUsart2en = (1UL << 17);

// GPIO register offsets
constexpr uint32_t kModerOffset   = 0x00UL;
constexpr uint32_t kOspeedrOffset = 0x08UL;
constexpr uint32_t kPupdrOffset   = 0x0CUL;
constexpr uint32_t kAfrlOffset    = 0x20UL;

// USART register offsets
constexpr uint32_t kCr1Offset = 0x00UL;
constexpr uint32_t kCr2Offset = 0x04UL;
constexpr uint32_t kBrrOffset = 0x0CUL;
constexpr uint32_t kIsrOffset = 0x1CUL;
constexpr uint32_t kTdrOffset = 0x28UL;

constexpr uint32_t kCr1Ue  = (1UL << 0);
constexpr uint32_t kCr1Re  = (1UL << 2);
constexpr uint32_t kCr1Te  = (1UL << 3);
constexpr uint32_t kIsrTc  = (1UL << 6);
constexpr uint32_t kIsrTxe = (1UL << 7);

constexpr uint32_t kUsart2Af = 7UL;

// MSI runs at 4 MHz out of reset; AHB and APB1 prescalers are /1.
constexpr uint32_t kKernelClockHz = 4000000UL;

volatile uint32_t& gpio_reg(uint32_t offset) {
    return *reinterpret_cast<volatile uint32_t*>(kGpioaBase + offset);
}

volatile uint32_t& usart_reg(uint32_t offset) {
    return *reinterpret_cast<volatile uint32_t*>(kUsart2Base + offset);
}

void configure_af_pin(uint8_t pin) {
    volatile uint32_t& moder = gpio_reg(kModerOffset);
    moder = (moder & ~(3UL << (pin * 2))) | (2UL << (pin * 2)); /* alternate function */

    volatile uint32_t& ospeedr = gpio_reg(kOspeedrOffset);
    ospeedr = (ospeedr & ~(3UL << (pin * 2))) | (2UL << (pin * 2)); /* high speed */

    volatile uint32_t& pupdr = gpio_reg(kPupdrOffset);
    pupdr = (pupdr & ~(3UL << (pin * 2))) | (1UL << (pin * 2)); /* pull-up */

    volatile uint32_t& afrl = gpio_reg(kAfrlOffset);
    afrl = (afrl & ~(0xFUL << (pin * 4))) | (kUsart2Af << (pin * 4)); /* AF7 */
}

} // namespace

namespace uart {

void init(uint32_t baud_rate) {
    RCC_AHB2ENR |= kGpioaen;
    (void)RCC_AHB2ENR; /* dummy read to ensure clock enable takes effect */
    RCC_APB1ENR1 |= kUsart2en;
    (void)RCC_APB1ENR1;

    configure_af_pin(2); /* PA2: USART2_TX */
    configure_af_pin(3); /* PA3: USART2_RX */

    /* Configure while UE=0: 8N1, oversampling by 16 */
    usart_reg(kCr1Offset) = 0;
    usart_reg(kCr2Offset) = 0;
    usart_reg(kBrrOffset) = (kKernelClockHz + baud_rate / 2) / baud_rate;
    usart_reg(kCr1Offset) = kCr1Ue | kCr1Te | kCr1Re;
}

void write_char(char c) {
    while ((usart_reg(kIsrOffset) & kIsrTxe) == 0) {
    }
    usart_reg(kTdrOffset) = static_cast<uint8_t>(c);
}

void write(const char* s) {
    while (*s != '\0') {
        write_char(*s++);
    }
    while ((usart_reg(kIsrOffset) & kIsrTc) == 0) {
    } /* wait until the last byte has left the shift register */
}

} // namespace uart
