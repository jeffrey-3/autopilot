#include "platform/uart.h"

#include "platform/registers.h"

namespace {

constexpr uint32_t USART2_AF = 7UL;

// MSI runs at 4 MHz out of reset; AHB and APB1 prescalers are /1.
constexpr uint32_t KERNEL_CLOCK_HZ = 4000000UL;

void configure_af_pin(uint8_t pin) {
    const uint32_t shift = static_cast<uint32_t>(pin) * 2U;
    GPIO_MODER(GPIOA_BASE) = (GPIO_MODER(GPIOA_BASE) & ~(3UL << shift)) |
                             (GPIO_MODER_MODE_AF << shift);
    GPIO_OSPEEDR(GPIOA_BASE) = (GPIO_OSPEEDR(GPIOA_BASE) & ~(3UL << shift)) |
                               (GPIO_OSPEEDR_HIGH << shift);
    GPIO_PUPDR(GPIOA_BASE) = (GPIO_PUPDR(GPIOA_BASE) & ~(3UL << shift)) |
                             (GPIO_PUPDR_PULLUP << shift);

    const uint32_t afr_shift = static_cast<uint32_t>(pin) * 4U;
    GPIO_AFRL(GPIOA_BASE) = (GPIO_AFRL(GPIOA_BASE) & ~(0xFUL << afr_shift)) |
                            (USART2_AF << afr_shift); /* AF7 */
}

} // namespace

Uart::Uart(uint32_t baud_rate) : baud_rate_(baud_rate) {}

void Uart::init() const {
    RCC_AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    (void)RCC_AHB2ENR; /* dummy read to ensure clock enable takes effect */
    RCC_APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    (void)RCC_APB1ENR1;

    configure_af_pin(2); /* PA2: USART2_TX */
    configure_af_pin(3); /* PA3: USART2_RX */

    /* Configure while UE=0: 8N1, oversampling by 16 */
    USART2_CR1 = 0;
    USART2_CR2 = 0;
    USART2_BRR = (KERNEL_CLOCK_HZ + baud_rate_ / 2U) / baud_rate_;
    USART2_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void Uart::write_char(char c) const {
    while ((USART2_ISR & USART_ISR_TXE) == 0) {
    }
    USART2_TDR = static_cast<uint8_t>(c);
}

void Uart::write(const char* s) const {
    while (*s != '\0') {
        write_char(*s++);
    }
    while ((USART2_ISR & USART_ISR_TC) == 0) {
    } /* wait until the last byte has left the shift register */
}
