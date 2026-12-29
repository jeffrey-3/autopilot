#include "platform/uart.h"

#include "platform/registers.h"

namespace {

struct PinRef {
    Gpio::Port port;
    uint8_t pin;
};

constexpr uint32_t AF7_USART = 7UL;
constexpr uint32_t AF8_LPUART = 8UL;

// MSI runs at 4 MHz out of reset; AHB and APB1/APB2 prescalers are /1.
constexpr uint32_t KERNEL_CLOCK_HZ = 4000000UL;

uint32_t port_base(Gpio::Port port) {
    switch (port) {
        case Gpio::Port::A: return GPIOA_BASE;
        case Gpio::Port::B: return GPIOB_BASE;
        case Gpio::Port::C: return GPIOC_BASE;
        case Gpio::Port::H: return GPIOH_BASE;
    }
    return 0U;
}

uint32_t periph_base(Uart::Peripheral peripheral) {
    switch (peripheral) {
        case Uart::Peripheral::USART1:  return USART1_BASE;
        case Uart::Peripheral::USART2:  return USART2_BASE;
        case Uart::Peripheral::LPUART1: return LPUART1_BASE;
    }
    return 0U;
}

PinRef default_tx_pin(Uart::Peripheral peripheral) {
    if (peripheral == Uart::Peripheral::USART1) {
        return PinRef{Gpio::Port::A, 9};
    }
    return PinRef{Gpio::Port::A, 2};
}

PinRef default_rx_pin(Uart::Peripheral peripheral) {
    if (peripheral == Uart::Peripheral::USART1) {
        return PinRef{Gpio::Port::A, 10};
    }
    return PinRef{Gpio::Port::A, 3};
}

bool is_tx_pin(Uart::Peripheral peripheral, Gpio::Port port, uint8_t pin) {
    if (port != Gpio::Port::A && port != Gpio::Port::B) {
        return false;
    }
    switch (peripheral) {
        case Uart::Peripheral::USART1:
            return (port == Gpio::Port::A && pin == 9U) ||
                   (port == Gpio::Port::B && pin == 6U);
        case Uart::Peripheral::USART2:
        case Uart::Peripheral::LPUART1:
            return port == Gpio::Port::A && pin == 2U;
    }
    return false;
}

bool is_rx_pin(Uart::Peripheral peripheral, Gpio::Port port, uint8_t pin) {
    if (port != Gpio::Port::A && port != Gpio::Port::B) {
        return false;
    }
    switch (peripheral) {
        case Uart::Peripheral::USART1:
            return (port == Gpio::Port::A && pin == 10U) ||
                   (port == Gpio::Port::B && pin == 7U);
        case Uart::Peripheral::USART2:
        case Uart::Peripheral::LPUART1:
            return port == Gpio::Port::A && pin == 3U;
    }
    return false;
}

void enable_periph_clock(Uart::Peripheral peripheral) {
    switch (peripheral) {
        case Uart::Peripheral::USART1:
            RCC_APB2ENR |= RCC_APB2ENR_USART1EN;
            (void)RCC_APB2ENR;
            break;
        case Uart::Peripheral::USART2:
            RCC_APB1ENR1 |= RCC_APB1ENR1_USART2EN;
            (void)RCC_APB1ENR1;
            break;
        case Uart::Peripheral::LPUART1:
            RCC_APB1ENR2 |= RCC_APB1ENR2_LPUART1EN;
            (void)RCC_APB1ENR2;
            break;
    }
}

void select_pclk_kernel_clock(Uart::Peripheral peripheral) {
    switch (peripheral) {
        case Uart::Peripheral::USART1:
            RCC_CCIPR &= ~RCC_CCIPR_USART1SEL;
            break;
        case Uart::Peripheral::USART2:
            RCC_CCIPR &= ~RCC_CCIPR_USART2SEL;
            break;
        case Uart::Peripheral::LPUART1:
            RCC_CCIPR &= ~RCC_CCIPR_LPUART1SEL;
            break;
    }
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
    GPIO_PUPDR(base) = (GPIO_PUPDR(base) & ~(3UL << shift)) |
                       (GPIO_PUPDR_PULLUP << shift);

    const uint32_t afr_shift = static_cast<uint32_t>(pin % 8U) * 4U;
    if (pin < 8U) {
        GPIO_AFRL(base) = (GPIO_AFRL(base) & ~(0xFUL << afr_shift)) | (af << afr_shift);
    } else {
        GPIO_AFRH(base) = (GPIO_AFRH(base) & ~(0xFUL << afr_shift)) | (af << afr_shift);
    }
}

} // namespace

Uart::Uart(uint32_t baud_rate)
    : Uart(Peripheral::USART2, Gpio::Port::A, 2U, Gpio::Port::A, 3U, baud_rate) {}

Uart::Uart(Peripheral peripheral, uint32_t baud_rate)
    : Uart(peripheral, default_tx_pin(peripheral).port, default_tx_pin(peripheral).pin,
           default_rx_pin(peripheral).port, default_rx_pin(peripheral).pin, baud_rate) {}

Uart::Uart(Peripheral peripheral, Gpio::Port tx_port, uint8_t tx_pin,
           Gpio::Port rx_port, uint8_t rx_pin, uint32_t baud_rate)
    : peripheral_(peripheral),
      tx_port_(tx_port),
      tx_pin_(tx_pin),
      rx_port_(rx_port),
      rx_pin_(rx_pin),
      baud_rate_(baud_rate) {}

bool Uart::init() const {
    const uint32_t base = periph_base(peripheral_);
    if (base == 0U || port_base(tx_port_) == 0U || port_base(rx_port_) == 0U) {
        return false;
    }
    if (!is_tx_pin(peripheral_, tx_port_, tx_pin_) ||
        !is_rx_pin(peripheral_, rx_port_, rx_pin_) || baud_rate_ == 0U) {
        return false;
    }

    const uint32_t af = (peripheral_ == Peripheral::LPUART1) ? AF8_LPUART : AF7_USART;
    uint32_t brr = 0;
    if (peripheral_ == Peripheral::LPUART1) {
        // LPUARTDIV = 256 * f_ck / baud; BRR must be >= 0x300 and fit in 20 bits
        // (which also enforces RM0461's f_ck in [3*baud .. 4096*baud] window).
        brr = (256UL * KERNEL_CLOCK_HZ + baud_rate_ / 2U) / baud_rate_;
        if (brr < LPUART_BRR_MIN || brr > (LPUART_BRR_BRR_Msk >> LPUART_BRR_BRR_Pos)) {
            return false;
        }
    } else {
        brr = (KERNEL_CLOCK_HZ + baud_rate_ / 2U) / baud_rate_;
        if (brr == 0U || brr > (USART_BRR_BRR_Msk >> USART_BRR_BRR_Pos)) {
            return false;
        }
    }

    enable_periph_clock(peripheral_);
    select_pclk_kernel_clock(peripheral_);
    configure_af_pin(tx_port_, tx_pin_, af);
    configure_af_pin(rx_port_, rx_pin_, af);

    /* Configure while UE=0: 8N1, oversampling by 16 (OVER8=0), FIFO disabled */
    USART_CR1(base) = 0;
    USART_CR2(base) = 0;
    if (peripheral_ == Peripheral::LPUART1) {
        LPUART_PRESC(base) = 0; /* input clock not divided */
    }
    USART_BRR(base) = brr;
    USART_CR1(base) = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    return true;
}

void Uart::write_char(char c) const {
    const uint32_t base = periph_base(peripheral_);
    if (base == 0U) {
        return;
    }
    while ((USART_ISR(base) & USART_ISR_TXE) == 0) {
    }
    USART_TDR(base) = static_cast<uint8_t>(c);
}

void Uart::write(const char* s) const {
    const uint32_t base = periph_base(peripheral_);
    if (base == 0U) {
        return;
    }
    while (*s != '\0') {
        write_char(*s++);
    }
    while ((USART_ISR(base) & USART_ISR_TC) == 0) {
    } /* wait until the last byte has left the shift register */
}
