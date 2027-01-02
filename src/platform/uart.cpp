#include "platform/uart.h"

#include "platform/clock.h"
#include "platform/registers.h"

namespace {

constexpr uint32_t AF7_USART = 7UL;
constexpr uint32_t AF8_LPUART = 8UL;

// Interrupt-driven ring buffers, one set per UART peripheral so several UARTs
// can run at the same time. The main loop only moves bytes to and from these
// buffers; the USART interrupt does the waiting, so UART traffic never stalls
// the caller. Single producer / single consumer per ring.
constexpr uint32_t NUM_UARTS = 3U;
constexpr uint32_t RX_BUF_SIZE = 64U;   // power of 2
constexpr uint32_t TX_BUF_SIZE = 512U;  // power of 2
constexpr uint32_t RX_BUF_MASK = RX_BUF_SIZE - 1U;
constexpr uint32_t TX_BUF_MASK = TX_BUF_SIZE - 1U;

volatile char rx_buf[NUM_UARTS][RX_BUF_SIZE];
volatile uint32_t rx_head[NUM_UARTS];  // next write index, owned by the interrupt handler
volatile uint32_t rx_tail[NUM_UARTS];  // next read index, owned by the main loop
volatile char tx_buf[NUM_UARTS][TX_BUF_SIZE];
volatile uint32_t tx_head[NUM_UARTS];  // next write index, owned by the main loop
volatile uint32_t tx_tail[NUM_UARTS];  // next read index, owned by the interrupt handler

uint32_t periph_index(uint32_t base) {
    switch (base) {
        case USART1_BASE: return 0U;
        case USART2_BASE: return 1U;
        case LPUART1_BASE: return 2U;
    }
    return NUM_UARTS;
}

void uart_irq(uint32_t base) {
    const uint32_t idx = periph_index(base);
    if (idx >= NUM_UARTS) {
        return;
    }
    const uint32_t isr = USART_ISR(base);

    /* Reading RDR after ISR clears RXNE and ORE. */
    if ((isr & (USART_ISR_RXNE | USART_ISR_ORE)) != 0U) {
        const char c = static_cast<char>(USART_RDR(base) & 0xFFUL);
        if ((isr & USART_ISR_RXNE) != 0U) {
            const uint32_t next = (rx_head[idx] + 1U) & RX_BUF_MASK;
            if (next != rx_tail[idx]) {
                rx_buf[idx][rx_head[idx]] = c;
                rx_head[idx] = next;
            }
        }
    }

    if ((isr & USART_ISR_TXE) != 0U && (USART_CR1(base) & USART_CR1_TXEIE) != 0U) {
        if (tx_tail[idx] != tx_head[idx]) {
            USART_TDR(base) = static_cast<uint8_t>(tx_buf[idx][tx_tail[idx]]);
            tx_tail[idx] = (tx_tail[idx] + 1U) & TX_BUF_MASK;
        }
        if (tx_tail[idx] == tx_head[idx]) {
            USART_CR1(base) &= ~USART_CR1_TXEIE;
            /* Re-check: the main loop may have queued a byte meanwhile. */
            if (tx_tail[idx] != tx_head[idx]) {
                USART_CR1(base) |= USART_CR1_TXEIE;
            }
        }
    }
}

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

bool Uart::init() const {
    const uint32_t base = periph_base(peripheral_);
    const uint32_t idx = periph_index(base);
    if (base == 0U || idx >= NUM_UARTS || port_base(tx_port_) == 0U ||
        port_base(rx_port_) == 0U) {
        return false;
    }
    if (!is_tx_pin(peripheral_, tx_port_, tx_pin_) ||
        !is_rx_pin(peripheral_, rx_port_, rx_pin_) || baud_rate_ == 0U) {
        return false;
    }

    // AHB and APB1/APB2 prescalers are /1, so the kernel clock is SYSCLK.
    const uint32_t kernel_clock_hz = clock_sysclk_hz();
    const uint32_t af = (peripheral_ == Peripheral::LPUART1) ? AF8_LPUART : AF7_USART;
    uint32_t brr = 0;
    if (peripheral_ == Peripheral::LPUART1) {
        // LPUARTDIV = 256 * f_ck / baud; BRR must be >= 0x300 and fit in 20 bits
        // (which also enforces RM0461's f_ck in [3*baud .. 4096*baud] window).
        brr = (256UL * kernel_clock_hz + baud_rate_ / 2U) / baud_rate_;
        if (brr < LPUART_BRR_MIN || brr > (LPUART_BRR_BRR_Msk >> LPUART_BRR_BRR_Pos)) {
            return false;
        }
    } else {
        brr = (kernel_clock_hz + baud_rate_ / 2U) / baud_rate_;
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

    /* Interrupt-driven mode: RXNEIE buffers received bytes, TXEIE drains TX. */
    rx_head[idx] = 0;
    rx_tail[idx] = 0;
    tx_head[idx] = 0;
    tx_tail[idx] = 0;
    USART_CR1(base) = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    uint32_t irq = LPUART1_IRQn;
    if (peripheral_ == Peripheral::USART1) {
        irq = USART1_IRQn;
    } else if (peripheral_ == Peripheral::USART2) {
        irq = USART2_IRQn;
    }
    NVIC_ISER(irq / 32U) = 1UL << (irq % 32U);
    __asm volatile("dsb\nisb" ::: "memory");
    return true;
}

void Uart::write_char(char c) const {
    const uint32_t base = periph_base(peripheral_);
    const uint32_t idx = periph_index(base);
    if (idx >= NUM_UARTS) {
        return;
    }
    const uint32_t next = (tx_head[idx] + 1U) & TX_BUF_MASK;
    if (next == tx_tail[idx]) {
        return; /* buffer full: drop the byte instead of stalling the caller */
    }
    tx_buf[idx][tx_head[idx]] = c;
    tx_head[idx] = next;
    USART_CR1(base) |= USART_CR1_TXEIE;
}

void Uart::write(const char* s) const {
    if (periph_index(periph_base(peripheral_)) >= NUM_UARTS) {
        return;
    }
    while (*s != '\0') {
        write_char(*s++);
    }
}

bool Uart::read_char(char& c) const {
    const uint32_t idx = periph_index(periph_base(peripheral_));
    if (idx >= NUM_UARTS || rx_head[idx] == rx_tail[idx]) {
        return false;
    }
    c = rx_buf[idx][rx_tail[idx]];
    rx_tail[idx] = (rx_tail[idx] + 1U) & RX_BUF_MASK;
    return true;
}

extern "C" void USART1_IRQHandler() {
    uart_irq(USART1_BASE);
}

extern "C" void USART2_IRQHandler() {
    uart_irq(USART2_BASE);
}

extern "C" void LPUART1_IRQHandler() {
    uart_irq(LPUART1_BASE);
}
