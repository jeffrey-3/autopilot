#include "platform/i2c.h"

#include "platform/clock.h"
#include "platform/registers.h"

namespace {

constexpr uint32_t I2C1_AF = 4UL;

// RM0461 Table 218 Standard-mode (100 kHz) timing fields for tPRESC = 250 ns:
// SCLDEL = 4 (1.25 us setup), SDADEL = 2, SCLH = 0x0F (4.0 us), SCLL = 0x13 (5.0 us).
constexpr uint32_t TIMING_100KHZ_BASE = 0x00420F13UL;

uint32_t timing_100khz() {
    // PRESC is selected so tPRESC = (PRESC + 1) / PCLK1 = 250 ns.
    const uint32_t presc = (clock_sysclk_hz() / 4000000UL) - 1UL;
    return ((presc & 0xFUL) << 28) | TIMING_100KHZ_BASE;
}

constexpr uint32_t POLL_TIMEOUT = 100000UL;

constexpr uint32_t ISR_ERROR = I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO | I2C_ISR_OVR;

constexpr uint32_t ICR_CLEAR_ALL =
    I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF;

uint32_t i2c_reg(uint32_t offset) {
    return REG32(I2C1_BASE + offset);
}

void i2c_reg_write(uint32_t offset, uint32_t value) {
    REG32(I2C1_BASE + offset) = value;
}

uint32_t cr2_nbytes(uint32_t n) {
    return (n & 0xFFUL) << I2C_CR2_NBYTES_Pos;
}

uint32_t cr2_sadd(uint8_t addr) {
    return static_cast<uint32_t>(addr & 0x7FU) << 1;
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

bool is_sda_pin(Gpio::Port port, uint8_t pin) {
    return (port == Gpio::Port::A && pin == 10U) ||
           (port == Gpio::Port::B && pin == 7U);
}

bool is_scl_pin(Gpio::Port port, uint8_t pin) {
    return (port == Gpio::Port::A && pin == 9U) ||
           (port == Gpio::Port::B && pin == 6U) ||
           (port == Gpio::Port::B && pin == 8U);
}

void configure_pin(Gpio::Port port, uint8_t pin) {
    const uint32_t base = port_base(port);
    const uint32_t shift = static_cast<uint32_t>(pin) * 2U;
    GPIO_MODER(base) = (GPIO_MODER(base) & ~(3UL << shift)) |
                       (GPIO_MODER_MODE_AF << shift);
    GPIO_OTYPER(base) |= (1UL << pin); /* open-drain */
    GPIO_PUPDR(base) &= ~(3UL << shift); /* no internal pull-up/down; external pull-ups */

    const uint32_t afr_shift = static_cast<uint32_t>(pin % 8U) * 4U;
    if (pin < 8U) {
        GPIO_AFRL(base) = (GPIO_AFRL(base) & ~(0xFUL << afr_shift)) |
                          (I2C1_AF << afr_shift); /* AF4 */
    } else {
        GPIO_AFRH(base) = (GPIO_AFRH(base) & ~(0xFUL << afr_shift)) |
                          (I2C1_AF << afr_shift); /* AF4 */
    }
}

void abort_transfer() {
    uint32_t timeout = POLL_TIMEOUT;
    if (i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_BUSY) {
        if (i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_TC) {
            /* Release SCL stretching in software-end mode. */
            i2c_reg_write(I2C_CR2_OFFSET, i2c_reg(I2C_CR2_OFFSET) | I2C_CR2_STOP);
        }
        while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_BUSY) && timeout-- > 0) {
        }
    }
    if (i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_BUSY) {
        /* Bus stuck: cycle PE to reset the I2C controller state machine. */
        i2c_reg_write(I2C_CR1_OFFSET, i2c_reg(I2C_CR1_OFFSET) & ~I2C_CR1_PE);
        for (volatile uint32_t i = 0; i < 1000UL; ++i) {
        }
        i2c_reg_write(I2C_CR1_OFFSET, i2c_reg(I2C_CR1_OFFSET) | I2C_CR1_PE);
    }
    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
}

bool wait_bus_idle() {
    uint32_t timeout = POLL_TIMEOUT;
    while (i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_BUSY) {
        if (timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }
    return true;
}

} // namespace

bool I2c::init() const {
    if (port_base(sda_port_) == 0U || port_base(scl_port_) == 0U) {
        return false;
    }
    if (!is_sda_pin(sda_port_, sda_pin_) || !is_scl_pin(scl_port_, scl_pin_)) {
        return false;
    }

    RCC_AHB2ENR |= (1UL << static_cast<uint32_t>(sda_port_));
    if (scl_port_ != sda_port_) {
        RCC_AHB2ENR |= (1UL << static_cast<uint32_t>(scl_port_));
    }
    (void)RCC_AHB2ENR; /* dummy read to ensure clock enable takes effect */
    RCC_APB1ENR1 |= RCC_APB1ENR1_I2C1EN;
    (void)RCC_APB1ENR1;

    configure_pin(sda_port_, sda_pin_);
    configure_pin(scl_port_, scl_pin_);

    i2c_reg_write(I2C_CR1_OFFSET, 0); /* PE must be 0 while writing TIMINGR */
    i2c_reg_write(I2C_CR2_OFFSET, 0);
    i2c_reg_write(I2C_TIMINGR_OFFSET, timing_100khz());
    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
    i2c_reg_write(I2C_CR1_OFFSET, I2C_CR1_PE);
    return true;
}

bool I2c::probe(uint8_t addr) const {
    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
    if (!wait_bus_idle()) {
        return false;
    }

    /* NBYTES = 0 with AUTOEND = 1: START, 7-bit write address, automatic STOP.
       On NACK the hardware also sends STOP automatically (RM0461). */
    i2c_reg_write(I2C_CR2_OFFSET, cr2_sadd(addr) | I2C_CR2_AUTOEND | I2C_CR2_START);

    uint32_t timeout = POLL_TIMEOUT;
    while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_STOPF) == 0) {
        if ((i2c_reg(I2C_ISR_OFFSET) & (I2C_ISR_BERR | I2C_ISR_ARLO | I2C_ISR_OVR)) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    const bool acked = (i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_NACKF) == 0;
    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
    return acked;
}

bool I2c::write_reg(uint8_t addr, uint8_t reg, uint8_t value) const {
    return write_regs(addr, reg, &value, 1);
}

bool I2c::write_regs(uint8_t addr, uint8_t reg, const uint8_t* data, uint32_t len) const {
    if (len >= 255UL || (len > 0UL && data == nullptr)) {
        return false;
    }

    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
    if (!wait_bus_idle()) {
        return false;
    }

    const uint32_t count = len + 1UL; /* register byte + payload */
    i2c_reg_write(I2C_CR2_OFFSET, cr2_sadd(addr) | cr2_nbytes(count) | I2C_CR2_AUTOEND | I2C_CR2_START);

    for (uint32_t i = 0; i < count; ++i) {
        uint32_t timeout = POLL_TIMEOUT;
        while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_TXIS) == 0) {
            if ((i2c_reg(I2C_ISR_OFFSET) & ISR_ERROR) || timeout-- == 0) {
                abort_transfer();
                return false;
            }
        }
        const uint8_t byte = (i == 0UL) ? reg : data[i - 1UL];
        i2c_reg_write(I2C_TXDR_OFFSET, byte);
    }

    uint32_t timeout = POLL_TIMEOUT;
    while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_STOPF) == 0) {
        if ((i2c_reg(I2C_ISR_OFFSET) & ISR_ERROR) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    const bool ok = (i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_NACKF) == 0;
    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
    return ok;
}

bool I2c::read_regs(uint8_t addr, uint8_t reg, uint8_t* data, uint32_t len) const {
    if (len == 0UL) {
        return true;
    }
    if (len > 255UL || data == nullptr) {
        return false;
    }

    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
    if (!wait_bus_idle()) {
        return false;
    }

    /* Phase 1: write register address byte with AUTOEND = 0 (SCL stretched at TC, no STOP). */
    i2c_reg_write(I2C_CR2_OFFSET, cr2_sadd(addr) | cr2_nbytes(1) | I2C_CR2_START);

    uint32_t timeout = POLL_TIMEOUT;
    while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_TXIS) == 0) {
        if ((i2c_reg(I2C_ISR_OFFSET) & ISR_ERROR) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }
    i2c_reg_write(I2C_TXDR_OFFSET, reg);

    timeout = POLL_TIMEOUT;
    while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_TC) == 0) {
        if ((i2c_reg(I2C_ISR_OFFSET) & ISR_ERROR) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    /* Phase 2: repeated START (clears TC per RM0461) + read `len` bytes with AUTOEND = 1
       so the peripheral sends NACK on the final byte and then STOP automatically. */
    i2c_reg_write(I2C_CR2_OFFSET, cr2_sadd(addr) | I2C_CR2_RD_WRN | cr2_nbytes(len) | I2C_CR2_AUTOEND | I2C_CR2_START);

    for (uint32_t i = 0; i < len; ++i) {
        timeout = POLL_TIMEOUT;
        while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_RXNE) == 0) {
            if ((i2c_reg(I2C_ISR_OFFSET) & (ISR_ERROR | I2C_ISR_STOPF)) || timeout-- == 0) {
                abort_transfer();
                return false;
            }
        }
        data[i] = static_cast<uint8_t>(i2c_reg(I2C_RXDR_OFFSET));
    }

    timeout = POLL_TIMEOUT;
    while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_STOPF) == 0) {
        if ((i2c_reg(I2C_ISR_OFFSET) & ISR_ERROR) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
    return true;
}

bool I2c::write(uint8_t addr, const uint8_t* data, uint32_t len) const {
    if (len == 0UL || len > 255UL || data == nullptr) {
        return false;
    }

    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
    if (!wait_bus_idle()) {
        return false;
    }

    i2c_reg_write(I2C_CR2_OFFSET, cr2_sadd(addr) | cr2_nbytes(len) | I2C_CR2_AUTOEND | I2C_CR2_START);

    for (uint32_t i = 0; i < len; ++i) {
        uint32_t timeout = POLL_TIMEOUT;
        while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_TXIS) == 0) {
            if ((i2c_reg(I2C_ISR_OFFSET) & ISR_ERROR) || timeout-- == 0) {
                abort_transfer();
                return false;
            }
        }
        i2c_reg_write(I2C_TXDR_OFFSET, data[i]);
    }

    uint32_t timeout = POLL_TIMEOUT;
    while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_STOPF) == 0) {
        if ((i2c_reg(I2C_ISR_OFFSET) & ISR_ERROR) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    const bool ok = (i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_NACKF) == 0;
    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
    return ok;
}

bool I2c::read(uint8_t addr, uint8_t* data, uint32_t len) const {
    if (len == 0UL || len > 255UL || data == nullptr) {
        return false;
    }

    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
    if (!wait_bus_idle()) {
        return false;
    }

    /* AUTOEND = 1: peripheral NACKs the final byte and generates STOP automatically. */
    i2c_reg_write(I2C_CR2_OFFSET, cr2_sadd(addr) | I2C_CR2_RD_WRN | cr2_nbytes(len) | I2C_CR2_AUTOEND | I2C_CR2_START);

    for (uint32_t i = 0; i < len; ++i) {
        uint32_t timeout = POLL_TIMEOUT;
        while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_RXNE) == 0) {
            if ((i2c_reg(I2C_ISR_OFFSET) & (ISR_ERROR | I2C_ISR_STOPF)) || timeout-- == 0) {
                abort_transfer();
                return false;
            }
        }
        data[i] = static_cast<uint8_t>(i2c_reg(I2C_RXDR_OFFSET));
    }

    uint32_t timeout = POLL_TIMEOUT;
    while ((i2c_reg(I2C_ISR_OFFSET) & I2C_ISR_STOPF) == 0) {
        if ((i2c_reg(I2C_ISR_OFFSET) & ISR_ERROR) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    i2c_reg_write(I2C_ICR_OFFSET, ICR_CLEAR_ALL);
    return true;
}

