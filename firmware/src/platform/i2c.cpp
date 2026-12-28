#include "platform/i2c.h"

#include "platform/registers.h"

namespace {

constexpr uint32_t kGpiobBase = 0x48000400UL;
constexpr uint32_t kI2c1Base  = 0x40005400UL;

constexpr uint32_t kGpioben = (1UL << 1);
constexpr uint32_t kI2c1en  = (1UL << 21);

// GPIO register offsets
constexpr uint32_t kModerOffset  = 0x00UL;
constexpr uint32_t kOtyperOffset = 0x04UL;
constexpr uint32_t kPupdrOffset  = 0x0CUL;
constexpr uint32_t kAfrlOffset   = 0x20UL;
constexpr uint32_t kAfrhOffset   = 0x24UL;

// I2C register offsets
constexpr uint32_t kCr1Offset     = 0x00UL;
constexpr uint32_t kCr2Offset     = 0x04UL;
constexpr uint32_t kTimingrOffset = 0x10UL;
constexpr uint32_t kIsrOffset     = 0x18UL;
constexpr uint32_t kIcrOffset     = 0x1CUL;
constexpr uint32_t kRxdrOffset    = 0x24UL;
constexpr uint32_t kTxdrOffset    = 0x28UL;

constexpr uint32_t kCr1Pe = (1UL << 0);

constexpr uint32_t kCr2RdWrn   = (1UL << 10);
constexpr uint32_t kCr2Start   = (1UL << 13);
constexpr uint32_t kCr2Stop    = (1UL << 14);
constexpr uint32_t kCr2Autoend = (1UL << 25);

constexpr uint32_t kIsrTxis  = (1UL << 1);
constexpr uint32_t kIsrRxne  = (1UL << 2);
constexpr uint32_t kIsrNackf = (1UL << 4);
constexpr uint32_t kIsrStopf = (1UL << 5);
constexpr uint32_t kIsrTc    = (1UL << 6);
constexpr uint32_t kIsrBerr  = (1UL << 8);
constexpr uint32_t kIsrArlo  = (1UL << 9);
constexpr uint32_t kIsrOvr   = (1UL << 10);
constexpr uint32_t kIsrBusy  = (1UL << 16);

constexpr uint32_t kIsrError = kIsrNackf | kIsrBerr | kIsrArlo | kIsrOvr;

constexpr uint32_t kIcrClearAll =
    (1UL << 4) | (1UL << 5) | (1UL << 8) | (1UL << 9) | (1UL << 10); /* NACK, STOP, BERR, ARLO, OVR */

constexpr uint32_t kI2c1Af = 4UL;

// RM0461 Table 218 Standard-mode (100 kHz) timing fields for tPRESC = 250 ns:
// at 4 MHz PCLK1, PRESC = 0 gives tPRESC = 250 ns directly.
// SCLDEL = 4 (1.25 us setup), SDADEL = 2, SCLH = 0x0F (4.0 us), SCLL = 0x13 (5.0 us) -> ~100 kHz.
constexpr uint32_t kTiming100kHz = 0x00420F13UL;

constexpr uint32_t kPollTimeout = 100000UL;

volatile uint32_t& gpio_reg(uint32_t offset) {
    return *reinterpret_cast<volatile uint32_t*>(kGpiobBase + offset);
}

volatile uint32_t& i2c_reg(uint32_t offset) {
    return *reinterpret_cast<volatile uint32_t*>(kI2c1Base + offset);
}

uint32_t cr2_nbytes(uint32_t n) {
    return (n & 0xFFUL) << 16;
}

uint32_t cr2_sadd(uint8_t addr) {
    return static_cast<uint32_t>(addr & 0x7FU) << 1;
}

void configure_pin(uint8_t pin) {
    volatile uint32_t& moder = gpio_reg(kModerOffset);
    moder = (moder & ~(3UL << (pin * 2))) | (2UL << (pin * 2)); /* alternate function */

    volatile uint32_t& otyper = gpio_reg(kOtyperOffset);
    otyper |= (1UL << pin); /* open-drain */

    volatile uint32_t& pupdr = gpio_reg(kPupdrOffset);
    pupdr &= ~(3UL << (pin * 2)); /* no internal pull-up/down; external pull-ups used */

    volatile uint32_t& afr = gpio_reg(pin < 8 ? kAfrlOffset : kAfrhOffset);
    const uint32_t shift = (pin % 8) * 4;
    afr = (afr & ~(0xFUL << shift)) | (kI2c1Af << shift); /* AF4 */
}

void abort_transfer() {
    uint32_t timeout = kPollTimeout;
    if (i2c_reg(kIsrOffset) & kIsrBusy) {
        if (i2c_reg(kIsrOffset) & kIsrTc) {
            /* Release SCL stretching in software-end mode. */
            i2c_reg(kCr2Offset) |= kCr2Stop;
        }
        while ((i2c_reg(kIsrOffset) & kIsrBusy) && timeout-- > 0) {
        }
    }
    if (i2c_reg(kIsrOffset) & kIsrBusy) {
        /* Bus stuck: cycle PE to reset the I2C controller state machine. */
        i2c_reg(kCr1Offset) &= ~kCr1Pe;
        for (volatile uint32_t i = 0; i < 1000UL; ++i) {
        }
        i2c_reg(kCr1Offset) |= kCr1Pe;
    }
    i2c_reg(kIcrOffset) = kIcrClearAll;
}

bool wait_bus_idle() {
    uint32_t timeout = kPollTimeout;
    while (i2c_reg(kIsrOffset) & kIsrBusy) {
        if (timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }
    return true;
}

} // namespace

namespace i2c {

void init() {
    RCC_AHB2ENR |= kGpioben;
    (void)RCC_AHB2ENR; /* dummy read to ensure clock enable takes effect */
    RCC_APB1ENR1 |= kI2c1en;
    (void)RCC_APB1ENR1;

    configure_pin(7); /* PB7: I2C1_SDA */
    configure_pin(8); /* PB8: I2C1_SCL */

    i2c_reg(kCr1Offset) = 0; /* PE must be 0 while writing TIMINGR */
    i2c_reg(kCr2Offset) = 0;
    i2c_reg(kTimingrOffset) = kTiming100kHz;
    i2c_reg(kIcrOffset) = kIcrClearAll;
    i2c_reg(kCr1Offset) = kCr1Pe;
}

bool probe(uint8_t addr) {
    i2c_reg(kIcrOffset) = kIcrClearAll;
    if (!wait_bus_idle()) {
        return false;
    }

    /* NBYTES = 0 with AUTOEND = 1: START, 7-bit write address, automatic STOP.
       On NACK the hardware also sends STOP automatically (RM0461). */
    i2c_reg(kCr2Offset) = cr2_sadd(addr) | kCr2Autoend | kCr2Start;

    uint32_t timeout = kPollTimeout;
    while ((i2c_reg(kIsrOffset) & kIsrStopf) == 0) {
        if ((i2c_reg(kIsrOffset) & (kIsrBerr | kIsrArlo | kIsrOvr)) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    const bool acked = (i2c_reg(kIsrOffset) & kIsrNackf) == 0;
    i2c_reg(kIcrOffset) = kIcrClearAll;
    return acked;
}

bool write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    return write_regs(addr, reg, &value, 1);
}

bool write_regs(uint8_t addr, uint8_t reg, const uint8_t* data, uint32_t len) {
    if (len >= 255UL || (len > 0UL && data == nullptr)) {
        return false;
    }

    i2c_reg(kIcrOffset) = kIcrClearAll;
    if (!wait_bus_idle()) {
        return false;
    }

    const uint32_t count = len + 1UL; /* register byte + payload */
    i2c_reg(kCr2Offset) = cr2_sadd(addr) | cr2_nbytes(count) | kCr2Autoend | kCr2Start;

    for (uint32_t i = 0; i < count; ++i) {
        uint32_t timeout = kPollTimeout;
        while ((i2c_reg(kIsrOffset) & kIsrTxis) == 0) {
            if ((i2c_reg(kIsrOffset) & kIsrError) || timeout-- == 0) {
                abort_transfer();
                return false;
            }
        }
        const uint8_t byte = (i == 0UL) ? reg : data[i - 1UL];
        i2c_reg(kTxdrOffset) = byte;
    }

    uint32_t timeout = kPollTimeout;
    while ((i2c_reg(kIsrOffset) & kIsrStopf) == 0) {
        if ((i2c_reg(kIsrOffset) & kIsrError) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    const bool ok = (i2c_reg(kIsrOffset) & kIsrNackf) == 0;
    i2c_reg(kIcrOffset) = kIcrClearAll;
    return ok;
}

bool read_regs(uint8_t addr, uint8_t reg, uint8_t* data, uint32_t len) {
    if (len == 0UL) {
        return true;
    }
    if (len > 255UL || data == nullptr) {
        return false;
    }

    i2c_reg(kIcrOffset) = kIcrClearAll;
    if (!wait_bus_idle()) {
        return false;
    }

    /* Phase 1: write register address byte with AUTOEND = 0 (SCL stretched at TC, no STOP). */
    i2c_reg(kCr2Offset) = cr2_sadd(addr) | cr2_nbytes(1) | kCr2Start;

    uint32_t timeout = kPollTimeout;
    while ((i2c_reg(kIsrOffset) & kIsrTxis) == 0) {
        if ((i2c_reg(kIsrOffset) & kIsrError) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }
    i2c_reg(kTxdrOffset) = reg;

    timeout = kPollTimeout;
    while ((i2c_reg(kIsrOffset) & kIsrTc) == 0) {
        if ((i2c_reg(kIsrOffset) & kIsrError) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    /* Phase 2: repeated START (clears TC per RM0461) + read `len` bytes with AUTOEND = 1
       so the peripheral sends NACK on the final byte and then STOP automatically. */
    i2c_reg(kCr2Offset) = cr2_sadd(addr) | kCr2RdWrn | cr2_nbytes(len) | kCr2Autoend | kCr2Start;

    for (uint32_t i = 0; i < len; ++i) {
        timeout = kPollTimeout;
        while ((i2c_reg(kIsrOffset) & kIsrRxne) == 0) {
            if ((i2c_reg(kIsrOffset) & (kIsrError | kIsrStopf)) || timeout-- == 0) {
                abort_transfer();
                return false;
            }
        }
        data[i] = static_cast<uint8_t>(i2c_reg(kRxdrOffset));
    }

    timeout = kPollTimeout;
    while ((i2c_reg(kIsrOffset) & kIsrStopf) == 0) {
        if ((i2c_reg(kIsrOffset) & kIsrError) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    i2c_reg(kIcrOffset) = kIcrClearAll;
    return true;
}

bool write(uint8_t addr, const uint8_t* data, uint32_t len) {
    if (len == 0UL || len > 255UL || data == nullptr) {
        return false;
    }

    i2c_reg(kIcrOffset) = kIcrClearAll;
    if (!wait_bus_idle()) {
        return false;
    }

    i2c_reg(kCr2Offset) = cr2_sadd(addr) | cr2_nbytes(len) | kCr2Autoend | kCr2Start;

    for (uint32_t i = 0; i < len; ++i) {
        uint32_t timeout = kPollTimeout;
        while ((i2c_reg(kIsrOffset) & kIsrTxis) == 0) {
            if ((i2c_reg(kIsrOffset) & kIsrError) || timeout-- == 0) {
                abort_transfer();
                return false;
            }
        }
        i2c_reg(kTxdrOffset) = data[i];
    }

    uint32_t timeout = kPollTimeout;
    while ((i2c_reg(kIsrOffset) & kIsrStopf) == 0) {
        if ((i2c_reg(kIsrOffset) & kIsrError) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    const bool ok = (i2c_reg(kIsrOffset) & kIsrNackf) == 0;
    i2c_reg(kIcrOffset) = kIcrClearAll;
    return ok;
}

bool read(uint8_t addr, uint8_t* data, uint32_t len) {
    if (len == 0UL || len > 255UL || data == nullptr) {
        return false;
    }

    i2c_reg(kIcrOffset) = kIcrClearAll;
    if (!wait_bus_idle()) {
        return false;
    }

    /* AUTOEND = 1: peripheral NACKs the final byte and generates STOP automatically. */
    i2c_reg(kCr2Offset) = cr2_sadd(addr) | kCr2RdWrn | cr2_nbytes(len) | kCr2Autoend | kCr2Start;

    for (uint32_t i = 0; i < len; ++i) {
        uint32_t timeout = kPollTimeout;
        while ((i2c_reg(kIsrOffset) & kIsrRxne) == 0) {
            if ((i2c_reg(kIsrOffset) & (kIsrError | kIsrStopf)) || timeout-- == 0) {
                abort_transfer();
                return false;
            }
        }
        data[i] = static_cast<uint8_t>(i2c_reg(kRxdrOffset));
    }

    uint32_t timeout = kPollTimeout;
    while ((i2c_reg(kIsrOffset) & kIsrStopf) == 0) {
        if ((i2c_reg(kIsrOffset) & kIsrError) || timeout-- == 0) {
            abort_transfer();
            return false;
        }
    }

    i2c_reg(kIcrOffset) = kIcrClearAll;
    return true;
}

} // namespace i2c
