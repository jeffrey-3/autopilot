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

constexpr uint32_t kCr1Pe     = (1UL << 0);
constexpr uint32_t kCr2Start  = (1UL << 13);
constexpr uint32_t kCr2Stop   = (1UL << 14);
constexpr uint32_t kCr2Autoend = (1UL << 25);

constexpr uint32_t kIsrNackf = (1UL << 4);
constexpr uint32_t kIsrStopf = (1UL << 5);
constexpr uint32_t kIsrBusy  = (1UL << 16);

constexpr uint32_t kIcrNackcf = (1UL << 4);
constexpr uint32_t kIcrStopcf = (1UL << 5);

constexpr uint32_t kI2c1Af = 4UL;

// I2C kernel clock is PCLK1 = 4 MHz at reset.
// PRESC=0 (t_PRESC = 0.25 us), SCLDEL=1, SDADEL=0, SCLH=15 (4.0 us), SCLL=19 (5.0 us):
// SCL period ~10 us including sync/rise delays -> ~100 kHz standard mode.
constexpr uint32_t kTiming100kHz = 0x00100F13UL;

constexpr uint32_t kPollTimeout = 20000UL;

volatile uint32_t& gpio_reg(uint32_t offset) {
    return *reinterpret_cast<volatile uint32_t*>(kGpiobBase + offset);
}

volatile uint32_t& i2c_reg(uint32_t offset) {
    return *reinterpret_cast<volatile uint32_t*>(kI2c1Base + offset);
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

bool wait_isr(uint32_t mask, bool set) {
    uint32_t timeout = kPollTimeout;
    while (static_cast<bool>(i2c_reg(kIsrOffset) & mask) != set) {
        if (timeout-- == 0) {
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
    i2c_reg(kIcrOffset) = kIcrNackcf | kIcrStopcf;
    i2c_reg(kCr1Offset) = kCr1Pe;
}

bool probe(uint8_t addr) {
    i2c_reg(kIcrOffset) = kIcrNackcf | kIcrStopcf;
    if (!wait_isr(kIsrBusy, false)) {
        return false;
    }

    /* NBYTES = 0 with AUTOEND = 1: START, 7-bit write address, automatic STOP on ACK.
       On NACK the hardware also sends STOP automatically. */
    i2c_reg(kCr2Offset) = (static_cast<uint32_t>(addr & 0x7FU) << 1) | kCr2Autoend | kCr2Start;

    if (!wait_isr(kIsrStopf, true)) {
        i2c_reg(kCr2Offset) = kCr2Stop;
        i2c_reg(kIcrOffset) = kIcrStopcf | kIcrNackcf;
        return false;
    }

    const bool acked = (i2c_reg(kIsrOffset) & kIsrNackf) == 0;
    i2c_reg(kIcrOffset) = kIcrStopcf | kIcrNackcf;
    return acked;
}

} // namespace i2c
