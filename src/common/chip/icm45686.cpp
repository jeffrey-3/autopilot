#include "common/chip/icm45686.h"

#include "platform/i2c.h"

namespace {

// User bank 0 direct registers (datasheet DS-000577 section 16.1)
constexpr uint8_t REG_DATA_START    = 0x00; /* ACCEL_DATA_X1_UI .. TEMP_DATA0_UI (14 bytes) */
constexpr uint8_t REG_TEMP_START    = 0x0C; /* TEMP_DATA1_UI, TEMP_DATA0_UI (2 bytes) */
constexpr uint8_t REG_PWR_MGMT0     = 0x10;
constexpr uint8_t REG_ACCEL_CONFIG0 = 0x1B;
constexpr uint8_t REG_GYRO_CONFIG0  = 0x1C;
constexpr uint8_t REG_WHO_AM_I       = 0x72;
constexpr uint8_t REG_MISC2        = 0x7F;

constexpr uint8_t EXPECTED_WHO_AM_I = 0xE9;
constexpr uint8_t SOFT_RST_BIT     = (1U << 1);

constexpr uint8_t PWR_MGMT0_OFF = 0x00;
constexpr uint8_t PWR_MGMT0_LN  = 0x0F; /* gyro_mode = 11 (LN), accel_mode = 11 (LN) */

// ACCEL_UI_FS_SEL = 1 (±16 g -> 2048 LSB/g), ACCEL_ODR = 0x08 (200 Hz).
// ±16 g is used rather than ±32 g per silicon behavior reported for this part.
constexpr uint8_t ACCEL_CONFIG_VAL = 0x18;

// GYRO_UI_FS_SEL = 1 (±2000 dps -> 16.384 LSB/(deg/s)), GYRO_ODR = 0x08 (200 Hz).
constexpr uint8_t GYRO_CONFIG_VAL = 0x18;

// Coarse busy-wait calibrated for the 4 MHz MSI core clock (no timer configured yet).
void delay_us(uint32_t us) {
    uint32_t count = us + (us / 2U); /* subs + bne (~3-4 cycles/iter) -> slightly over-delays */
    __asm volatile(
        "1:\n"
        "subs %0, %0, #1\n"
        "bne 1b\n"
        : "+r"(count)
        :
        : "cc");
}

void delay_ms(uint32_t ms) {
    delay_us(ms * 1000UL);
}

int16_t read_le_i16(const uint8_t* p) {
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) |
                                (static_cast<uint16_t>(p[1]) << 8));
}

} // namespace

bool Icm45686::init() const {
    delay_ms(3); /* datasheet power-up to register access is 1 ms min */

    /* AN-000364: retry the first I2C transaction after power-up if NACKed. */
    uint8_t who = 0;
    bool comm_ok = false;
    for (uint32_t attempt = 0; attempt < 5UL; ++attempt) {
        if (i2c_.read_regs(addr_, REG_WHO_AM_I, &who, 1)) {
            comm_ok = true;
            break;
        }
        delay_ms(2);
    }
    if (!comm_ok || who != EXPECTED_WHO_AM_I) {
        return false;
    }

    if (!i2c_.write_reg(addr_, REG_MISC2, SOFT_RST_BIT)) {
        return false;
    }
    delay_ms(2);

    /* Wait for SOFT_RST to self-clear (up to 20 ms). */
    bool reset_done = false;
    for (uint32_t i = 0; i < 20UL; ++i) {
        uint8_t v = 0;
        if (!i2c_.read_regs(addr_, REG_MISC2, &v, 1)) {
            return false;
        }
        if ((v & SOFT_RST_BIT) == 0) {
            reset_done = true;
            break;
        }
        delay_ms(1);
    }
    if (!reset_done) {
        return false;
    }

    if (!i2c_.write_reg(addr_, REG_PWR_MGMT0, PWR_MGMT0_OFF)) {
        return false;
    }
    delay_ms(1);

    if (!i2c_.write_reg(addr_, REG_ACCEL_CONFIG0, ACCEL_CONFIG_VAL) ||
        !i2c_.write_reg(addr_, REG_GYRO_CONFIG0, GYRO_CONFIG_VAL) ||
        !i2c_.write_reg(addr_, REG_PWR_MGMT0, PWR_MGMT0_LN)) {
        return false;
    }

    /* Datasheet startup times: accel 10 ms, gyro 35 ms from LN enable to valid data. */
    delay_ms(40);

    if (!i2c_.read_regs(addr_, REG_WHO_AM_I, &who, 1) || who != EXPECTED_WHO_AM_I) {
        return false;
    }
    return true;
}

bool Icm45686::read(Sample& out) const {
    uint8_t buf[14];
    if (!i2c_.read_regs(addr_, REG_DATA_START, buf, sizeof(buf))) {
        return false;
    }

    /* Default SREG_DATA_ENDIAN_SEL = 0: 16-bit samples are returned low byte then high byte. */
    const int16_t ax = read_le_i16(&buf[0]);
    const int16_t ay = read_le_i16(&buf[2]);
    const int16_t az = read_le_i16(&buf[4]);
    const int16_t gx = read_le_i16(&buf[6]);
    const int16_t gy = read_le_i16(&buf[8]);
    const int16_t gz = read_le_i16(&buf[10]);
    const int16_t t  = read_le_i16(&buf[12]);

    out.ax = static_cast<float>(ax) * (16.0f / 32768.0f);
    out.ay = static_cast<float>(ay) * (16.0f / 32768.0f);
    out.az = static_cast<float>(az) * (16.0f / 32768.0f);
    out.gx = static_cast<float>(gx) * (2000.0f / 32768.0f);
    out.gy = static_cast<float>(gy) * (2000.0f / 32768.0f);
    out.gz = static_cast<float>(gz) * (2000.0f / 32768.0f);
    out.temp_c = (static_cast<float>(t) / 128.0f) + 25.0f;
    return true;
}

bool Icm45686::read_temperature(float& temp_c) const {
    uint8_t buf[2];
    if (!i2c_.read_regs(addr_, REG_TEMP_START, buf, sizeof(buf))) {
        return false;
    }
    temp_c = (static_cast<float>(read_le_i16(buf)) / 128.0f) + 25.0f;
    return true;
}
