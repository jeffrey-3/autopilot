#include "common/chip/ms5611.h"

#include "platform/i2c.h"

namespace {

const I2c* g_i2c = nullptr;

// Datasheet DS MS5611-01BA03 command bytes (Figure 4)
constexpr uint8_t CMD_RESET           = 0x1E;
constexpr uint8_t CMD_ADC_READ         = 0x00;
constexpr uint8_t CMD_CONVERT_D1_OSR4096 = 0x48; /* pressure, OSR = 4096 */
constexpr uint8_t CMD_CONVERT_D2_OSR4096 = 0x58; /* temperature, OSR = 4096 */
constexpr uint8_t CMD_PROM_READ_BASE    = 0xA0; /* + 2 * word_index (0..7) */

constexpr uint32_t PROM_WORDS = 8;

uint8_t g_addr = 0x76;
uint16_t g_c[PROM_WORDS] = {}; /* C1..C6 stored at g_c[1]..g_c[6] */
bool g_cal_valid = false;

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

void delay_ms(uint32_t ms) {
    delay_us(ms * 1000UL);
}

// AN520 CRC-4 over the 8 PROM words (PROM[7] low byte zeroed during calculation).
uint8_t prom_crc4(uint16_t* prom) {
    uint16_t n_rem = 0;
    for (uint32_t cnt = 0; cnt < 16UL; ++cnt) {
        const uint16_t byte = (cnt & 1U)
            ? (prom[cnt >> 1] & 0x00FFU)
            : (prom[cnt >> 1] >> 8);
        n_rem ^= byte;
        for (uint32_t bit = 0; bit < 8UL; ++bit) {
            if (n_rem & 0x8000U) {
                n_rem = static_cast<uint16_t>((n_rem << 1) ^ 0x3000U);
            } else {
                n_rem = static_cast<uint16_t>(n_rem << 1);
            }
        }
    }
    return static_cast<uint8_t>((n_rem >> 12) & 0x0FU);
}

// Datasheet Figures 11 & 12: STOP after the PROM command byte, then a fresh
// read-only START to clock out 16 bits MSB-first (not a repeated START).
bool read_prom_word(uint8_t index, uint16_t& out) {
    uint8_t cmd = static_cast<uint8_t>(CMD_PROM_READ_BASE + index * 2U);
    if (!g_i2c->write(g_addr, &cmd, 1)) {
        return false;
    }

    uint8_t buf[2];
    if (!g_i2c->read(g_addr, buf, 2)) {
        return false;
    }

    out = static_cast<uint16_t>((static_cast<uint16_t>(buf[0]) << 8) | buf[1]);
    return true;
}

// Datasheet Figures 13, 14 & 15: conversion command + STOP, wait conversion time,
// ADC read command (0x00) + STOP, then a fresh read-only START for 24 bits MSB-first.
bool read_adc(uint8_t convert_cmd, uint32_t& out) {
    uint8_t cmd = convert_cmd;
    if (!g_i2c->write(g_addr, &cmd, 1)) {
        return false;
    }

    /* OSR 4096 max conversion time is 9.04 ms (datasheet table p.3). */
    delay_ms(10);

    cmd = CMD_ADC_READ;
    if (!g_i2c->write(g_addr, &cmd, 1)) {
        return false;
    }

    uint8_t buf[3];
    if (!g_i2c->read(g_addr, buf, 3)) {
        return false;
    }

    out = (static_cast<uint32_t>(buf[0]) << 16) |
          (static_cast<uint32_t>(buf[1]) << 8) |
          static_cast<uint32_t>(buf[2]);

    /* Datasheet p.11: ADC read returns 0 if no conversion result is ready. */
    return out != 0UL;
}

} // namespace

namespace ms5611 {

bool init(const I2c& i2c, uint8_t addr) {
    g_i2c = &i2c;
    g_addr = addr & 0x7FU;
    g_cal_valid = false;

    delay_ms(5); /* power-on settle before first I2C access */

    bool reset_ok = false;
    uint8_t cmd = CMD_RESET;
    for (uint32_t attempt = 0; attempt < 5UL; ++attempt) {
        if (g_i2c->write(g_addr, &cmd, 1)) {
            reset_ok = true;
            break;
        }
        delay_ms(2);
    }
    if (!reset_ok) {
        return false;
    }

    /* PROM reload into internal registers takes max 2.8 ms after reset. */
    delay_ms(5);

    uint16_t prom[PROM_WORDS];
    bool all_zero = true;
    for (uint8_t i = 0; i < PROM_WORDS; ++i) {
        if (!read_prom_word(i, prom[i])) {
            return false;
        }
        if (prom[i] != 0U) {
            all_zero = false;
        }
    }
    if (all_zero) {
        return false;
    }

    /* CRC-4 sits in the low nibble of PROM word 7 (serial code in bits 15:4). */
    const uint8_t crc_stored = static_cast<uint8_t>(prom[7] & 0x0FU);
    uint16_t crc_buf[PROM_WORDS];
    for (uint8_t i = 0; i < PROM_WORDS; ++i) {
        crc_buf[i] = prom[i];
    }
    crc_buf[7] &= 0xFF00U;
    if (prom_crc4(crc_buf) != crc_stored) {
        return false;
    }

    for (uint8_t i = 1; i <= 6U; ++i) {
        g_c[i] = prom[i];
    }
    g_cal_valid = true;
    return true;
}

bool read(Sample& out) {
    if (!g_cal_valid) {
        return false;
    }

    uint32_t d2 = 0; /* uncompensated temperature */
    uint32_t d1 = 0; /* uncompensated pressure */
    if (!read_adc(CMD_CONVERT_D2_OSR4096, d2) || !read_adc(CMD_CONVERT_D1_OSR4096, d1)) {
        return false;
    }

    /* Datasheet Figure 2 (page 8) + Figure 3 (page 9) MS5611 compensation.
       TEMP is kept in 0.01 °C units and pressure in 0.01 mbar (= Pa). */
    const float dT = static_cast<float>(static_cast<int32_t>(d2) - (static_cast<int32_t>(g_c[5]) << 8));
    float temp = 2000.0f + (dT * static_cast<float>(g_c[6])) / 8388608.0f; /* dT * C6 / 2^23 */
    float off  = static_cast<float>(g_c[2]) * 65536.0f + (static_cast<float>(g_c[4]) * dT) / 128.0f; /* C2*2^16 + C4*dT/2^7 */
    float sens = static_cast<float>(g_c[1]) * 32768.0f + (static_cast<float>(g_c[3]) * dT) / 256.0f; /* C1*2^15 + C3*dT/2^8 */

    if (temp < 2000.0f) { /* TEMP < 20 °C */
        const float t_off = temp - 2000.0f;
        const float t_low = temp + 1500.0f;
        float t2    = (dT * dT) / 2147483648.0f;      /* dT^2 / 2^31 */
        float off2  = 5.0f * t_off * t_off / 2.0f;    /* 5*(TEMP-2000)^2 / 2^1 */
        float sens2 = 5.0f * t_off * t_off / 4.0f;    /* 5*(TEMP-2000)^2 / 2^2 */
        if (temp < -1500.0f) { /* TEMP < -15 °C */
            off2  += 7.0f * t_low * t_low;
            sens2 += 11.0f * t_low * t_low / 2.0f;    /* 11*(TEMP+1500)^2 / 2^1 */
        }
        temp -= t2;
        off  -= off2;
        sens -= sens2;
    }
    /* MS5611 has no >20 °C second-order branch (Figure 3). */

    const float p_pa = ((static_cast<float>(d1) * sens) / 2097152.0f - off) / 32768.0f;

    out.pressure_pa = p_pa;
    out.temp_c = temp * 0.01f;
    return true;
}

} // namespace ms5611
