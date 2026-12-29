#include "common/chip/sam_m10q.h"

#include "platform/i2c.h"

namespace {

// DDC (I2C) registers (SAM-M10Q Integration Manual UBX-22020019 section 3.2.2)
constexpr uint8_t REG_BYTES_AVAILABLE_MSB = 0xFD; /* 0xFD = MSB, 0xFE = LSB of bytes available */
constexpr uint32_t MAX_CHUNK_READ        = 64;   /* stream bytes read per transaction at 0xFF */

// UBX framing (Interface Description UBX-21035062 section 3.4)
constexpr uint8_t UBX_SYNC1         = 0xB5;
constexpr uint8_t UBX_SYNC2         = 0x62;
constexpr uint8_t UBX_CLASS_ACK      = 0x05;
constexpr uint8_t UBX_ACK_NAK_ID      = 0x00;
constexpr uint8_t UBX_ACK_ACK_ID      = 0x01;
constexpr uint8_t UBX_CLASS_NAV      = 0x01;
constexpr uint8_t UBX_NAV_PVT_ID      = 0x07;
constexpr uint8_t UBX_CLASS_CFG      = 0x06;
constexpr uint8_t UBX_CFG_VALSET_ID   = 0x8A;
constexpr uint16_t PVT_PAYLOAD_LEN   = 92; /* UBX-NAV-PVT payload size (section 3.15.11.1) */

// Configuration keys (Interface Description section 4.9). Value storage width is given by
// bits 30:28 of the key: 0x1 -> L (1 byte), 0x2 -> U1 (1 byte), 0x3 -> U2 (2 bytes).
constexpr uint32_t KEY_I2C_IN_PROT_UBX      = 0x10710001UL; /* CFG-I2CINPROT-UBX */
constexpr uint32_t KEY_I2C_OUT_PROT_UBX     = 0x10720001UL; /* CFG-I2COUTPROT-UBX */
constexpr uint32_t KEY_I2C_OUT_PROT_NMEA    = 0x10720002UL; /* CFG-I2COUTPROT-NMEA */
constexpr uint32_t KEY_I2C_EXT_TIMEOUT     = 0x10510002UL; /* CFG-I2C-EXTENDEDTIMEOUT */
constexpr uint32_t KEY_MSG_OUT_NAV_PVT_I2C   = 0x20910006UL; /* CFG-MSGOUT-UBX_NAV_PVT_I2C */
constexpr uint32_t KEY_RATE_MEAS          = 0x30210001UL; /* CFG-RATE-MEAS (U2, ms) */
constexpr uint16_t MEAS_PERIOD_MS         = 250;          /* 4 Hz (default constellation max is 4 Hz) */

// Coarse busy-wait calibrated for the 4 MHz MSI core clock (no timer configured yet).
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

uint16_t read_u16_le(const uint8_t* p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                                 (static_cast<uint16_t>(p[1]) << 8));
}

uint32_t read_u32_le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

int32_t read_i32_le(const uint8_t* p) {
    return static_cast<int32_t>(read_u32_le(p));
}

void put_u8(uint8_t* buf, uint32_t& pos, uint8_t v) {
    buf[pos++] = v;
}

void put_u16le(uint8_t* buf, uint32_t& pos, uint16_t v) {
    put_u8(buf, pos, static_cast<uint8_t>(v & 0xFFU));
    put_u8(buf, pos, static_cast<uint8_t>(v >> 8));
}

void put_u32le(uint8_t* buf, uint32_t& pos, uint32_t v) {
    put_u16le(buf, pos, static_cast<uint16_t>(v & 0xFFFFUL));
    put_u16le(buf, pos, static_cast<uint16_t>(v >> 16));
}

void ck_add(uint8_t b, uint8_t& ck_a, uint8_t& ck_b) {
    ck_a = static_cast<uint8_t>(ck_a + b);
    ck_b = static_cast<uint8_t>(ck_b + ck_a);
}

// Builds UBX-CFG-VALSET (version 0, RAM layer only) into `frame` (needs 43 bytes).
// Key-value pairs are unpadded little-endian per Interface Description section 4.5.
uint32_t build_cfg_valset(uint8_t* frame) {
    uint32_t pos = 0;
    put_u8(frame, pos, UBX_SYNC1);
    put_u8(frame, pos, UBX_SYNC2);
    put_u8(frame, pos, UBX_CLASS_CFG);
    put_u8(frame, pos, UBX_CFG_VALSET_ID);
    const uint32_t len_pos = pos;
    put_u16le(frame, pos, 0); /* patched with payload length below */

    const uint32_t payload_start = pos;
    put_u8(frame, pos, 0x00); /* version = 0 */
    put_u8(frame, pos, 0x01); /* layers: bit 0 = RAM only (leave BBR/flash and UART1 config untouched) */
    put_u8(frame, pos, 0x00); /* reserved */
    put_u8(frame, pos, 0x00); /* reserved */

    put_u32le(frame, pos, KEY_I2C_IN_PROT_UBX);     put_u8(frame, pos, 1); /* L */
    put_u32le(frame, pos, KEY_I2C_OUT_PROT_UBX);    put_u8(frame, pos, 1); /* L */
    put_u32le(frame, pos, KEY_I2C_OUT_PROT_NMEA);   put_u8(frame, pos, 0); /* L */
    put_u32le(frame, pos, KEY_I2C_EXT_TIMEOUT);    put_u8(frame, pos, 1); /* L */
    put_u32le(frame, pos, KEY_MSG_OUT_NAV_PVT_I2C);  put_u8(frame, pos, 1); /* U1 */
    put_u32le(frame, pos, KEY_RATE_MEAS);         put_u16le(frame, pos, MEAS_PERIOD_MS); /* U2 */

    const uint16_t payload_len = static_cast<uint16_t>(pos - payload_start);
    frame[len_pos] = static_cast<uint8_t>(payload_len & 0xFFU);
    frame[len_pos + 1U] = static_cast<uint8_t>(payload_len >> 8);

    uint8_t ck_a = 0, ck_b = 0;
    for (uint32_t i = 2; i < pos; ++i) { /* class, id, length and payload */
        ck_add(frame[i], ck_a, ck_b);
    }
    put_u8(frame, pos, ck_a);
    put_u8(frame, pos, ck_b);
    return pos;
}

void decode_pvt(const uint8_t* p, SamM10q::Sample& out) {
    out.itow_ms = read_u32_le(&p[0]);
    out.year = read_u16_le(&p[4]);
    out.month = p[6];
    out.day = p[7];
    out.hour = p[8];
    out.min = p[9];
    out.sec = p[10];
    out.fix_type = p[20];
    out.fix_ok = (p[21] & 0x01U) != 0U; /* flags bit 0: gnssFixOK */
    out.num_sv = p[23];
    out.lon_e7 = read_i32_le(&p[24]);
    out.lat_e7 = read_i32_le(&p[28]);
    out.alt_m = static_cast<float>(read_i32_le(&p[36])) * 0.001f; /* hMSL mm -> m */
    out.h_acc_m = static_cast<float>(read_u32_le(&p[40])) * 0.001f; /* mm -> m */
    out.vel_n = static_cast<float>(read_i32_le(&p[48])) * 0.001f; /* mm/s -> m/s */
    out.vel_e = static_cast<float>(read_i32_le(&p[52])) * 0.001f;
    out.vel_d = static_cast<float>(read_i32_le(&p[56])) * 0.001f;
    out.g_speed_mps = static_cast<float>(read_i32_le(&p[60])) * 0.001f;
    out.head_deg = static_cast<float>(read_i32_le(&p[64])) * 0.00001f; /* 1e-5 deg -> deg */
}

} // namespace

// Streaming UBX frame parser. Only NAV-PVT and ACK/NAK payloads are buffered; all other
// frames (including leftover NMEA text and oversized UBX frames) are skipped while their
// checksums are still tracked so framing stays synchronized.
void SamM10q::feed_byte(uint8_t b) {
    switch (state_) {
    case ParseState::Sync1:
        if (b == UBX_SYNC1) {
            state_ = ParseState::Sync2;
        }
        break;
    case ParseState::Sync2:
        if (b == UBX_SYNC2) {
            ck_a_ = 0;
            ck_b_ = 0;
            state_ = ParseState::Cls;
        } else if (b != UBX_SYNC1) {
            state_ = ParseState::Sync1;
        }
        break;
    case ParseState::Cls:
        cls_ = b;
        ck_add(b, ck_a_, ck_b_);
        state_ = ParseState::Id;
        break;
    case ParseState::Id:
        id_ = b;
        ck_add(b, ck_a_, ck_b_);
        state_ = ParseState::LenL;
        break;
    case ParseState::LenL:
        len_ = b;
        ck_add(b, ck_a_, ck_b_);
        state_ = ParseState::LenH;
        break;
    case ParseState::LenH:
        len_ |= static_cast<uint16_t>(b) << 8;
        ck_add(b, ck_a_, ck_b_);
        pos_ = 0;
        store_ = (cls_ == UBX_CLASS_NAV && id_ == UBX_NAV_PVT_ID &&
                  len_ == PVT_PAYLOAD_LEN) ||
                 (cls_ == UBX_CLASS_ACK &&
                  (id_ == UBX_ACK_ACK_ID || id_ == UBX_ACK_NAK_ID) &&
                  len_ == 2U);
        state_ = (len_ == 0U) ? ParseState::CkA : ParseState::Payload;
        break;
    case ParseState::Payload:
        ck_add(b, ck_a_, ck_b_);
        if (store_) {
            payload_[pos_] = b;
        }
        ++pos_;
        if (pos_ >= len_) {
            state_ = ParseState::CkA;
        }
        break;
    case ParseState::CkA:
        if (b == ck_a_) {
            state_ = ParseState::CkB;
        } else {
            state_ = (b == UBX_SYNC1) ? ParseState::Sync2 : ParseState::Sync1;
        }
        break;
    case ParseState::CkB:
        if (b == ck_b_ && store_) {
            if (cls_ == UBX_CLASS_NAV && id_ == UBX_NAV_PVT_ID) {
                decode_pvt(payload_, pvt_);
                pvt_new_ = true;
            } else if (cls_ == UBX_CLASS_ACK) {
                ack_cls_ = payload_[0];
                ack_id_ = payload_[1];
                ack_state_ = (id_ == UBX_ACK_ACK_ID) ? 1 : -1;
            }
        }
        state_ = (b == UBX_SYNC1) ? ParseState::Sync2 : ParseState::Sync1;
        break;
    }
}

// Reads one chunk of pending bytes from the DDC stream via random read of 0xFD/0xFE
// (repeated START, Figure 7) followed by current-address read at 0xFF (Figure 8).
// Reading 0xFD and 0xFE advances the receiver's address pointer to 0xFF, where it stays.
// Returns false only on I2C communication error (zero bytes available is not an error).
bool SamM10q::service_i2c() {
    uint8_t hdr[2];
    if (!i2c_.read_regs(addr_, REG_BYTES_AVAILABLE_MSB, hdr, sizeof(hdr))) {
        return false;
    }
    uint32_t avail = (static_cast<uint32_t>(hdr[0]) << 8) | hdr[1];
    avail &= 0x7FFFUL; /* ignore rare spurious MSB seen on some u-blox I2C setups */
    if (avail == 0UL) {
        return true;
    }

    uint8_t buf[MAX_CHUNK_READ];
    uint32_t chunk = (avail > sizeof(buf)) ? sizeof(buf) : avail;
    if (!i2c_.read(addr_, buf, chunk)) {
        return false;
    }
    for (uint32_t i = 0; i < chunk; ++i) {
        feed_byte(buf[i]);
    }
    return true;
}

bool SamM10q::valset_ack_done() const {
    return ack_state_ != 0 && ack_cls_ == UBX_CLASS_CFG && ack_id_ == UBX_CFG_VALSET_ID;
}

bool SamM10q::init() {
    inited_ = false;
    pvt_new_ = false;
    ack_state_ = 0;
    /* Reset scalar parser fields explicitly (no struct assignment -> no libc memset). */
    state_ = ParseState::Sync1;
    cls_ = 0;
    id_ = 0;
    len_ = 0;
    pos_ = 0;
    ck_a_ = 0;
    ck_b_ = 0;
    store_ = false;

    delay_ms(20);

    uint8_t frame[64];
    const uint32_t frame_len = build_cfg_valset(frame);

    /* Write raw UBX bytes (>= 2 bytes per I2C transaction, STOP at end; no register byte). */
    for (uint32_t attempt = 0; attempt < 3UL; ++attempt) {
        ack_state_ = 0;
        if (i2c_.write(addr_, frame, frame_len)) {
            for (uint32_t t = 0; t < 120UL; ++t) { /* spec guarantees UBX-ACK-ACK within 1 s; allow ~1.2 s */
                if (valset_ack_done()) {
                    break;
                }
                if (!service_i2c()) {
                    break; /* I2C NACK/error: retry whole VALSET */
                }
                if (valset_ack_done()) {
                    break;
                }
                delay_ms(10);
            }
            if (ack_state_ == 1 && valset_ack_done()) {
                inited_ = true;
                pvt_new_ = false;
                return true;
            }
            if (ack_state_ == -1 && valset_ack_done()) {
                return false; /* receiver rejected a config key/value: retrying unchanged will NAK again */
            }
        }
        delay_ms(100);
    }
    return false;
}

bool SamM10q::read(Sample& out) {
    if (!inited_) {
        return false;
    }

    pvt_new_ = false; /* return a solution received after this call started */
    for (uint32_t iter = 0; iter < 240UL; ++iter) { /* up to ~1.2 s (4+ epochs at 4 Hz, >1 epoch at 1 Hz) */
        if (pvt_new_) {
            pvt_new_ = false;
            out = pvt_;
            return true;
        }
        if (!service_i2c()) {
            return false;
        }
        delay_ms(5);
    }
    return false;
}
