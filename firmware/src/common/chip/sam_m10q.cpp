#include "common/chip/sam_m10q.h"

#include "platform/i2c.h"

namespace {

const I2c* g_i2c = nullptr;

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

uint8_t g_addr = 0x42;
bool g_inited = false;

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

// Streaming UBX frame parser. Only NAV-PVT and ACK/NAK payloads are buffered; all other
// frames (including leftover NMEA text and oversized UBX frames) are skipped while their
// checksums are still tracked so framing stays synchronized.
enum class ParseState : uint8_t { Sync1, Sync2, Cls, Id, LenL, LenH, Payload, CkA, CkB };

struct Parser {
    ParseState state = ParseState::Sync1;
    uint8_t cls = 0;
    uint8_t id = 0;
    uint16_t len = 0;
    uint16_t pos = 0;
    uint8_t ck_a = 0;
    uint8_t ck_b = 0;
    bool store = false;
    uint8_t payload[PVT_PAYLOAD_LEN];
};

Parser g_parser;
sam_m10q::Sample g_pvt = {};
bool g_pvt_new = false;
int8_t g_ack_state = 0; /* 0 = none, 1 = ACK-ACK, -1 = ACK-NAK */
uint8_t g_ack_cls = 0;
uint8_t g_ack_id = 0;

void decode_pvt(const uint8_t* p, sam_m10q::Sample& out) {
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

void feed_byte(uint8_t b) {
    switch (g_parser.state) {
    case ParseState::Sync1:
        if (b == UBX_SYNC1) {
            g_parser.state = ParseState::Sync2;
        }
        break;
    case ParseState::Sync2:
        if (b == UBX_SYNC2) {
            g_parser.ck_a = 0;
            g_parser.ck_b = 0;
            g_parser.state = ParseState::Cls;
        } else if (b != UBX_SYNC1) {
            g_parser.state = ParseState::Sync1;
        }
        break;
    case ParseState::Cls:
        g_parser.cls = b;
        ck_add(b, g_parser.ck_a, g_parser.ck_b);
        g_parser.state = ParseState::Id;
        break;
    case ParseState::Id:
        g_parser.id = b;
        ck_add(b, g_parser.ck_a, g_parser.ck_b);
        g_parser.state = ParseState::LenL;
        break;
    case ParseState::LenL:
        g_parser.len = b;
        ck_add(b, g_parser.ck_a, g_parser.ck_b);
        g_parser.state = ParseState::LenH;
        break;
    case ParseState::LenH:
        g_parser.len |= static_cast<uint16_t>(b) << 8;
        ck_add(b, g_parser.ck_a, g_parser.ck_b);
        g_parser.pos = 0;
        g_parser.store = (g_parser.cls == UBX_CLASS_NAV && g_parser.id == UBX_NAV_PVT_ID &&
                          g_parser.len == PVT_PAYLOAD_LEN) ||
                         (g_parser.cls == UBX_CLASS_ACK &&
                          (g_parser.id == UBX_ACK_ACK_ID || g_parser.id == UBX_ACK_NAK_ID) &&
                          g_parser.len == 2U);
        g_parser.state = (g_parser.len == 0U) ? ParseState::CkA : ParseState::Payload;
        break;
    case ParseState::Payload:
        ck_add(b, g_parser.ck_a, g_parser.ck_b);
        if (g_parser.store) {
            g_parser.payload[g_parser.pos] = b;
        }
        ++g_parser.pos;
        if (g_parser.pos >= g_parser.len) {
            g_parser.state = ParseState::CkA;
        }
        break;
    case ParseState::CkA:
        if (b == g_parser.ck_a) {
            g_parser.state = ParseState::CkB;
        } else {
            g_parser.state = (b == UBX_SYNC1) ? ParseState::Sync2 : ParseState::Sync1;
        }
        break;
    case ParseState::CkB:
        if (b == g_parser.ck_b && g_parser.store) {
            if (g_parser.cls == UBX_CLASS_NAV && g_parser.id == UBX_NAV_PVT_ID) {
                decode_pvt(g_parser.payload, g_pvt);
                g_pvt_new = true;
            } else if (g_parser.cls == UBX_CLASS_ACK) {
                g_ack_cls = g_parser.payload[0];
                g_ack_id = g_parser.payload[1];
                g_ack_state = (g_parser.id == UBX_ACK_ACK_ID) ? 1 : -1;
            }
        }
        g_parser.state = (b == UBX_SYNC1) ? ParseState::Sync2 : ParseState::Sync1;
        break;
    }
}

// Reads one chunk of pending bytes from the DDC stream via random read of 0xFD/0xFE
// (repeated START, Figure 7) followed by current-address read at 0xFF (Figure 8).
// Reading 0xFD and 0xFE advances the receiver's address pointer to 0xFF, where it stays.
// Returns false only on I2C communication error (zero bytes available is not an error).
bool service_i2c() {
    uint8_t hdr[2];
    if (!g_i2c->read_regs(g_addr, REG_BYTES_AVAILABLE_MSB, hdr, sizeof(hdr))) {
        return false;
    }
    uint32_t avail = (static_cast<uint32_t>(hdr[0]) << 8) | hdr[1];
    avail &= 0x7FFFUL; /* ignore rare spurious MSB seen on some u-blox I2C setups */
    if (avail == 0UL) {
        return true;
    }

    uint8_t buf[MAX_CHUNK_READ];
    uint32_t chunk = (avail > sizeof(buf)) ? sizeof(buf) : avail;
    if (!g_i2c->read(g_addr, buf, chunk)) {
        return false;
    }
    for (uint32_t i = 0; i < chunk; ++i) {
        feed_byte(buf[i]);
    }
    return true;
}

bool valset_ack_done() {
    return g_ack_state != 0 && g_ack_cls == UBX_CLASS_CFG && g_ack_id == UBX_CFG_VALSET_ID;
}

} // namespace

namespace sam_m10q {

bool init(const I2c& i2c, uint8_t addr) {
    g_i2c = &i2c;
    g_addr = addr & 0x7FU;
    g_inited = false;
    g_pvt_new = false;
    g_ack_state = 0;
    /* Reset scalar parser fields explicitly (no struct assignment -> no libc memset). */
    g_parser.state = ParseState::Sync1;
    g_parser.cls = 0;
    g_parser.id = 0;
    g_parser.len = 0;
    g_parser.pos = 0;
    g_parser.ck_a = 0;
    g_parser.ck_b = 0;
    g_parser.store = false;

    delay_ms(20);

    uint8_t frame[64];
    const uint32_t frame_len = build_cfg_valset(frame);

    /* Write raw UBX bytes (>= 2 bytes per I2C transaction, STOP at end; no register byte). */
    for (uint32_t attempt = 0; attempt < 3UL; ++attempt) {
        g_ack_state = 0;
        if (g_i2c->write(g_addr, frame, frame_len)) {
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
            if (g_ack_state == 1 && valset_ack_done()) {
                g_inited = true;
                g_pvt_new = false;
                return true;
            }
            if (g_ack_state == -1 && valset_ack_done()) {
                return false; /* receiver rejected a config key/value: retrying unchanged will NAK again */
            }
        }
        delay_ms(100);
    }
    return false;
}

bool read(Sample& out) {
    if (!g_inited) {
        return false;
    }

    g_pvt_new = false; /* return a solution received after this call started */
    for (uint32_t iter = 0; iter < 240UL; ++iter) { /* up to ~1.2 s (4+ epochs at 4 Hz, >1 epoch at 1 Hz) */
        if (g_pvt_new) {
            g_pvt_new = false;
            out = g_pvt;
            return true;
        }
        if (!service_i2c()) {
            return false;
        }
        delay_ms(5);
    }
    return false;
}

} // namespace sam_m10q
