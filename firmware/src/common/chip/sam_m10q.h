#pragma once

#include <stdint.h>

class I2c;

class SamM10q {
public:
    struct Sample {
        uint32_t itow_ms;           // GPS time of week in ms
        uint16_t year;              // UTC year
        uint8_t month, day;         // UTC month (1..12), day (1..31)
        uint8_t hour, min, sec;     // UTC time of day
        uint8_t fix_type;           // 0 = no fix, 1 = dead reckoning, 2 = 2D, 3 = 3D, 4 = GNSS+DR, 5 = time only
        bool fix_ok;                // true when gnssFixOK flag is set (fix within DOP/accuracy masks)
        uint8_t num_sv;             // number of satellites used in the solution
        int32_t lon_e7, lat_e7;     // longitude and latitude in 1e-7 deg (multiply by 1e-7f for degrees)
        float alt_m;                // altitude above mean sea level (hMSL) in metres
        float h_acc_m;              // horizontal accuracy estimate in metres
        float vel_n, vel_e, vel_d;  // NED velocity in m/s
        float g_speed_mps;          // 2D ground speed in m/s
        float head_deg;             // heading of motion in degrees (meaningful when moving)
    };

    // Binds the driver to an initialized I2C bus and a 7-bit address (default 0x42).
    SamM10q(const I2c& i2c, uint8_t addr = 0x42)
        : i2c_(i2c), addr_(static_cast<uint8_t>(addr & 0x7FU)) {}

    // Initializes the receiver.
    // Applies RAM-layer UBX-CFG-VALSET (nothing written to BBR/flash) to enable UBX input/output
    // on I2C, output UBX-NAV-PVT at 4 Hz (default measurement rate is 1 Hz), disable NMEA output
    // on I2C, and extend the I2C stream timeout. Waits for UBX-ACK-ACK confirming the config.
    // Returns true on success.
    bool init();

    // Waits (up to ~1.2 s) for and decodes the next valid UBX-NAV-PVT message on I2C.
    // UBX-NAV-PVT is produced every navigation epoch even without a satellite fix
    // (check fix_type / fix_ok to know whether the position is a valid fix).
    // Returns false if init() has not succeeded, on I2C error, or if no PVT arrives in time.
    bool read(Sample& out);

private:
    enum class ParseState : uint8_t { Sync1, Sync2, Cls, Id, LenL, LenH, Payload, CkA, CkB };

    void feed_byte(uint8_t b);
    bool service_i2c();
    bool valset_ack_done() const;

    const I2c& i2c_;
    uint8_t addr_;

    // UBX frame parser state.
    ParseState state_ = ParseState::Sync1;
    uint8_t cls_ = 0;
    uint8_t id_ = 0;
    uint16_t len_ = 0;
    uint16_t pos_ = 0;
    uint8_t ck_a_ = 0;
    uint8_t ck_b_ = 0;
    bool store_ = false;
    uint8_t payload_[92]; /* UBX-NAV-PVT payload size (92 bytes) */

    Sample pvt_;
    bool pvt_new_ = false;
    bool inited_ = false;
    int8_t ack_state_ = 0; /* 0 = none, 1 = ACK-ACK, -1 = ACK-NAK */
    uint8_t ack_cls_ = 0;
    uint8_t ack_id_ = 0;
};
