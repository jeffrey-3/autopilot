#pragma once

#include <stdint.h>

class I2c;

namespace sam_m10q {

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

// Initializes a SAM-M10Q at 7-bit I2C address `addr` (default 0x42).
// Applies RAM-layer UBX-CFG-VALSET (nothing written to BBR/flash) to enable UBX input/output
// on I2C, output UBX-NAV-PVT at 4 Hz (default measurement rate is 1 Hz), disable NMEA output
// on I2C, and extend the I2C stream timeout. Waits for UBX-ACK-ACK confirming the config.
// Requires `i2c` to be initialized. Returns true on success.
bool init(const I2c& i2c, uint8_t addr = 0x42);

// Waits (up to ~1.2 s) for and decodes the next valid UBX-NAV-PVT message on I2C.
// UBX-NAV-PVT is produced every navigation epoch even without a satellite fix
// (check fix_type / fix_ok to know whether the position is a valid fix).
// Returns false if init() has not succeeded, on I2C error, or if no PVT arrives in time.
// Uses the address from the last call to init().
bool read(Sample& out);

} // namespace sam_m10q
