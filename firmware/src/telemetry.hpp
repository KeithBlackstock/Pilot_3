// Shared telemetry struct written by main.cpp's loop and polled by
// tools/pilot3_attitude_monitor.py over the same OpenOCD telnet link
// pilot3_swd_probe.py uses (mdw at a fixed, known address) -- no
// semihosting, so nothing here blocks the sensor loop on a print.
#pragma once
#include <cstdint>

#include "ibus.hpp"

struct Telemetry {
    uint32_t seq;
    float roll_deg;
    float pitch_deg;
    float baro_temp_c;
    float baro_pressure_pa;
    float baro_altitude_m;
    uint32_t ibus_rx_bytes;
    uint32_t ibus_frames_ok;
    uint32_t ibus_frames_bad;
    uint16_t ibus_ch[ibus::kNumChannels];
    uint16_t pwm_s1_us;  // actual (clamped/failsafe'd) value being driven, not raw channel
    uint16_t pwm_s4_us;
    // GPS (u-blox M10 on USART1, see gps.cpp). lat/lon/alt/speed/course are
    // the last decoded UBX NAV-PVT values, zeroed until the first fix.
    int32_t gps_lat_e7;  // degrees * 1e-7
    int32_t gps_lon_e7;
    float gps_alt_m;
    float gps_speed_mps;
    float gps_course_deg;
    uint32_t gps_rx_bytes;
    uint32_t gps_sentences_ok;
    uint32_t gps_sentences_bad;
    uint16_t gps_sats;
    uint16_t gps_fix;  // UBX fixType: 0 none, 2 2D, 3 3D, 4 GNSS+DR
    // QMC5883L magnetometer on the GPS module (I2C1, shared with the BMP280;
    // see qmc5883.cpp). mag_x/y/z are raw counts in the datasheet axis frame;
    // heading is atan2(y, x) of the calibrated field (g_mag_cal offsets and
    // scales), magnetic, no declination or tilt compensation. Heading sign and
    // module mounting orientation are bench-verified.
    int16_t mag_x;
    int16_t mag_y;
    int16_t mag_z;
    uint16_t mag_present;  // 1 = chip found at boot, 0 = absent/init failed
    float mag_heading_deg;
    // FC-wide true heading: mag_heading_deg + declination below 5 m/s GPS
    // ground speed, otherwise GPS course over ground. Selected and wrapped to
    // [0, 360) in main.cpp. Note it sits *between* mag_heading_deg and
    // mag_reads_ok -- host-side index math must account for that.
    float heading_deg;
    uint32_t mag_reads_ok;
    uint32_t mag_errors;
    // Climb is differentiated baro altitude (one-pole low-passed, + = up),
    // retained for display only. Ground speed is UBX gSpeed and is Cruise's
    // sole speed feedback. Neither is airspeed: there is no wind estimate.
    float baro_climb_mps;
    float ground_speed_mps;
    // Final angle requests used by the attitude loop, after stick shaping,
    // trim, PATH override and clamps. Both are zero in direct mode; consumers
    // can use CH6 to distinguish that from a legitimate level request.
    float pitch_target_deg;
    float roll_target_deg;
    // Throttle pulse actually driven to the ESC on PWM_S2 (after Cruise,
    // RX-stale cut and clamp; 1000 = off). Padded to keep the struct a whole
    // number of words with no implicit tail padding.
    uint16_t pwm_s2_us;
    uint16_t reserved0;
    // Calibrated body-Z yaw rate, positive for nose-right rotation.
    float yaw_rate_dps;
    // Filtered Euler rates used by SAM's rate attenuation (same sign as roll/pitch).
    float roll_rate_dps;
    float pitch_rate_dps;
};

// Layout is hand-mirrored in tools/pilot3_attitude_monitor.py's struct
// format string -- this catches an accidental alignment/padding change on
// the C++ side (won't catch a Python-side mismatch, but that's the half
// this file can enforce).
static_assert(sizeof(Telemetry) == 4 + 4 * 5 + 4 * 3 + 2 * ibus::kNumChannels + 2 * 2
                                   + 4 * 5 + 4 * 3 + 2 * 2
                                   + 2 * 4 + 4 * 2 + 4 * 2
                                   + 4 * 4 + 2 * 2 + 4 * 3,
              "Telemetry layout changed -- update pilot3_attitude_monitor.py's struct format too");

// Fixed SRAM address: must match kTelemetryAddr in
// tools/pilot3_attitude_monitor.py and the .telemetry placement in
// linker/gd32f303cc.ld.
constexpr uint32_t kTelemetryAddr = 0x20000000;

extern volatile Telemetry g_telemetry;
