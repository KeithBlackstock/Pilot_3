// PATH mode: waypoint steering and altitude hold (header-only, no I/O).
//
// Proportional-plus-damping heading steering:
// bank_deg = k_path_p * heading_error_deg - k_path_d * heading_rate_dps. The
// result is a roll *angle* request (clamped to attitude_level's max_roll_deg
// by roll_angle(); there is no separate PATH bank limit) that replaces the CH1
// stick request ahead of attitude_level::roll_angle().
//
// A fresh engagement captures h_target from the caller's filtered barometric
// altitude. Altitude error commands climb rate, limited independently in each
// direction, then gamma = asin(climb_cmd / ground_speed), with ground speed
// floored at 8 m/s. The caller adds gamma to bank-compensated level pitch trim
// without a final pitch-angle clamp. TIP preserves the target; a fresh engage
// recaptures it. Throttle stays with the pilot or Cruise.
//
// Waypoints live in RAM (g_path_config), baked in at build time or pushed by
// the dashboard. With count == 0, or without live GPS/heading/RX/baro, PATH
// never engages and CH6-high is silently treated as plain stabilize.
//
// The caller supplies true heading, already wrapped to [0, 360) by main.cpp
// (PATH does not normalize it): QMC5883L magnetic heading + declination_deg
// below 5 m/s ground speed, and GPS course over ground at and above 5 m/s. The
// dashboard's compass calibration sets declination_deg as the magnetic-to-true
// heading offset. Heading sign and mounting orientation are bench-verified.
// The mag has no tilt compensation yet -- see telemetry.hpp. Heading is
// clockwise-positive from north, same as the bearing.
//
// Roll sign: roll is right-wing-down positive (main.cpp), so a positive bank
// request = right turn = heading increasing.
//
// Pilot abort: roll (CH1) or pitch (CH2) past abort_deadband_us latches PATH
// off and hands both axes back to the sticks -- the natural "pull it back"
// reflex when the plane departs or tracks wrong. The latch holds while CH6
// stays high (PATH behaves as plain stabilize, so an availability glitch
// cannot silently re-arm it); the caller clears it when CH6 leaves the high
// position, and the next rise restarts the route at waypoint 1 as usual.
//
// TIP (temporary interrupt of path): if the bank angle itself exceeds
// tip_bank_deg while engaged -- a gust, wake, or a botched turn -- PATH
// suspends and the caller's plain-stabilize path levels the wings. Unlike
// the pilot abort this is not sticky: once the roll is back under the
// threshold PATH re-engages on the same leg and carries on the route (st.leg
// is preserved -- a fresh engage edge, which restarts at waypoint 1, only
// happens from a non-TIP disengagement).
#pragma once
#include <cmath>
#include <cstdint>

namespace path_mode {

constexpr int kMaxWaypoints = 16;

struct Waypoint {
    int32_t lat_e7;
    int32_t lon_e7;
};

struct Config {
    uint32_t count;          // waypoints loaded (0 = PATH disabled)
    float k_path_p;          // bank deg per deg of heading error
    float capture_radius_m;  // waypoint reached inside this distance
    float declination_deg;   // magnetic -> true, + = east
    Waypoint wp[kMaxWaypoints];
    // Appended last: the dashboard reaches declination_deg by byte offset.
    float abort_deadband_us; // either pilot stick past this aborts to stabilize
    float tip_bank_deg;      // |roll| past this suspends PATH until level again
    float k_h;               // altitude error -> climb command, 1/s
    float climb_max_mps;     // positive climb-command limit
    float descent_max_mps;   // positive descent-command magnitude
    float k_path_d;          // bank deg per deg/s of heading rate
};

constexpr float kMaxCaptureM = 500.0f;
constexpr float kMaxTipBankDeg = 90.0f;  // clamp on the TIP threshold
constexpr float kMaxAltitudeGain = 2.0f;
constexpr float kMaxVerticalSpeedMps = 8.0f;  // <= speed floor keeps asin() finite
constexpr float kMinGroundSpeedMps = 8.0f;
constexpr float kMetersPerDegLat = 111320.0f;
constexpr float kRadToDeg = 57.29578f;
constexpr float kDegToRad = 0.01745329f;

inline float clampf(float v, float lo, float hi) {
    if (!(v >= lo)) return lo;  // also catches NaN
    if (v > hi) return hi;
    return v;
}

// Wrap an angle difference to [-180, 180].
inline float wrap180(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

// Flat-earth bearing (deg clockwise from north, [0, 360)) and distance (m)
// from (lat1, lon1) to (lat2, lon2), 1e-7 degree units. Fine at route scale.
inline void bearing_distance(int32_t lat1_e7, int32_t lon1_e7, int32_t lat2_e7, int32_t lon2_e7,
                             float& bearing_deg, float& dist_m) {
    float d_n = static_cast<float>(lat2_e7 - lat1_e7) * 1e-7f;
    float mid_lat = (static_cast<float>(lat1_e7) + static_cast<float>(lat2_e7)) * 0.5e-7f;
    float d_e = static_cast<float>(lon2_e7 - lon1_e7) * 1e-7f * std::cos(mid_lat * kDegToRad);
    float b = std::atan2(d_e, d_n) * kRadToDeg;
    if (b < 0.0f) b += 360.0f;
    bearing_deg = b;
    dist_m = std::sqrt(d_n * d_n + d_e * d_e) * kMetersPerDegLat;
}

struct State {
    bool engaged = false;
    bool aborted = false;  // pilot moved either stick; latched until CH6 leaves high
    bool tip = false;      // suspended on excessive bank; resumes (same leg) when level
    uint32_t leg = 0;      // index of the waypoint being flown; == count when finished
    float target_altitude_m = 0.0f;  // captured on fresh engage, retained across TIP
};

struct Output {
    float bank_deg;   // roll angle request, right wing down positive
    float gamma_deg;  // altitude-controller flight-path angle, positive = climb
    bool finished;    // route complete: hold wings level and target altitude
};

// Can PATH run right now? Needs waypoints, a 3D fix, live heading/RX and baro.
// heading_ok must include mag freshness only when the caller selected mag.
inline bool available(const Config& c, bool gps_3d, bool heading_ok, bool rx_ok, bool baro_ok) {
    return c.count > 0 && gps_3d && heading_ok && rx_ok && baro_ok;
}

// Call every loop tick. `want` = switch high AND available(). A rising edge
// restarts at waypoint 1 and captures h_target from altitude_m; TIP resumes
// keep the original target. The stick offsets and roll are used for abort/TIP.
// Returns both the bank request and the altitude controller's flight-path angle.
inline Output step(State& st, const Config& c, bool want, int32_t lat_e7, int32_t lon_e7,
                   float heading_deg, float heading_rate_dps, float pilot_roll_us, float pilot_pitch_us,
                   float roll_deg, float altitude_m, float ground_speed_mps) {
    if (!want) {
        st.engaged = false;
        st.tip = false;
        return {0.0f, 0.0f, false};
    }
    uint32_t count = c.count > static_cast<uint32_t>(kMaxWaypoints)
                         ? static_cast<uint32_t>(kMaxWaypoints) : c.count;
    if (!st.engaged && !st.tip) {
        // Fresh engage (not a TIP resume): restart the route and altitude hold.
        st.engaged = true;
        st.leg = 0;
        st.target_altitude_m = altitude_m;
    }
    // The abort is checked before steering so the pilot's input wins on the
    // very tick it appears; disengaging here makes the caller run the plain
    // stabilize path, which already has both stick requests in hand.
    float abort_deadband = clampf(c.abort_deadband_us, 0.0f, 500.0f);
    if (st.aborted || std::fabs(pilot_roll_us) > abort_deadband ||
        std::fabs(pilot_pitch_us) > abort_deadband) {
        st.engaged = false;
        st.aborted = true;
        st.tip = false;
        return {0.0f, 0.0f, false};
    }
    // TIP (see the header comment): over-banked while steering -> suspend to
    // plain stabilize until the wings are back under the threshold, then
    // resume on the same leg. 0 disables the check.
    float tip_deg = clampf(c.tip_bank_deg, 0.0f, kMaxTipBankDeg);
    if (tip_deg > 0.0f) {
        if (st.engaged && std::fabs(roll_deg) > tip_deg) {
            st.engaged = false;
            st.tip = true;
            return {0.0f, 0.0f, false};
        }
        if (st.tip) {
            if (std::fabs(roll_deg) > tip_deg) return {0.0f, 0.0f, false};  // still hot
            st.tip = false;
            st.engaged = true;  // resume; st.leg and target altitude untouched
        }
    }

    // Altitude error -> climb command -> flight-path angle. Ground speed is
    // floored and vertical speed is capped at that same value, keeping the
    // asin() argument within [-1, 1] (only +/-1/8 with the defaults).
    float k_h = clampf(c.k_h, 0.0f, kMaxAltitudeGain);
    float climb_max = clampf(c.climb_max_mps, 0.0f, kMaxVerticalSpeedMps);
    float descent_max = clampf(c.descent_max_mps, 0.0f, kMaxVerticalSpeedMps);
    float climb_cmd = clampf(k_h * (st.target_altitude_m - altitude_m), -descent_max, climb_max);
    float speed = ground_speed_mps;
    if (!(speed >= kMinGroundSpeedMps)) speed = kMinGroundSpeedMps;  // also catches NaN
    float gamma_deg = std::asin(climb_cmd / speed) * kRadToDeg;

    float capture = clampf(c.capture_radius_m, 1.0f, kMaxCaptureM);
    float bearing = 0.0f, dist = 0.0f;
    while (st.leg < count) {
        const Waypoint& w = c.wp[st.leg];
        bearing_distance(lat_e7, lon_e7, w.lat_e7, w.lon_e7, bearing, dist);
        if (dist > capture) break;
        st.leg++;  // reached: advance (may chain if waypoints sit inside the radius)
    }
    if (st.leg >= count) return {0.0f, gamma_deg, true};  // wings level, hold altitude

    // Both inputs are in [0, 360); wrapping the *difference* picks the short
    // way round (bearing 350, heading 10 -> -20, not +340). This is turn
    // direction, not heading normalization -- that happens in main.cpp.
    float err = wrap180(bearing - heading_deg);
    float k_p = clampf(c.k_path_p, 0.0f, 5.0f);
    float k_d = clampf(c.k_path_d, 0.0f, 2.0f);
    return {k_p * err - k_d * heading_rate_dps, gamma_deg, false};  // roll_angle() applies max_roll_deg
}

}  // namespace path_mode
