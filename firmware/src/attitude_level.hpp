// Angle-command loop for pitch and roll: linear P on the angle error, attenuated
// by the corresponding Euler rotation speed, plus attitude-shaped stick
// feedforward. Stateless (no integrator, no filter state). The P term uses the
// complementary-filter angle (gyro-led short term, so brief linear accelerations
// from launch/throttle/vibration are mostly rejected). D divides P by
// 1 + kd * |rate|, reducing corrective authority as rotation speed rises without
// adding a rate-driven surface command. FF provides immediate stick response.
// The combined output has one authority clamp, with no rate limits or cascaded loops.
//
// The pilot's sticks are angle requests: full CH2 deflection (the pitch stick,
// differential slot) asks for +-max_pitch_deg, full CH1 (common slot) for
// +-max_roll_deg, centered sticks ask for level. Both stabilize and direct use
// the same deadband and normalized soft-center stick expo; direct then bypasses
// the attitude loop. FF adds ff * normalized_stick * 500 us on each axis.
// Pitch and same-direction roll FF scale by clamp(1 - |angle| / max_angle, 0, 1);
// opposite-direction roll FF stays untapered to preserve rollout authority.
// PATH's angle requests get the same FF, from the stick position that would have
// made the same request (see feedforward). All gains are dashboard-tunable.
//
// V-tail: pitch is the differential S1/S4 term (ch2), roll is the common term
// (ch1) -- see the mix comment in main.cpp (3CH: yaw induces roll).
//
// Signs are bench-verified on the airframe (roll is right-wing-down positive
// after the axis fix in main.cpp): a surface offset u moves the angle in the direction of
// `sign * u`, so the request for a stick offset s is `sign * s_norm * max`
// and the attenuated-P output is -sign * kp * (angle - request) /
// (1 + kd * |rate|). FF is
// then added with the applicable taper, without another sign multiplication.
// A stick pushed the way it would push the surface asks for the angle that
// surface would produce. The gyro rate shares the angle's sign convention
// (the complementary filter integrates it into the angle).
//
// Tunables live in g_attitude_config (RAM, defined in main.cpp) so the
// dashboard can change them live over SWD; they are re-read every loop tick
// and sanitized here, so a bad write can't command more than max_output_us.
// kDefaults is what the firmware boots with -- the dashboard's "save as
// defaults" rewrites that one line.
#pragma once

namespace attitude_level {

// Field order is mirrored in tools/pilot3_fc_control.py -- keep in sync.
struct Config {
    float pitch_kp;       // us of surface per degree of angle error
    float roll_kp;
    float pitch_kd;       // inverse Euler-rate units; P divisor is 1 + kd * |rate|
    float roll_kd;
    float pitch_ff;       // normalized-stick fraction at level, before FF taper
    float roll_ff;
    float pitch_sign;     // only the sign matters (<0 inverts)
    float roll_sign;
    float max_pitch_deg;  // angle requested at full pitch stick (ch2)
    float max_roll_deg;   // angle requested at full roll stick (ch1)
    float deadband_us;    // stick offset (us) around center that requests level
    float max_output_us;  // authority limit on the combined attenuated-P + FF output
    float trim_pitch_deg; // pitch angle held with centered sticks (+ = nose up)
    float trim_pitch_us;  // pitch subtrim added after the loop, all modes (+ = nose up)
    float s1_up_pwm_us;   // dashboard deflection calibration; all six values 0 = uncalibrated
    float s1_up_deg;      // signed physical angle, up positive / down negative
    float s1_neutral_pwm_us;
    float s1_neutral_deg;
    float s1_down_pwm_us;
    float s1_down_deg;
    float s4_up_pwm_us;
    float s4_up_deg;
    float s4_neutral_pwm_us;
    float s4_neutral_deg;
    float s4_down_pwm_us;
    float s4_down_deg;
};

constexpr Config kDefaults = {3.0f, 1.5f, 0.01f, 0.01f, 0.3f, 0.2f, -1.0f, 1.0f, 20.0f, 35.0f, 30.0f, 250.0f, 6.0f, 125.0f, 1160.0f, 20.0f, 1350.0f, 15.0f, 1540.0f, 0.0f, 1840.0f, 20.0f, 1650.0f, 15.0f, 1460.0f, 0.0f};  // DEFAULTS-LINE

// Cutoff of the one-pole low-pass on the gyro rate fed to P attenuation (see
// RateLpf). Deliberately not a live tunable: a mild fixed value (~4 ms of lag)
// that just keeps vibration out of the servos. 0 disables it. Must stay below
// the 100 Hz Nyquist of the 200 Hz loop.
constexpr float kRateLpfHz = 40.0f;

// Width (deg) of the soft center on stick expo. Fixed, not a live tunable;
// 0 would restore linear stick travel after the deadband.
constexpr float kStickSoftCenterDeg = 5.0f;

constexpr float kMaxKp = 20.0f;
constexpr float kMaxKd = 0.1f;
constexpr float kMaxFf = 1.0f;
constexpr float kMaxAngleDeg = 60.0f;
constexpr float kMaxDeadbandUs = 200.0f;
constexpr float kStickFullUs = 500.0f;  // full stick deflection from center
constexpr float kMaxOutputLimitUs = 500.0f;
constexpr float kMaxTrimUs = 200.0f;
constexpr float kMaxCalPwmUs = 2100.0f;
constexpr float kMaxCalAngleDeg = 90.0f;

}  // namespace attitude_level

extern volatile attitude_level::Config g_attitude_config;

namespace attitude_level {

inline float clamp_range(float v, float lo, float hi) {
    if (!(v >= lo)) return lo;  // also catches NaN
    if (v > hi) return hi;
    return v;
}

// Plain, sanitized copy of the live config, taken once per loop tick.
inline Config snapshot() {
    Config c;
    c.pitch_kp      = clamp_range(g_attitude_config.pitch_kp, 0.0f, kMaxKp);
    c.roll_kp       = clamp_range(g_attitude_config.roll_kp, 0.0f, kMaxKp);
    c.pitch_kd      = clamp_range(g_attitude_config.pitch_kd, 0.0f, kMaxKd);
    c.roll_kd       = clamp_range(g_attitude_config.roll_kd, 0.0f, kMaxKd);
    c.pitch_ff      = clamp_range(g_attitude_config.pitch_ff, 0.0f, kMaxFf);
    c.roll_ff       = clamp_range(g_attitude_config.roll_ff, 0.0f, kMaxFf);
    c.pitch_sign    = g_attitude_config.pitch_sign < 0.0f ? -1.0f : 1.0f;
    c.roll_sign     = g_attitude_config.roll_sign < 0.0f ? -1.0f : 1.0f;
    c.max_pitch_deg = clamp_range(g_attitude_config.max_pitch_deg, 0.0f, kMaxAngleDeg);
    c.max_roll_deg  = clamp_range(g_attitude_config.max_roll_deg, 0.0f, kMaxAngleDeg);
    c.deadband_us   = clamp_range(g_attitude_config.deadband_us, 0.0f, kMaxDeadbandUs);
    c.max_output_us = clamp_range(g_attitude_config.max_output_us, 0.0f, kMaxOutputLimitUs);
    c.trim_pitch_deg = clamp_range(g_attitude_config.trim_pitch_deg, -kMaxAngleDeg, kMaxAngleDeg);
    c.trim_pitch_us  = clamp_range(g_attitude_config.trim_pitch_us, -kMaxTrimUs, kMaxTrimUs);
    c.s1_up_pwm_us = clamp_range(g_attitude_config.s1_up_pwm_us, 0.0f, kMaxCalPwmUs);
    c.s1_up_deg = clamp_range(g_attitude_config.s1_up_deg, -kMaxCalAngleDeg, kMaxCalAngleDeg);
    c.s1_neutral_pwm_us = clamp_range(g_attitude_config.s1_neutral_pwm_us, 0.0f, kMaxCalPwmUs);
    c.s1_neutral_deg = clamp_range(g_attitude_config.s1_neutral_deg, -kMaxCalAngleDeg, kMaxCalAngleDeg);
    c.s1_down_pwm_us = clamp_range(g_attitude_config.s1_down_pwm_us, 0.0f, kMaxCalPwmUs);
    c.s1_down_deg = clamp_range(g_attitude_config.s1_down_deg, -kMaxCalAngleDeg, kMaxCalAngleDeg);
    c.s4_up_pwm_us = clamp_range(g_attitude_config.s4_up_pwm_us, 0.0f, kMaxCalPwmUs);
    c.s4_up_deg = clamp_range(g_attitude_config.s4_up_deg, -kMaxCalAngleDeg, kMaxCalAngleDeg);
    c.s4_neutral_pwm_us = clamp_range(g_attitude_config.s4_neutral_pwm_us, 0.0f, kMaxCalPwmUs);
    c.s4_neutral_deg = clamp_range(g_attitude_config.s4_neutral_deg, -kMaxCalAngleDeg, kMaxCalAngleDeg);
    c.s4_down_pwm_us = clamp_range(g_attitude_config.s4_down_pwm_us, 0.0f, kMaxCalPwmUs);
    c.s4_down_deg = clamp_range(g_attitude_config.s4_down_deg, -kMaxCalAngleDeg, kMaxCalAngleDeg);
    return c;
}

// One-pole low-pass for the gyro rate used by P attenuation (the angle estimate
// keeps the raw gyro). Discretised with the measured dt so loop overruns
// don't shift the cutoff. cutoff_hz <= 0 passes the input straight through and
// tracks it, so enabling the filter live doesn't start from a stale state.
// The first call seeds from the input to avoid a startup transient.
struct RateLpf {
    float y = 0.0f;
    bool seeded = false;

    float update(float x, float cutoff_hz, float dt_s) {
        if (!seeded || !(cutoff_hz > 0.0f) || !(dt_s > 0.0f)) {
            y = x;
            seeded = true;
            return y;
        }
        constexpr float kTwoPi = 6.283185307179586f;
        float rc = 1.0f / (kTwoPi * cutoff_hz);
        float a = dt_s / (rc + dt_s);
        y += a * (x - y);
        return y;
    }
};

// Stick offset -> [-1, 1], zero inside the deadband and ramping from there
// (no jump at the deadband edge). The remaining travel gets a soft-center
// shape, normalized to preserve full stick. reference_angle_deg converts the
// degree-based soft-center width into a fraction of full stick; callers use the
// default axis limit so live angle-limit tuning does not change stick feel.
inline float stick_norm(const Config& c, float stick_offset_us, float reference_angle_deg) {
    float mag = stick_offset_us < 0.0f ? -stick_offset_us : stick_offset_us;
    if (mag <= c.deadband_us) return 0.0f;
    float n = (mag - c.deadband_us) / (kStickFullUs - c.deadband_us);
    if (n > 1.0f) n = 1.0f;
    float soft = kStickSoftCenterDeg / reference_angle_deg;
    n = (1.0f + soft) * n * n / (n + soft);
    return stick_offset_us < 0.0f ? -n : n;
}

// Linear P attenuated by rotation speed. At |rate_dps| == 1 / kd the P output
// is halved; kd == 0 disables attenuation. Using rate magnitude makes the
// caution response independent of rotation direction.
inline float attenuated_p(float kp, float err_deg, float kd, float rate_dps) {
    float rate_mag = rate_dps < 0.0f ? -rate_dps : rate_dps;
    return kp * err_deg / (1.0f + kd * rate_mag);
}

// Feedforward in us for a normalized stick, real (track) or equivalent (PATH's
// angle requests). No sign multiplication: the stick is already in surface
// direction. Same-direction commands taper on absolute measured attitude: full
// at level, zero at the configured maximum and beyond. With full_unwind, FF
// stays untapered when the stick opposes the angle.
inline float feedforward(float stick, float angle_deg, float max_angle_deg, float ff, bool full_unwind) {
    float angle_mag = angle_deg < 0.0f ? -angle_deg : angle_deg;
    float taper = max_angle_deg > 0.0f ? 1.0f - angle_mag / max_angle_deg : 0.0f;
    taper = clamp_range(taper, 0.0f, 1.0f);
    if (full_unwind && stick * angle_deg < 0.0f) taper = 1.0f;
    return ff * stick * kStickFullUs * taper;
}

// The stick position that would request offset_deg from trim.
inline float equivalent_stick(float offset_deg, float max_angle_deg, float sign) {
    return max_angle_deg > 0.0f ? clamp_range(sign * offset_deg / max_angle_deg, -1.0f, 1.0f) : 0.0f;
}

inline float track(const Config& c, float stick_offset_us, float angle_deg, float rate_dps,
                   float max_angle_deg, float sign, float kp, float kd, float ff, float trim_deg,
                   float stick_reference_angle_deg, float* target_deg = nullptr,
                   bool full_unwind_ff = false) {
    float stick = stick_norm(c, stick_offset_us, stick_reference_angle_deg);
    // Trim is a real angle (not scaled by sign) added to the stick's request.
    float request_deg = sign * stick * max_angle_deg + trim_deg;
    if (target_deg) *target_deg = request_deg;
    float out = -sign * attenuated_p(kp, angle_deg - request_deg, kd, rate_dps)
              + feedforward(stick, angle_deg, max_angle_deg, ff, full_unwind_ff);
    if (out > c.max_output_us) return c.max_output_us;
    if (out < -c.max_output_us) return -c.max_output_us;
    return out;
}

// Roll loop driven by an angle request (deg, filter frame: right wing down
// positive) instead of a stick offset -- used by PATH. Same attenuated-P law, FF
// and output limit as track(), with FF on the equivalent stick; the request is
// clamped to max_roll_deg.
inline float roll_angle(const Config& c, float request_deg, float roll_deg, float roll_rate_dps,
                        float* target_deg = nullptr) {
    request_deg = clamp_range(request_deg, -c.max_roll_deg, c.max_roll_deg);
    if (target_deg) *target_deg = request_deg;
    float out = -c.roll_sign * attenuated_p(c.roll_kp, roll_deg - request_deg,
                                            c.roll_kd, roll_rate_dps)
              + feedforward(equivalent_stick(request_deg, c.max_roll_deg, c.roll_sign),
                            roll_deg, c.max_roll_deg, c.roll_ff, true);
    if (out > c.max_output_us) return c.max_output_us;
    if (out < -c.max_output_us) return -c.max_output_us;
    return out;
}

// Pitch loop driven directly by an angle request -- used by PATH's altitude
// controller. Deliberately no request-angle clamp: PATH's bank-compensated
// level trim plus flight-path angle is the request. FF acts on the request's
// offset from trim_pitch_deg, so c must carry the plain (uncompensated) trim.
// Only the normal servo-output authority limit applies.
inline float pitch_angle(const Config& c, float request_deg, float pitch_deg, float pitch_rate_dps,
                         float* target_deg = nullptr) {
    if (target_deg) *target_deg = request_deg;
    float out = -c.pitch_sign * attenuated_p(c.pitch_kp, pitch_deg - request_deg,
                                             c.pitch_kd, pitch_rate_dps)
              + feedforward(equivalent_stick(request_deg - c.trim_pitch_deg, c.max_pitch_deg, c.pitch_sign),
                            pitch_deg, c.max_pitch_deg, c.pitch_ff, false);
    if (out > c.max_output_us) return c.max_output_us;
    if (out < -c.max_output_us) return -c.max_output_us;
    return out;
}

inline float pitch(const Config& c, float stick_offset_us, float pitch_deg, float pitch_rate_dps,
                   float* target_deg = nullptr) {
    return track(c, stick_offset_us, pitch_deg, pitch_rate_dps,
                 c.max_pitch_deg, c.pitch_sign, c.pitch_kp, c.pitch_kd, c.pitch_ff,
                 c.trim_pitch_deg, kDefaults.max_pitch_deg, target_deg);
}
inline float roll(const Config& c, float stick_offset_us, float roll_deg, float roll_rate_dps,
                  float* target_deg = nullptr) {
    return track(c, stick_offset_us, roll_deg, roll_rate_dps,
                 c.max_roll_deg, c.roll_sign, c.roll_kp, c.roll_kd, c.roll_ff, 0.0f,
                 kDefaults.max_roll_deg, target_deg, true);
}

}  // namespace attitude_level
