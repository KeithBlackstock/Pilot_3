// Six-axis DCM complementary filter: coupled gyro propagation with
// accelerometer gravity-vector tilt correction. Yaw is relative and gyro-only.
// Written from scratch -- no borrowed AHRS code.
//
// Axis convention (verify against the physical board before trusting signs):
// roll is rotation about the X axis (right-wing-down positive), pitch is
// rotation about the Y axis (nose-up positive), using the ICM-42688-P's own
// accel/gyro axis labels as mounted on this board.
#pragma once
#include <cmath>

class ComplementaryFilter {
public:
    void update(float ax_g, float ay_g, float az_g,
                float gx_dps, float gy_dps, float gz_dps, float dt_s) {
        constexpr float kRadToDeg = 57.29577951308232f;
        constexpr float kDegToRad = 0.017453292519943295f;
        float p = gx_dps * kDegToRad;
        float q = gy_dps * kDegToRad;
        float r = gz_dps * kDegToRad;

        // Cancel a coordinated turn's centripetal acceleration from the gravity
        // reference: +v*r/g on body Y, -v*q/g on body Z. The Z term uses only
        // the part of q that comes from rotation about the vertical (turn rate
        // times the down vector's body-Y component), because raw q would also
        // treat ordinary pitching as a turn.
        float turn_rate = dot({p, q, r}, dcm_[2]);
        float turn_y_g = kNotionalSpeedMps * r / kGravityMps2;
        float turn_z_g = kNotionalSpeedMps * turn_rate * dcm_[2].y / kGravityMps2;
        Vec3 corrected = {ax_g, ay_g + turn_y_g, az_g - turn_z_g};
        accel_roll_deg_  = std::atan2(corrected.y, corrected.z) * kRadToDeg;
        accel_pitch_deg_ = std::atan2(-corrected.x,
                                      std::sqrt(corrected.y * corrected.y + corrected.z * corrected.z)) * kRadToDeg;

        // The third DCM row is navigation-down expressed in the body frame.
        // Move it toward the compensated gravity vector with a body-frame rotation;
        // this corrects tilt without making an unobservable yaw correction.
        float mag_g = std::sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
        float w = 1.0f - std::fabs(mag_g - 1.0f) / kAccelBandG;
        if (w > 0.0f) {  // also rejects NaN and a zero accel vector
            Vec3 error = cross(normalized(corrected), dcm_[2]);
            float gain = kTiltGainPerS * w;
            p += gain * error.x;
            q += gain * error.y;
            r += gain * error.z;
        }

        // R_dot = R * skew(omega) for body-to-navigation DCM rows.
        dcm_[0] = integrated_row(dcm_[0], p, q, r, dt_s);
        dcm_[1] = integrated_row(dcm_[1], p, q, r, dt_s);
        dcm_[2] = integrated_row(dcm_[2], p, q, r, dt_s);
        orthonormalize();

        roll_deg_  = std::atan2(dcm_[2].y, dcm_[2].z) * kRadToDeg;
        pitch_deg_ = std::atan2(-dcm_[2].x,
                               std::sqrt(dcm_[2].y * dcm_[2].y + dcm_[2].z * dcm_[2].z)) * kRadToDeg;
    }

    float roll_deg() const { return roll_deg_; }
    float pitch_deg() const { return pitch_deg_; }

    // Accel-derived angles from the most recent update() (no gyro integration);
    // both include coordinated-turn compensation.
    float accel_roll_deg() const { return accel_roll_deg_; }
    float accel_pitch_deg() const { return accel_pitch_deg_; }

private:
    struct Vec3 {
        float x, y, z;
    };

    static Vec3 cross(Vec3 a, Vec3 b) {
        return {a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x};
    }

    static float dot(Vec3 a, Vec3 b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    static Vec3 subtract_scaled(Vec3 a, Vec3 b, float scale) {
        return {a.x - scale * b.x, a.y - scale * b.y, a.z - scale * b.z};
    }

    static Vec3 normalized(Vec3 v) {
        float scale = 1.0f / std::sqrt(dot(v, v));
        return {v.x * scale, v.y * scale, v.z * scale};
    }

    static Vec3 integrated_row(Vec3 row, float p, float q, float r, float dt_s) {
        return {row.x + dt_s * (r * row.y - q * row.z),
                row.y + dt_s * (p * row.z - r * row.x),
                row.z + dt_s * (q * row.x - p * row.y)};
    }

    void orthonormalize() {
        // Symmetric row correction avoids favoring either input row, then the
        // third row is rebuilt from their cross product.
        Vec3 row0 = dcm_[0], row1 = dcm_[1];
        float error = dot(row0, row1);
        row0 = subtract_scaled(row0, row1, 0.5f * error);
        row1 = subtract_scaled(row1, dcm_[0], 0.5f * error);
        dcm_[0] = normalized(row0);
        dcm_[1] = normalized(row1);
        dcm_[2] = normalized(cross(dcm_[0], dcm_[1]));
    }

    static constexpr float kNotionalSpeedMps = 10.0f;
    static constexpr float kGravityMps2 = 9.80665f;
    static constexpr float kTiltGainPerS = 2.0f;  // fully trusted tilt correction tau ~= 0.5 s
    static constexpr float kAccelBandG = 0.25f;   // | |a| - 1 g | at which tilt correction reaches 0
    Vec3 dcm_[3] = {{1.0f, 0.0f, 0.0f},
                    {0.0f, 1.0f, 0.0f},
                    {0.0f, 0.0f, 1.0f}};
    float roll_deg_  = 0.0f;
    float pitch_deg_ = 0.0f;
    float accel_roll_deg_  = 0.0f;
    float accel_pitch_deg_ = 0.0f;
};
