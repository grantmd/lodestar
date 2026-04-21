#pragma once

#include <cstdint>

namespace lodestar::fusion {

struct Vec3 {
    float x, y, z;
};

struct Quaternion {
    float w, x, y, z;   // w is scalar; (x, y, z) is vector part
};

struct AttitudeEstimate {
    Quaternion q;
    // Tait-Bryan angles, ZYX (yaw then pitch then roll), in degrees.
    float roll_deg;     // rotation about body x (banking)
    float pitch_deg;    // rotation about body y (nose up/down)
    float yaw_deg;      // rotation about body z (heading; ~magnetic north when mag is calibrated)
    uint64_t timestamp_us;
};

// Hard-iron + soft-iron correction for the magnetometer.
// Defaults to identity; plug in real calibration later.
struct MagCal {
    Vec3 hard_iron{0.0f, 0.0f, 0.0f};
    // Row-major 3x3; applied AFTER subtracting hard_iron.
    float soft_iron[9] = {
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f,
    };
};

// Apply a MagCal to raw magnetometer readings. Public for host tests.
Vec3 applyMagCal(const MagCal& cal, const Vec3& raw);

// Madgwick MARG filter. Pure C++; no ESP-IDF or Arduino dependencies so the
// math is unit-testable on the host.
//
// Convention:
//   - Gyro input in rad/s (caller converts from deg/s if needed)
//   - Accel / mag input in any consistent units (both are normalized inside
//     the filter so only direction matters)
//   - Quaternion maps body -> world. Identity quaternion = board flat,
//     x-axis pointing along mag-north projection.
class MadgwickFilter {
public:
    // beta controls how much the accel+mag measurement pulls the quaternion
    // toward "truth" each step. 0.1 is the classic default at 50-100 Hz.
    explicit MadgwickFilter(float beta = 0.1f);

    void reset();
    void setBeta(float beta) { beta_ = beta; }
    float beta() const { return beta_; }

    // Full MARG update. If mag is all-zero (e.g. mag not ready), falls back
    // to the accel+gyro-only update so yaw drifts but roll/pitch stay good.
    // dt in seconds.
    void update(const Vec3& gyro_rad_s,
                const Vec3& accel,
                const Vec3& mag,
                float dt);

    // Accel+gyro-only update (no yaw reference).
    void updateIMU(const Vec3& gyro_rad_s, const Vec3& accel, float dt);

    Quaternion quaternion() const { return q_; }

    // Fills an AttitudeEstimate with the current quaternion and derived Euler
    // angles. Caller sets timestamp_us.
    AttitudeEstimate estimate() const;

private:
    Quaternion q_{1.0f, 0.0f, 0.0f, 0.0f};
    float beta_;
};

// Exposed for host tests.
AttitudeEstimate quaternionToEuler(const Quaternion& q);

}  // namespace lodestar::fusion
