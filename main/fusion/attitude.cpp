// Madgwick MARG filter.
// Algorithm by Sebastian Madgwick, 2010; reference C code released under MIT.
// https://x-io.co.uk/open-source-imu-and-ahrs-algorithms/
//
// This is a C++ port of the original with the repeated sub-expressions left
// inline (they are clearer named than grouped) and pulled into the
// lodestar::fusion namespace. No behavioural changes.

#include "fusion/attitude.hpp"

#include <cmath>

namespace lodestar::fusion {

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kRadToDeg = 180.0f / kPi;

inline float invSqrt(float x) {
    // sqrtf is vectorized on most modern RISC-V / ARM toolchains; using the
    // "fast inverse square root" trick from the original paper buys nothing
    // here and loses a few bits of precision.
    return 1.0f / std::sqrt(x);
}
}  // namespace

Vec3 applyMagCal(const MagCal& cal, const Vec3& raw) {
    const float dx = raw.x - cal.hard_iron.x;
    const float dy = raw.y - cal.hard_iron.y;
    const float dz = raw.z - cal.hard_iron.z;
    return Vec3{
        cal.soft_iron[0]*dx + cal.soft_iron[1]*dy + cal.soft_iron[2]*dz,
        cal.soft_iron[3]*dx + cal.soft_iron[4]*dy + cal.soft_iron[5]*dz,
        cal.soft_iron[6]*dx + cal.soft_iron[7]*dy + cal.soft_iron[8]*dz,
    };
}

AttitudeEstimate quaternionToEuler(const Quaternion& q) {
    AttitudeEstimate e{};
    e.q = q;

    // Roll (x-axis rotation)
    const float sinr_cosp = 2.0f * (q.w*q.x + q.y*q.z);
    const float cosr_cosp = 1.0f - 2.0f * (q.x*q.x + q.y*q.y);
    e.roll_deg = std::atan2(sinr_cosp, cosr_cosp) * kRadToDeg;

    // Pitch (y-axis rotation) — clamped for gimbal-lock safety
    float sinp = 2.0f * (q.w*q.y - q.z*q.x);
    if (sinp >  1.0f) sinp =  1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    e.pitch_deg = std::asin(sinp) * kRadToDeg;

    // Yaw (z-axis rotation)
    const float siny_cosp = 2.0f * (q.w*q.z + q.x*q.y);
    const float cosy_cosp = 1.0f - 2.0f * (q.y*q.y + q.z*q.z);
    e.yaw_deg = std::atan2(siny_cosp, cosy_cosp) * kRadToDeg;

    return e;
}

MadgwickFilter::MadgwickFilter(float beta) : beta_(beta) {}

void MadgwickFilter::reset() {
    q_ = Quaternion{1.0f, 0.0f, 0.0f, 0.0f};
}

AttitudeEstimate MadgwickFilter::estimate() const {
    return quaternionToEuler(q_);
}

void MadgwickFilter::updateIMU(const Vec3& g, const Vec3& a, float dt) {
    float q0 = q_.w, q1 = q_.x, q2 = q_.y, q3 = q_.z;

    // Rate of change of quaternion from gyroscope
    float qDot1 = 0.5f * (-q1*g.x - q2*g.y - q3*g.z);
    float qDot2 = 0.5f * ( q0*g.x + q2*g.z - q3*g.y);
    float qDot3 = 0.5f * ( q0*g.y - q1*g.z + q3*g.x);
    float qDot4 = 0.5f * ( q0*g.z + q1*g.y - q2*g.x);

    // Skip the accelerometer correction if the sensor returned all zeros
    // (a genuinely valid reading would have magnitude ~= 1g).
    if (!(a.x == 0.0f && a.y == 0.0f && a.z == 0.0f)) {
        const float recipNorm = invSqrt(a.x*a.x + a.y*a.y + a.z*a.z);
        const float ax = a.x * recipNorm;
        const float ay = a.y * recipNorm;
        const float az = a.z * recipNorm;

        const float _2q0 = 2.0f * q0;
        const float _2q1 = 2.0f * q1;
        const float _2q2 = 2.0f * q2;
        const float _2q3 = 2.0f * q3;
        const float _4q0 = 4.0f * q0;
        const float _4q1 = 4.0f * q1;
        const float _4q2 = 4.0f * q2;
        const float _8q1 = 8.0f * q1;
        const float _8q2 = 8.0f * q2;
        const float q0q0 = q0 * q0;
        const float q1q1 = q1 * q1;
        const float q2q2 = q2 * q2;
        const float q3q3 = q3 * q3;

        float s0 =  _4q0*q2q2 + _2q2*ax + _4q0*q1q1 - _2q1*ay;
        float s1 =  _4q1*q3q3 - _2q3*ax + 4.0f*q0q0*q1 - _2q0*ay
                   - _4q1 + _8q1*q1q1 + _8q1*q2q2 + _4q1*az;
        float s2 =  4.0f*q0q0*q2 + _2q0*ax + _4q2*q3q3 - _2q3*ay
                   - _4q2 + _8q2*q1q1 + _8q2*q2q2 + _4q2*az;
        float s3 =  4.0f*q1q1*q3 - _2q1*ax + 4.0f*q2q2*q3 - _2q2*ay;

        // Skip correction if the gradient is (near-)zero — already at the
        // optimum, and normalizing zero would produce NaN.
        const float sNormSq = s0*s0 + s1*s1 + s2*s2 + s3*s3;
        if (sNormSq > 0.0f) {
            const float sNorm = 1.0f / std::sqrt(sNormSq);
            s0 *= sNorm; s1 *= sNorm; s2 *= sNorm; s3 *= sNorm;
            qDot1 -= beta_ * s0;
            qDot2 -= beta_ * s1;
            qDot3 -= beta_ * s2;
            qDot4 -= beta_ * s3;
        }
    }

    q0 += qDot1 * dt;
    q1 += qDot2 * dt;
    q2 += qDot3 * dt;
    q3 += qDot4 * dt;

    const float qNorm = invSqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    q_.w = q0 * qNorm;
    q_.x = q1 * qNorm;
    q_.y = q2 * qNorm;
    q_.z = q3 * qNorm;
}

void MadgwickFilter::update(const Vec3& g, const Vec3& a, const Vec3& m, float dt) {
    // Mag entirely zero -> fall back to accel+gyro, which keeps roll/pitch
    // honest but lets yaw drift.
    if (m.x == 0.0f && m.y == 0.0f && m.z == 0.0f) {
        updateIMU(g, a, dt);
        return;
    }

    float q0 = q_.w, q1 = q_.x, q2 = q_.y, q3 = q_.z;

    // Rate of change of quaternion from gyroscope
    float qDot1 = 0.5f * (-q1*g.x - q2*g.y - q3*g.z);
    float qDot2 = 0.5f * ( q0*g.x + q2*g.z - q3*g.y);
    float qDot3 = 0.5f * ( q0*g.y - q1*g.z + q3*g.x);
    float qDot4 = 0.5f * ( q0*g.z + q1*g.y - q2*g.x);

    if (!(a.x == 0.0f && a.y == 0.0f && a.z == 0.0f)) {
        float recipNorm = invSqrt(a.x*a.x + a.y*a.y + a.z*a.z);
        const float ax = a.x * recipNorm;
        const float ay = a.y * recipNorm;
        const float az = a.z * recipNorm;

        recipNorm = invSqrt(m.x*m.x + m.y*m.y + m.z*m.z);
        const float mx = m.x * recipNorm;
        const float my = m.y * recipNorm;
        const float mz = m.z * recipNorm;

        const float _2q0mx = 2.0f * q0 * mx;
        const float _2q0my = 2.0f * q0 * my;
        const float _2q0mz = 2.0f * q0 * mz;
        const float _2q1mx = 2.0f * q1 * mx;
        const float _2q0 = 2.0f * q0;
        const float _2q1 = 2.0f * q1;
        const float _2q2 = 2.0f * q2;
        const float _2q3 = 2.0f * q3;
        const float _2q0q2 = 2.0f * q0 * q2;
        const float _2q2q3 = 2.0f * q2 * q3;
        const float q0q0 = q0*q0;
        const float q0q1 = q0*q1;
        const float q0q2 = q0*q2;
        const float q0q3 = q0*q3;
        const float q1q1 = q1*q1;
        const float q1q2 = q1*q2;
        const float q1q3 = q1*q3;
        const float q2q2 = q2*q2;
        const float q2q3 = q2*q3;
        const float q3q3 = q3*q3;

        // Reference direction of Earth's magnetic field
        const float hx = mx*q0q0 - _2q0my*q3 + _2q0mz*q2 + mx*q1q1
                       + _2q1*my*q2 + _2q1*mz*q3 - mx*q2q2 - mx*q3q3;
        const float hy = _2q0mx*q3 + my*q0q0 - _2q0mz*q1 + _2q1mx*q2
                       - my*q1q1 + my*q2q2 + _2q2*mz*q3 - my*q3q3;
        const float _2bx = std::sqrt(hx*hx + hy*hy);
        const float _2bz = -_2q0mx*q2 + _2q0my*q1 + mz*q0q0 + _2q1mx*q3
                         - mz*q1q1 + _2q2*my*q3 - mz*q2q2 + mz*q3q3;
        const float _4bx = 2.0f * _2bx;
        const float _4bz = 2.0f * _2bz;

        float s0 = -_2q2*(2.0f*q1q3 - _2q0q2 - ax)
                 +  _2q1*(2.0f*q0q1 + _2q2q3 - ay)
                 -  _2bz*q2*(_2bx*(0.5f - q2q2 - q3q3) + _2bz*(q1q3 - q0q2) - mx)
                 + (-_2bx*q3 + _2bz*q1)*(_2bx*(q1q2 - q0q3) + _2bz*(q0q1 + q2q3) - my)
                 +  _2bx*q2*(_2bx*(q0q2 + q1q3) + _2bz*(0.5f - q1q1 - q2q2) - mz);
        float s1 =  _2q3*(2.0f*q1q3 - _2q0q2 - ax)
                 +  _2q0*(2.0f*q0q1 + _2q2q3 - ay)
                 -  4.0f*q1*(1.0f - 2.0f*q1q1 - 2.0f*q2q2 - az)
                 +  _2bz*q3*(_2bx*(0.5f - q2q2 - q3q3) + _2bz*(q1q3 - q0q2) - mx)
                 + (_2bx*q2 + _2bz*q0)*(_2bx*(q1q2 - q0q3) + _2bz*(q0q1 + q2q3) - my)
                 + (_2bx*q3 - _4bz*q1)*(_2bx*(q0q2 + q1q3) + _2bz*(0.5f - q1q1 - q2q2) - mz);
        float s2 = -_2q0*(2.0f*q1q3 - _2q0q2 - ax)
                 +  _2q3*(2.0f*q0q1 + _2q2q3 - ay)
                 -  4.0f*q2*(1.0f - 2.0f*q1q1 - 2.0f*q2q2 - az)
                 + (-_4bx*q2 - _2bz*q0)*(_2bx*(0.5f - q2q2 - q3q3) + _2bz*(q1q3 - q0q2) - mx)
                 + (_2bx*q1 + _2bz*q3)*(_2bx*(q1q2 - q0q3) + _2bz*(q0q1 + q2q3) - my)
                 + (_2bx*q0 - _4bz*q2)*(_2bx*(q0q2 + q1q3) + _2bz*(0.5f - q1q1 - q2q2) - mz);
        float s3 =  _2q1*(2.0f*q1q3 - _2q0q2 - ax)
                 +  _2q2*(2.0f*q0q1 + _2q2q3 - ay)
                 + (-_4bx*q3 + _2bz*q1)*(_2bx*(0.5f - q2q2 - q3q3) + _2bz*(q1q3 - q0q2) - mx)
                 + (-_2bx*q0 + _2bz*q2)*(_2bx*(q1q2 - q0q3) + _2bz*(q0q1 + q2q3) - my)
                 +  _2bx*q1*(_2bx*(q0q2 + q1q3) + _2bz*(0.5f - q1q1 - q2q2) - mz);

        // Skip correction if the gradient is (near-)zero — see updateIMU().
        const float sNormSq = s0*s0 + s1*s1 + s2*s2 + s3*s3;
        if (sNormSq > 0.0f) {
            const float sNorm = 1.0f / std::sqrt(sNormSq);
            s0 *= sNorm; s1 *= sNorm; s2 *= sNorm; s3 *= sNorm;
            qDot1 -= beta_ * s0;
            qDot2 -= beta_ * s1;
            qDot3 -= beta_ * s2;
            qDot4 -= beta_ * s3;
        }
    }

    q0 += qDot1 * dt;
    q1 += qDot2 * dt;
    q2 += qDot3 * dt;
    q3 += qDot4 * dt;

    const float qNorm = invSqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    q_.w = q0 * qNorm;
    q_.x = q1 * qNorm;
    q_.y = q2 * qNorm;
    q_.z = q3 * qNorm;
}

}  // namespace lodestar::fusion
