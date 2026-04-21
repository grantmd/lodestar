#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include <cmath>

#include "fusion/attitude.hpp"

using lodestar::fusion::AttitudeEstimate;
using lodestar::fusion::MadgwickFilter;
using lodestar::fusion::MagCal;
using lodestar::fusion::Quaternion;
using lodestar::fusion::Vec3;
using lodestar::fusion::applyMagCal;
using lodestar::fusion::quaternionToEuler;

namespace {

constexpr float kPi = 3.14159265358979323846f;

// Small helper for angle comparisons that wrap around +/-180.
float angleDiff(float a, float b) {
    float d = std::fmod(a - b + 540.0f, 360.0f) - 180.0f;
    return std::abs(d);
}

// Axis-angle -> quaternion.
Quaternion axisAngle(float ax, float ay, float az, float angle_rad) {
    const float half = angle_rad * 0.5f;
    const float s = std::sin(half);
    return Quaternion{std::cos(half), ax * s, ay * s, az * s};
}

}  // namespace

TEST_CASE("applyMagCal: identity cal returns input unchanged") {
    MagCal cal;  // defaults to identity
    const Vec3 raw{12.3f, -4.5f, 67.8f};
    const Vec3 out = applyMagCal(cal, raw);
    CHECK(out.x == doctest::Approx(raw.x));
    CHECK(out.y == doctest::Approx(raw.y));
    CHECK(out.z == doctest::Approx(raw.z));
}

TEST_CASE("applyMagCal: hard-iron offset is subtracted") {
    MagCal cal;
    cal.hard_iron = Vec3{10.0f, -20.0f, 30.0f};
    const Vec3 raw{15.0f, -25.0f, 35.0f};
    const Vec3 out = applyMagCal(cal, raw);
    CHECK(out.x == doctest::Approx(5.0f));
    CHECK(out.y == doctest::Approx(-5.0f));
    CHECK(out.z == doctest::Approx(5.0f));
}

TEST_CASE("applyMagCal: soft-iron matrix is applied after hard-iron subtraction") {
    MagCal cal;
    cal.hard_iron = Vec3{1.0f, 1.0f, 1.0f};
    // Scale x by 2, y by 0.5, z by 1; no cross-coupling.
    cal.soft_iron[0] = 2.0f;  cal.soft_iron[1] = 0.0f;  cal.soft_iron[2] = 0.0f;
    cal.soft_iron[3] = 0.0f;  cal.soft_iron[4] = 0.5f;  cal.soft_iron[5] = 0.0f;
    cal.soft_iron[6] = 0.0f;  cal.soft_iron[7] = 0.0f;  cal.soft_iron[8] = 1.0f;
    const Vec3 raw{3.0f, 3.0f, 3.0f};
    const Vec3 out = applyMagCal(cal, raw);
    CHECK(out.x == doctest::Approx(4.0f));     // (3 - 1) * 2
    CHECK(out.y == doctest::Approx(1.0f));     // (3 - 1) * 0.5
    CHECK(out.z == doctest::Approx(2.0f));     // (3 - 1) * 1
}

TEST_CASE("quaternionToEuler: identity quaternion -> zero angles") {
    const AttitudeEstimate e = quaternionToEuler(Quaternion{1.0f, 0.0f, 0.0f, 0.0f});
    CHECK(e.roll_deg  == doctest::Approx(0.0f));
    CHECK(e.pitch_deg == doctest::Approx(0.0f));
    CHECK(e.yaw_deg   == doctest::Approx(0.0f));
}

TEST_CASE("quaternionToEuler: 90 deg about x -> roll = +90") {
    const AttitudeEstimate e = quaternionToEuler(axisAngle(1, 0, 0, kPi / 2.0f));
    CHECK(e.roll_deg  == doctest::Approx(90.0f).epsilon(0.001));
    CHECK(e.pitch_deg == doctest::Approx(0.0f).epsilon(0.001));
    CHECK(e.yaw_deg   == doctest::Approx(0.0f).epsilon(0.001));
}

TEST_CASE("quaternionToEuler: 90 deg about y -> pitch = +90 (clamped)") {
    const AttitudeEstimate e = quaternionToEuler(axisAngle(0, 1, 0, kPi / 2.0f));
    CHECK(e.pitch_deg == doctest::Approx(90.0f).epsilon(0.001));
}

TEST_CASE("quaternionToEuler: 90 deg about z -> yaw = +90") {
    const AttitudeEstimate e = quaternionToEuler(axisAngle(0, 0, 1, kPi / 2.0f));
    CHECK(e.yaw_deg   == doctest::Approx(90.0f).epsilon(0.001));
    CHECK(e.roll_deg  == doctest::Approx(0.0f).epsilon(0.001));
    CHECK(e.pitch_deg == doctest::Approx(0.0f).epsilon(0.001));
}

TEST_CASE("MadgwickFilter: starts at identity, reset returns to identity") {
    MadgwickFilter f;
    const Quaternion q0 = f.quaternion();
    CHECK(q0.w == doctest::Approx(1.0f));
    CHECK(q0.x == doctest::Approx(0.0f));
    CHECK(q0.y == doctest::Approx(0.0f));
    CHECK(q0.z == doctest::Approx(0.0f));

    // Drive it somewhere non-identity.
    for (int i = 0; i < 50; ++i) {
        f.update(Vec3{0.5f, 0.3f, -0.2f}, Vec3{0, 0, 1}, Vec3{1, 0, 0}, 0.02f);
    }
    CHECK(f.quaternion().w < 0.99f);  // moved from identity

    f.reset();
    const Quaternion q1 = f.quaternion();
    CHECK(q1.w == doctest::Approx(1.0f));
    CHECK(q1.x == doctest::Approx(0.0f));
    CHECK(q1.y == doctest::Approx(0.0f));
    CHECK(q1.z == doctest::Approx(0.0f));
}

TEST_CASE("MadgwickFilter: flat board + static mag -> pitch and roll converge to ~0") {
    MadgwickFilter f(0.2f);   // slightly higher beta for faster convergence in the test
    // Board held still, flat: z-axis points up against gravity.
    const Vec3 gyro{0, 0, 0};
    const Vec3 accel{0, 0, 1};
    // Mag pointing "north" in body frame with zero dip angle (not realistic but
    // makes the test robust to hemisphere; all we care about is convergence).
    const Vec3 mag{1, 0, 0};

    // 10 seconds at 50 Hz: 500 iterations.
    for (int i = 0; i < 500; ++i) {
        f.update(gyro, accel, mag, 0.02f);
    }
    const auto a = f.estimate();
    CHECK(std::abs(a.roll_deg)  < 1.0f);
    CHECK(std::abs(a.pitch_deg) < 1.0f);
    // Yaw converges to whatever matches the mag reference; its exact value
    // depends on Madgwick's internal frame, but it should be stable (tested
    // separately below).
}

TEST_CASE("MadgwickFilter: yaw is stable after convergence") {
    MadgwickFilter f(0.2f);
    const Vec3 gyro{0, 0, 0};
    const Vec3 accel{0, 0, 1};
    const Vec3 mag{1, 0, 0};
    for (int i = 0; i < 500; ++i) {
        f.update(gyro, accel, mag, 0.02f);
    }
    const float yaw_0 = f.estimate().yaw_deg;

    // Another 2 seconds of the same stationary input: yaw should not drift.
    for (int i = 0; i < 100; ++i) {
        f.update(gyro, accel, mag, 0.02f);
    }
    const float yaw_1 = f.estimate().yaw_deg;
    CHECK(angleDiff(yaw_0, yaw_1) < 0.5f);
}

TEST_CASE("MadgwickFilter: tilting the accel forward produces positive pitch") {
    MadgwickFilter f(0.2f);
    const Vec3 mag{1, 0, 0};
    // Converge flat first.
    for (int i = 0; i < 500; ++i) {
        f.update(Vec3{0, 0, 0}, Vec3{0, 0, 1}, mag, 0.02f);
    }
    // Now simulate the board pitched forward ~30 deg: gravity rotates in body
    // frame such that it now has a component along -x.
    //   accel_body = Ry(30) * (0,0,1) = (-sin30, 0, cos30) = (-0.5, 0, 0.866)
    const Vec3 accel_tilted{-0.5f, 0.0f, 0.8660254f};
    for (int i = 0; i < 500; ++i) {
        f.update(Vec3{0, 0, 0}, accel_tilted, mag, 0.02f);
    }
    const auto a = f.estimate();
    // Expect pitch ~ +30 deg (within a few degrees given the mag tug-of-war).
    CHECK(a.pitch_deg == doctest::Approx(30.0f).epsilon(0.2));
    CHECK(std::abs(a.roll_deg) < 3.0f);
}

TEST_CASE("MadgwickFilter: IMU-only fallback when mag is zero (roll/pitch still track)") {
    MadgwickFilter f(0.2f);
    // Start flat.
    for (int i = 0; i < 500; ++i) {
        f.update(Vec3{0, 0, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}, 0.02f);
    }
    // Now roll the board 45 deg to the right: gravity picks up a +y component.
    //   accel_body = Rx(-45) * (0,0,1) = (0, sin45, cos45) = (0, 0.707, 0.707)
    const Vec3 accel_rolled{0.0f, 0.7071068f, 0.7071068f};
    // Feed zero mag => IMU-only fallback path.
    for (int i = 0; i < 500; ++i) {
        f.update(Vec3{0, 0, 0}, accel_rolled, Vec3{0, 0, 0}, 0.02f);
    }
    const auto a = f.estimate();
    CHECK(a.roll_deg == doctest::Approx(45.0f).epsilon(0.2));
    CHECK(std::abs(a.pitch_deg) < 3.0f);
}
