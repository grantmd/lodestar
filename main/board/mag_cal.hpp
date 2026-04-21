#pragma once

#include "fusion/attitude.hpp"

namespace lodestar::board {

// Magnetometer calibration for this specific physical assembly (Thing Plus C5
// + ICM-20948 Qwiic + whatever metal happens to sit near them). Defaults are
// identity — uncalibrated. Yaw will still change monotonically when the board
// is rotated, which is enough for the v0.1 "visibly correct" criterion; it
// just won't be an accurate magnetic heading until real calibration data
// goes in here.
//
// When you're ready to calibrate: a figure-8 rotation for ~30 s while logging
// raw mag gives enough points to fit hard-iron offset (mean of min/max per
// axis) and, if desired, a soft-iron ellipsoid. Drop the results in below
// and nothing else needs to change.
constexpr lodestar::fusion::MagCal kMagCal{
    /* hard_iron */ {0.0f, 0.0f, 0.0f},
    /* soft_iron */ {
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f,
    },
};

}  // namespace lodestar::board
