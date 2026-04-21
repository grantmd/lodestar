#pragma once

#include <cstdint>

namespace lodestar::board {

// SparkFun Thing Plus ESP32-C5 — Qwiic I2C bus.
// Pins confirmed from the board's KiCad schematic
// (Hardware/SparkFun_Thing_Plus_ESP32_C5.kicad_sch, nets IO23/SDA, IO24/SCL).
constexpr int kQwiicSda = 23;
constexpr int kQwiicScl = 24;
constexpr uint32_t kQwiicFrequencyHz = 400000;

}  // namespace lodestar::board
