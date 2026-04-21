#pragma once

namespace lodestar::sys {

// Initialize the shared Qwiic I2C bus (Arduino's TwoWire Wire).
// Safe to call exactly once from app_main.
void initQwiicBus();

// Log every 7-bit I2C address that ACKs on the bus. Synchronous.
void scanQwiicBus();

}  // namespace lodestar::sys
