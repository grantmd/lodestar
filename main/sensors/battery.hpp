#pragma once

#include <cstdint>

namespace lodestar::sensors {

struct BatteryReading {
    float voltage_v;
    float percent;                   // 0.0 .. 100.0
    float charge_rate_pct_per_hr;    // >0 charging, <0 discharging
    uint64_t timestamp_us;
};

// Initialize the MAX17048 fuel gauge on the shared Qwiic bus and start a
// low-priority task that logs battery status every 30 s.
// Returns false if the chip at 0x36 does not respond.
bool startBatteryTask();

}  // namespace lodestar::sensors
