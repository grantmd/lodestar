#pragma once

#include <cstdint>

namespace lodestar::sensors {

struct GnssFix {
    double lat_deg;         // NAN if no fix
    double lon_deg;
    float  altitude_m;
    float  ground_speed_mps;
    float  heading_deg;     // motion heading (not magnetic)
    uint8_t fix_type;       // u-blox: 0=no fix, 2=2D, 3=3D, 4=GNSS+DR
    uint8_t num_sats;
    uint64_t timestamp_us;
};

// Initialize MAX-M10S at 1 Hz over the Qwiic bus and start a FreeRTOS task
// that polls PVT and ESP_LOGI's fixes. Returns false if the module does not
// respond on the bus.
bool startGnssTask();

}  // namespace lodestar::sensors
