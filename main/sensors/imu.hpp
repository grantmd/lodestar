#pragma once

#include <cstdint>

namespace lodestar::sensors {

struct ImuSample {
    // SI-adjacent: accel in g, gyro in deg/s, mag in uT.
    float accel_x, accel_y, accel_z;
    float gyro_x,  gyro_y,  gyro_z;
    float mag_x,   mag_y,   mag_z;
    uint64_t timestamp_us;  // esp_timer_get_time() at read
    bool mag_valid;         // magnetometer read can lag accel/gyro
};

// Initialize the IMU over the already-open Qwiic bus and start a FreeRTOS
// task that samples at 50 Hz and ESP_LOGI's the latest sample.
// Returns false if the IMU did not respond on the bus.
bool startImuTask();

}  // namespace lodestar::sensors
