#include "sensors/imu.hpp"

#include <Wire.h>
#include "ICM_20948.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace lodestar::sensors {

namespace {
constexpr const char* TAG = "imu";
constexpr uint8_t   kAddr    = 0x69;   // SparkFun default; 0x68 if strap cut
constexpr TickType_t kPeriod = pdMS_TO_TICKS(20);  // 50 Hz
constexpr int kLogEveryN = 25;          // log at ~2 Hz

ICM_20948_I2C imu;

void imuTask(void*) {
    int tick = 0;
    for (;;) {
        if (imu.dataReady()) {
            imu.getAGMT();  // reads accel, gyro, mag, temp

            ImuSample s{};
            s.accel_x = imu.accX() / 1000.0f;  // mg -> g
            s.accel_y = imu.accY() / 1000.0f;
            s.accel_z = imu.accZ() / 1000.0f;
            s.gyro_x  = imu.gyrX();
            s.gyro_y  = imu.gyrY();
            s.gyro_z  = imu.gyrZ();
            s.mag_x   = imu.magX();
            s.mag_y   = imu.magY();
            s.mag_z   = imu.magZ();
            s.mag_valid = imu.status == ICM_20948_Stat_Ok;
            s.timestamp_us = esp_timer_get_time();

            if ((tick++ % kLogEveryN) == 0) {
                ESP_LOGI(TAG,
                    "a=[%+6.3f %+6.3f %+6.3f]g  g=[%+7.2f %+7.2f %+7.2f]dps  m=[%+7.1f %+7.1f %+7.1f]uT%s",
                    s.accel_x, s.accel_y, s.accel_z,
                    s.gyro_x,  s.gyro_y,  s.gyro_z,
                    s.mag_x,   s.mag_y,   s.mag_z,
                    s.mag_valid ? "" : " (mag stale)");
            }
        }
        vTaskDelay(kPeriod);
    }
}
}  // namespace

bool startImuTask() {
    imu.begin(Wire, kAddr == 0x69 ? 1 : 0);  // library uses 1=AD0 high, 0=AD0 low
    if (imu.status != ICM_20948_Stat_Ok) {
        ESP_LOGE(TAG, "IMU begin() failed: %s", imu.statusString());
        return false;
    }

    // Wake up the embedded AK09916 magnetometer via I2C-master passthrough.
    if (imu.startupMagnetometer() != ICM_20948_Stat_Ok) {
        ESP_LOGW(TAG, "Magnetometer start failed: %s", imu.statusString());
        // Continue anyway — accel/gyro are still useful.
    }

    // ESP32-C5 is single-HP-core; plain xTaskCreate (no pinning).
    BaseType_t ok = xTaskCreate(
        imuTask, "imu", 4096, nullptr, 5, nullptr);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "xTaskCreate failed");
        return false;
    }
    ESP_LOGI(TAG, "IMU task started (50 Hz, log every %d samples)", kLogEveryN);
    return true;
}

}  // namespace lodestar::sensors
