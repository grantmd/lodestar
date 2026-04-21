#include "sensors/imu.hpp"

#include <Wire.h>
#include <cmath>
#include "ICM_20948.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "board/mag_cal.hpp"
#include "fusion/attitude.hpp"

namespace lodestar::sensors {

namespace {
constexpr const char* TAG = "imu";
constexpr uint8_t   kAddr    = 0x69;   // SparkFun default; 0x68 if strap cut
constexpr TickType_t kPeriod = pdMS_TO_TICKS(20);  // 50 Hz
constexpr int kLogEveryN = 25;          // log at ~2 Hz

// Madgwick beta gain. Classic default; good for 50-100 Hz sample rates.
constexpr float kMadgwickBeta = 0.1f;
constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;

// Clamp dt into a sensible range. First sample after boot has dt=0, and
// occasional missed ticks shouldn't blow up the integrator.
constexpr float kDtMin = 0.001f;   // 1 ms
constexpr float kDtMax = 0.100f;   // 100 ms

ICM_20948_I2C imu;
fusion::MadgwickFilter filter{kMadgwickBeta};

void imuTask(void*) {
    int tick = 0;
    uint64_t last_ts_us = 0;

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

            // Step the attitude filter. Skip the first iteration where we
            // have no previous timestamp to diff against.
            if (last_ts_us != 0) {
                float dt = (s.timestamp_us - last_ts_us) / 1e6f;
                if (dt < kDtMin) dt = kDtMin;
                if (dt > kDtMax) dt = kDtMax;

                const fusion::Vec3 gyro_rad_s{
                    s.gyro_x * kDegToRad,
                    s.gyro_y * kDegToRad,
                    s.gyro_z * kDegToRad,
                };
                const fusion::Vec3 accel{s.accel_x, s.accel_y, s.accel_z};
                const fusion::Vec3 mag_raw{s.mag_x, s.mag_y, s.mag_z};
                const fusion::Vec3 mag = s.mag_valid
                    ? fusion::applyMagCal(board::kMagCal, mag_raw)
                    : fusion::Vec3{0.0f, 0.0f, 0.0f};  // triggers IMU-only fallback

                filter.update(gyro_rad_s, accel, mag, dt);
            }
            last_ts_us = s.timestamp_us;

            if ((tick++ % kLogEveryN) == 0) {
                ESP_LOGI(TAG,
                    "a=[%+6.3f %+6.3f %+6.3f]g  g=[%+7.2f %+7.2f %+7.2f]dps  m=[%+7.1f %+7.1f %+7.1f]uT%s",
                    s.accel_x, s.accel_y, s.accel_z,
                    s.gyro_x,  s.gyro_y,  s.gyro_z,
                    s.mag_x,   s.mag_y,   s.mag_z,
                    s.mag_valid ? "" : " (mag stale)");

                const auto a = filter.estimate();
                ESP_LOGI("att",
                    "rpy=[%+7.2f %+7.2f %+7.2f]deg  q=[%+6.3f %+6.3f %+6.3f %+6.3f]",
                    a.roll_deg, a.pitch_deg, a.yaw_deg,
                    a.q.w, a.q.x, a.q.y, a.q.z);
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
        // Continue anyway — accel/gyro are still useful; filter falls back.
    }

    // ESP32-C5 is single-HP-core; plain xTaskCreate (no pinning).
    BaseType_t ok = xTaskCreate(
        imuTask, "imu", 4096, nullptr, 5, nullptr);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "xTaskCreate failed");
        return false;
    }
    ESP_LOGI(TAG, "IMU task started (50 Hz, Madgwick beta=%.2f, log every %d samples)",
             (double)kMadgwickBeta, kLogEveryN);
    return true;
}

}  // namespace lodestar::sensors
