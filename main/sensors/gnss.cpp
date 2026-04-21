#include "sensors/gnss.hpp"

#include <Wire.h>
#include "SparkFun_u-blox_GNSS_v3.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace lodestar::sensors {

namespace {
constexpr const char* TAG = "gnss";
constexpr TickType_t kPeriod = pdMS_TO_TICKS(1000);  // 1 Hz

SFE_UBLOX_GNSS gnss;

void gnssTask(void*) {
    for (;;) {
        if (gnss.getPVT(250 /* ms timeout */)) {
            GnssFix f{};
            f.lat_deg       = gnss.getLatitude()   / 1e7;
            f.lon_deg       = gnss.getLongitude()  / 1e7;
            f.altitude_m    = gnss.getAltitudeMSL()/ 1000.0f;
            f.ground_speed_mps = gnss.getGroundSpeed() / 1000.0f;
            f.heading_deg   = gnss.getHeading()    / 100000.0f;
            f.fix_type      = gnss.getFixType();
            f.num_sats      = gnss.getSIV();
            f.timestamp_us  = esp_timer_get_time();

            ESP_LOGI(TAG,
                "fix=%u sats=%u  lat=%.7f lon=%.7f  alt=%.1fm  spd=%.2fm/s  hdg=%.1fdeg",
                f.fix_type, f.num_sats,
                f.lat_deg, f.lon_deg,
                f.altitude_m, f.ground_speed_mps, f.heading_deg);
        } else {
            ESP_LOGI(TAG, "no PVT yet");
        }
        vTaskDelay(kPeriod);
    }
}
}  // namespace

bool startGnssTask() {
    if (!gnss.begin(Wire)) {
        ESP_LOGE(TAG, "u-blox begin() failed; check Qwiic chain and antenna");
        return false;
    }
    gnss.setI2COutput(COM_TYPE_UBX);         // shut up NMEA on I2C
    gnss.setNavigationFrequency(1);          // 1 Hz
    gnss.setAutoPVT(false);                  // we poll
    gnss.saveConfiguration();                // persist the above to BBR/flash

    // ESP32-C5 is single-HP-core; plain xTaskCreate (no pinning).
    BaseType_t ok = xTaskCreate(
        gnssTask, "gnss", 4096, nullptr, 4, nullptr);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "xTaskCreate failed");
        return false;
    }
    ESP_LOGI(TAG, "GNSS task started (1 Hz)");
    return true;
}

}  // namespace lodestar::sensors
