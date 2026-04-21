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

// Diagnostic: on boot, send UBX-CFG-CFG clear-all + hardReset. This wipes
// the MAX-M10S's battery-backed config so any state left over from the
// prior Rust experiments cannot survive across power cycles. Flip to false
// once we've confirmed the module is seeing satellites.
constexpr bool kFactoryResetOnBoot = true;

SFE_UBLOX_GNSS gnss;

void logModuleInfo() {
    if (!gnss.getModuleInfo(2000)) {
        ESP_LOGW(TAG, "getModuleInfo() timed out — module may not be responding to UBX-MON-VER");
        return;
    }
    ESP_LOGI(TAG,
        "module=%s  fw=%u.%u  proto=%u.%u",
        gnss.getModuleName(),
        gnss.getFirmwareVersionHigh(), gnss.getFirmwareVersionLow(),
        gnss.getProtocolVersionHigh(), gnss.getProtocolVersionLow());
}

void gnssTask(void*) {
    for (;;) {
        const bool have_pvt = gnss.getPVT(250 /* ms */);
        const uint8_t fix = gnss.getFixType();
        const uint8_t siv = gnss.getSIV();

        if (have_pvt && fix >= 2) {
            GnssFix f{};
            f.lat_deg          = gnss.getLatitude()     / 1e7;
            f.lon_deg          = gnss.getLongitude()    / 1e7;
            f.altitude_m       = gnss.getAltitudeMSL()  / 1000.0f;
            f.ground_speed_mps = gnss.getGroundSpeed()  / 1000.0f;
            f.heading_deg      = gnss.getHeading()      / 100000.0f;
            f.fix_type         = fix;
            f.num_sats         = siv;
            f.timestamp_us     = esp_timer_get_time();

            ESP_LOGI(TAG,
                "fix=%u sats=%u  lat=%.7f lon=%.7f  alt=%.1fm  spd=%.2fm/s  hdg=%.1fdeg",
                f.fix_type, f.num_sats,
                f.lat_deg, f.lon_deg,
                f.altitude_m, f.ground_speed_mps, f.heading_deg);
        } else {
            // No fix yet — log what the module *is* seeing so we can tell the
            // difference between "hasn't acquired yet" and "not searching at all".
            ESP_LOGI(TAG, "searching  fix=%u  siv=%u  (pvt=%s)",
                     fix, siv, have_pvt ? "yes" : "no");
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

    // Confirm what's actually on the bus before we configure anything.
    logModuleInfo();

    if (kFactoryResetOnBoot) {
        ESP_LOGW(TAG, "factoryReset() — wiping saved config and hard-resetting module");
        gnss.factoryReset();             // clear all + hardReset; takes ~1 s to come back
        vTaskDelay(pdMS_TO_TICKS(2000));
        if (!gnss.begin(Wire)) {
            ESP_LOGE(TAG, "re-begin() after factory reset failed");
            return false;
        }
        ESP_LOGI(TAG, "module back online after factory reset");
        logModuleInfo();
    }

    gnss.setI2COutput(COM_TYPE_UBX);     // quiet NMEA on the I2C port
    gnss.setNavigationFrequency(1);      // 1 Hz
    gnss.setAutoPVT(false);              // we poll
    // Deliberately NOT saving config during diagnostic phase: whatever state
    // is in RAM gets wiped on next power-cycle, which is what we want while
    // we figure out whether the module is healthy.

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
