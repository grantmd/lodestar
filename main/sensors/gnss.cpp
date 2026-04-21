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

// How often to re-poll UBX-MON-RF in the gnss task (seconds).
constexpr int kRfInfoEverySec = 10;

SFE_UBLOX_GNSS gnss;

const char* antStatusStr(uint8_t s) {
    switch (s) {
        case 0: return "INIT";
        case 1: return "DONTKNOW";
        case 2: return "OK";
        case 3: return "SHORT";
        case 4: return "OPEN";
        default: return "?";
    }
}
const char* antPowerStr(uint8_t p) {
    switch (p) {
        case 0: return "OFF";
        case 1: return "ON";
        case 2: return "DONTKNOW";
        default: return "?";
    }
}
const char* jamStateStr(uint8_t j) {
    switch (j) {
        case 0: return "unknown/disabled";
        case 1: return "ok";
        case 2: return "warning";
        case 3: return "critical";
        default: return "?";
    }
}

void logModuleInfo() {
    if (!gnss.getModuleInfo(2000)) {
        ESP_LOGW(TAG, "getModuleInfo() timed out");
        return;
    }
    ESP_LOGI(TAG,
        "module=%s  fw=%u.%u  proto=%u.%u",
        gnss.getModuleName(),
        gnss.getFirmwareVersionHigh(), gnss.getFirmwareVersionLow(),
        gnss.getProtocolVersionHigh(), gnss.getProtocolVersionLow());
}

void logRfInfo() {
    UBX_MON_RF_data_t rf{};
    if (!gnss.getRFinformation(&rf, 2000)) {
        ESP_LOGW(TAG, "getRFinformation() timed out");
        return;
    }
    ESP_LOGI(TAG, "UBX-MON-RF: version=%u nBlocks=%u", rf.header.version, rf.header.nBlocks);
    for (uint8_t i = 0; i < rf.header.nBlocks && i < UBX_MON_RF_MAX_BLOCKS; ++i) {
        const auto& b = rf.blocks[i];
        ESP_LOGI(TAG,
            "  block[%u] blockId=%u  ant: status=%s(%u) power=%s(%u)  jamming=%s  "
            "noisePerMS=%u agcCnt=%u/8191  jamInd=%u  magI=%u magQ=%u",
            i, b.blockId,
            antStatusStr(b.antStatus), b.antStatus,
            antPowerStr(b.antPower),  b.antPower,
            jamStateStr(b.flags.bits.jammingState),
            b.noisePerMS, b.agcCnt, b.jamInd, b.magI, b.magQ);
    }
}

void gnssTask(void*) {
    int second = 0;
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
            ESP_LOGI(TAG, "searching  fix=%u  siv=%u  (pvt=%s)",
                     fix, siv, have_pvt ? "yes" : "no");
        }

        if (++second % kRfInfoEverySec == 0) {
            logRfInfo();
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

    logModuleInfo();

    if (kFactoryResetOnBoot) {
        ESP_LOGW(TAG, "factoryReset() — wiping saved config and hard-resetting module");
        gnss.factoryReset();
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
    // Deliberately NOT saving config during diagnostic phase.

    // First RF-info dump right after init — antenna state at t=0.
    logRfInfo();

    BaseType_t ok = xTaskCreate(
        gnssTask, "gnss", 4096, nullptr, 4, nullptr);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "xTaskCreate failed");
        return false;
    }
    ESP_LOGI(TAG, "GNSS task started (1 Hz, RF-info every %d s)", kRfInfoEverySec);
    return true;
}

}  // namespace lodestar::sensors
