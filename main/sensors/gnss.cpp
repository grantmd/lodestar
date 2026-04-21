#include "sensors/gnss.hpp"

#include <Wire.h>
#include "SparkFun_u-blox_GNSS_v3.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sys/flight_log.hpp"

namespace lodestar::sensors {

namespace {
constexpr const char* TAG = "gnss";
constexpr TickType_t kPeriod = pdMS_TO_TICKS(1000);  // 1 Hz

// Diagnostic toggle: on boot, send UBX-CFG-CFG clear-all + hardReset. Useful
// if you suspect leftover BBR config from prior experiments. Left off now
// that we've confirmed the module is healthy — flip back to true only when
// debugging a module that seems stuck in a bad saved state.
constexpr bool kFactoryResetOnBoot = false;

// How often the gnss task re-polls UBX-MON-RF (every N seconds).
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

// Returns true if the poll succeeded; fills out_block[0] with the L1 block.
bool pollRfInfo(UBX_MON_RF_block_t* out_block) {
    UBX_MON_RF_data_t rf{};
    if (!gnss.getRFinformation(&rf, 2000)) return false;
    if (rf.header.nBlocks == 0) return false;
    *out_block = rf.blocks[0];
    return true;
}

void logRfBlock(const UBX_MON_RF_block_t& b) {
    ESP_LOGI(TAG,
        "  ant: status=%s(%u) power=%s(%u)  jamming=%s  "
        "noisePerMS=%u agcCnt=%u/8191  jamInd=%u  magI=%u magQ=%u",
        antStatusStr(b.antStatus), b.antStatus,
        antPowerStr(b.antPower),  b.antPower,
        jamStateStr(b.flags.bits.jammingState),
        b.noisePerMS, b.agcCnt, b.jamInd, b.magI, b.magQ);
}

void gnssTask(void*) {
    int second = 0;
    UBX_MON_RF_block_t last_rf{};      // cached so every sample has RF fields
    bool rf_valid = false;

    for (;;) {
        const bool have_pvt = gnss.getPVT(250 /* ms */);
        const uint8_t fix = gnss.getFixType();
        const uint8_t siv = gnss.getSIV();

        if (have_pvt && fix >= 2) {
            ESP_LOGI(TAG,
                "fix=%u sats=%u  lat=%.7f lon=%.7f  alt=%.1fm  spd=%.2fm/s  hdg=%.1fdeg",
                fix, siv,
                gnss.getLatitude()    / 1e7,
                gnss.getLongitude()   / 1e7,
                gnss.getAltitudeMSL() / 1000.0f,
                gnss.getGroundSpeed() / 1000.0f,
                gnss.getHeading()     / 100000.0f);
        } else {
            ESP_LOGI(TAG, "searching  fix=%u  siv=%u  (pvt=%s)",
                     fix, siv, have_pvt ? "yes" : "no");
        }

        const bool refresh_rf = (second % kRfInfoEverySec == 0);
        if (refresh_rf) {
            UBX_MON_RF_block_t b{};
            if (pollRfInfo(&b)) {
                last_rf = b;
                rf_valid = true;
                logRfBlock(b);
            } else {
                ESP_LOGW(TAG, "getRFinformation() timed out");
            }
        }

        // Record every second into the flight log so an untethered run has a
        // full history to dump when USB is re-attached.
        lodestar::sys::FlightSample s{};
        s.t_ms         = (uint32_t)(esp_timer_get_time() / 1000);
        s.fix_type     = fix;
        s.siv          = siv;
        s.have_pvt     = have_pvt ? 1 : 0;
        s.have_rf      = rf_valid ? 1 : 0;
        if (rf_valid) {
            s.ant_status   = last_rf.antStatus;
            s.ant_power    = last_rf.antPower;
            s.noise_per_ms = last_rf.noisePerMS;
            s.agc_cnt      = last_rf.agcCnt;
            s.jam_ind      = last_rf.jamInd;
            s.mag_i        = last_rf.magI;
            s.mag_q        = last_rf.magQ;
        }
        lodestar::sys::flightLogRecord(s);

        if (lodestar::sys::flightLogHostJustReconnected()) {
            ESP_LOGI(TAG, "USB host reconnected — dumping flight log");
            lodestar::sys::flightLogDumpAndClear();
        }

        ++second;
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

    gnss.setI2COutput(COM_TYPE_UBX);
    gnss.setNavigationFrequency(1);
    gnss.setAutoPVT(false);
    // No saveConfiguration() during diagnostics — keep config volatile.

    UBX_MON_RF_block_t b{};
    if (pollRfInfo(&b)) {
        ESP_LOGI(TAG, "UBX-MON-RF (initial):");
        logRfBlock(b);
    } else {
        ESP_LOGW(TAG, "initial getRFinformation() timed out");
    }

    BaseType_t ok = xTaskCreate(
        gnssTask, "gnss", 4096, nullptr, 4, nullptr);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "xTaskCreate failed");
        return false;
    }
    ESP_LOGI(TAG, "GNSS task started (1 Hz, RF-info every %d s, flight log active)",
             kRfInfoEverySec);
    return true;
}

}  // namespace lodestar::sensors
