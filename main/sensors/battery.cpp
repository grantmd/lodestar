#include "sensors/battery.hpp"

#include <Wire.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace lodestar::sensors {

namespace {
constexpr const char* TAG = "batt";

// MAX17048 (on-board Thing Plus fuel gauge). Register addresses from the
// Maxim datasheet; values are big-endian 16-bit.
constexpr uint8_t kAddr      = 0x36;
constexpr uint8_t kRegVCell  = 0x02;
constexpr uint8_t kRegSoc    = 0x04;
constexpr uint8_t kRegVer    = 0x08;
constexpr uint8_t kRegCRate  = 0x16;

// Scaling: VCELL = raw * 78.125 uV, SOC = raw / 256 %, CRATE = signed raw * 0.208 %/hr.
constexpr float kVcellLsbVolts  = 78.125e-6f;
constexpr float kSocLsbPercent  = 1.0f / 256.0f;
constexpr float kCRateLsbPctHr  = 0.208f;

constexpr TickType_t kPeriod = pdMS_TO_TICKS(30000);

bool readReg16(uint8_t reg, uint16_t* out) {
    Wire.beginTransmission(kAddr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;   // repeated start
    if (Wire.requestFrom((int)kAddr, 2) != 2) return false;
    const uint8_t hi = Wire.read();
    const uint8_t lo = Wire.read();
    *out = (uint16_t)((hi << 8) | lo);
    return true;
}

void batteryTask(void*) {
    for (;;) {
        uint16_t v_raw = 0, soc_raw = 0, crate_raw = 0;
        const bool ok = readReg16(kRegVCell, &v_raw)
                     && readReg16(kRegSoc,   &soc_raw)
                     && readReg16(kRegCRate, &crate_raw);
        if (ok) {
            BatteryReading r{};
            r.voltage_v              = v_raw * kVcellLsbVolts;
            r.percent                = soc_raw * kSocLsbPercent;
            r.charge_rate_pct_per_hr = (int16_t)crate_raw * kCRateLsbPctHr;
            r.timestamp_us           = esp_timer_get_time();

            ESP_LOGI(TAG, "%.2fV  %.1f%%  %+.2f%%/hr",
                     r.voltage_v, r.percent, r.charge_rate_pct_per_hr);
        } else {
            ESP_LOGW(TAG, "MAX17048 read failed");
        }
        vTaskDelay(kPeriod);
    }
}
}  // namespace

bool startBatteryTask() {
    uint16_t ver = 0;
    if (!readReg16(kRegVer, &ver)) {
        ESP_LOGE(TAG, "MAX17048 @ 0x%02X not responding", kAddr);
        return false;
    }
    ESP_LOGI(TAG, "MAX17048 version=0x%04X", ver);

    BaseType_t ok = xTaskCreate(
        batteryTask, "batt", 3072, nullptr, 2, nullptr);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "xTaskCreate failed");
        return false;
    }
    ESP_LOGI(TAG, "battery task started (30 s interval)");
    return true;
}

}  // namespace lodestar::sensors
