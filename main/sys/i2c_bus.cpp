#include "sys/i2c_bus.hpp"

#include <Wire.h>
#include "esp_log.h"
#include "board/pins.hpp"

namespace lodestar::sys {

static const char* TAG = "i2c";

void initQwiicBus() {
    Wire.begin(lodestar::board::kQwiicSda,
               lodestar::board::kQwiicScl,
               lodestar::board::kQwiicFrequencyHz);
    ESP_LOGI(TAG, "Qwiic bus up: SDA=%d SCL=%d @ %u Hz",
             lodestar::board::kQwiicSda,
             lodestar::board::kQwiicScl,
             (unsigned)lodestar::board::kQwiicFrequencyHz);
}

void scanQwiicBus() {
    ESP_LOGI(TAG, "Scanning Qwiic bus...");
    int count = 0;
    for (uint8_t addr = 0x08; addr < 0x78; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            ESP_LOGI(TAG, "  found device @ 0x%02X", addr);
            ++count;
        }
    }
    ESP_LOGI(TAG, "Scan complete: %d device(s) found", count);
}

}  // namespace lodestar::sys
