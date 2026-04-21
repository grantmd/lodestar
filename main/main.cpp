#include <Arduino.h>
#include "esp_log.h"
#include "sys/i2c_bus.hpp"

static const char* TAG = "lodestar";

extern "C" void app_main(void) {
    initArduino();
    ESP_LOGI(TAG, "Lodestar booting. IDF=%s", IDF_VER);

    lodestar::sys::initQwiicBus();
    lodestar::sys::scanQwiicBus();
}
