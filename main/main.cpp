#include <Arduino.h>
#include "esp_log.h"

static const char* TAG = "lodestar";

extern "C" void app_main(void) {
    initArduino();
    ESP_LOGI(TAG, "Lodestar booting. IDF=%s, Arduino core initialized.", IDF_VER);
}
