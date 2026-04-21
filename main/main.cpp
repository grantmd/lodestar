#include "esp_log.h"

static const char* TAG = "lodestar";

extern "C" void app_main(void) {
    ESP_LOGI(TAG, "Lodestar booting. IDF=%s", IDF_VER);
}
