#include <Arduino.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sys/i2c_bus.hpp"
#include "sensors/battery.hpp"
#include "sensors/imu.hpp"
#include "sensors/gnss.hpp"

static const char* TAG = "lodestar";

extern "C" void app_main(void) {
    // USB-Serial-JTAG re-enumerates on reset. The chip's SOF-based connection
    // flag flips back to "connected" within ~50 ms, but pyserial on macOS
    // takes closer to 1 s to reopen /dev/cu.usbmodemXXXX — and there is no
    // chip-side signal for the pyserial side. Deterministic 2 s wait is the
    // simplest thing that reliably makes the boot log visible under
    // `./tools/flash monitor`. Untethered boots pay the same 2 s, which is
    // irrelevant alongside GPS cold TTFF.
    vTaskDelay(pdMS_TO_TICKS(2000));

    initArduino();
    ESP_LOGI(TAG, "Lodestar booting. IDF=%s", IDF_VER);

    lodestar::sys::initQwiicBus();
    lodestar::sys::scanQwiicBus();

    if (!lodestar::sensors::startBatteryTask()) ESP_LOGE(TAG, "battery startup failed");
    if (!lodestar::sensors::startImuTask())     ESP_LOGE(TAG, "IMU startup failed");
    if (!lodestar::sensors::startGnssTask())    ESP_LOGE(TAG, "GNSS startup failed");
}
