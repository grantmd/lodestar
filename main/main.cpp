#include <Arduino.h>
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sys/i2c_bus.hpp"
#include "sensors/battery.hpp"
#include "sensors/imu.hpp"
#include "sensors/gnss.hpp"

static const char* TAG = "lodestar";

namespace {
// Hold off boot-time logging until the USB host has actually (re-)attached.
// The USB-Serial-JTAG peripheral re-enumerates during reset; `idf.py monitor`
// takes ~300-800 ms to pick the device back up, and anything logged in that
// window is dropped. The connection-monitor flag initializes to true, so we
// watch for it to fall (chip sees no SOF frames) and then rise again (host
// attached), with a hard timeout so untethered boots still proceed.
void waitForUsbHost(int64_t timeout_us = 2500000) {
    const int64_t start = esp_timer_get_time();
    bool saw_disconnect = false;
    while ((esp_timer_get_time() - start) < timeout_us) {
        const bool conn = usb_serial_jtag_is_connected();
        if (!conn) saw_disconnect = true;
        if (saw_disconnect && conn) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    // Brief grace so the host-side VFS is actually ready to receive.
    vTaskDelay(pdMS_TO_TICKS(100));
}
}

extern "C" void app_main(void) {
    waitForUsbHost();

    initArduino();
    ESP_LOGI(TAG, "Lodestar booting. IDF=%s", IDF_VER);

    lodestar::sys::initQwiicBus();
    lodestar::sys::scanQwiicBus();

    if (!lodestar::sensors::startBatteryTask()) ESP_LOGE(TAG, "battery startup failed");
    if (!lodestar::sensors::startImuTask())     ESP_LOGE(TAG, "IMU startup failed");
    if (!lodestar::sensors::startGnssTask())    ESP_LOGE(TAG, "GNSS startup failed");
}
