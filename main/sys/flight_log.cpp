#include "sys/flight_log.hpp"

#include "driver/usb_serial_jtag.h"
#include "esp_log.h"

namespace lodestar::sys {

namespace {
constexpr const char* TAG = "flight";

// 8.5 minutes at 1 Hz; ~8 KB of BSS.
constexpr size_t kCapacity = 512;

FlightSample g_ring[kCapacity];
size_t g_count = 0;     // number of valid samples; saturates at kCapacity
size_t g_head  = 0;     // index of next write slot
bool   g_last_connected = true;   // init matches connection-monitor initial state
}

void flightLogRecord(const FlightSample& s) {
    g_ring[g_head] = s;
    g_head = (g_head + 1) % kCapacity;
    if (g_count < kCapacity) ++g_count;
}

bool flightLogHostJustReconnected() {
    const bool now = usb_serial_jtag_is_connected();
    const bool edge = (now && !g_last_connected);
    g_last_connected = now;
    return edge;
}

void flightLogDumpAndClear() {
    if (g_count == 0) {
        ESP_LOGI(TAG, "flight log empty");
        return;
    }
    const size_t start = (g_head + kCapacity - g_count) % kCapacity;
    ESP_LOGI(TAG, "==== flight log dump: %zu samples (oldest first) ====", g_count);
    ESP_LOGI(TAG, "    t_ms   fix siv  antS antP  noise  agc  jam   magI magQ  pvt rf");
    for (size_t i = 0; i < g_count; ++i) {
        const auto& s = g_ring[(start + i) % kCapacity];
        ESP_LOGI(TAG,
            "%10u  %u   %2u    %u    %u  %5u %4u  %3u    %3u  %3u    %u  %u",
            (unsigned)s.t_ms,
            s.fix_type, s.siv,
            s.ant_status, s.ant_power,
            s.noise_per_ms, s.agc_cnt, s.jam_ind,
            s.mag_i, s.mag_q,
            s.have_pvt, s.have_rf);
    }
    ESP_LOGI(TAG, "==== end flight log ====");
    g_count = 0;
    g_head = 0;
}

}  // namespace lodestar::sys
