#pragma once

#include <cstdint>

namespace lodestar::sys {

// Compact per-second snapshot we want to retain when USB is unplugged.
struct FlightSample {
    uint32_t t_ms;          // esp_timer_get_time() / 1000, wrap at ~49 days (fine)
    uint8_t  fix_type;
    uint8_t  siv;
    uint8_t  ant_status;    // UBX antStatus
    uint8_t  ant_power;     // UBX antPower
    uint16_t noise_per_ms;
    uint16_t agc_cnt;
    uint8_t  jam_ind;
    uint8_t  mag_i;
    uint8_t  mag_q;
    uint8_t  have_pvt : 1;
    uint8_t  have_rf  : 1;  // set when the RF block was read that cycle
};  // 16 bytes, packed

// Append a sample to the in-RAM ring buffer. Safe from a single producer.
void flightLogRecord(const FlightSample& s);

// Returns true exactly once per rising edge of USB host connection, starting
// from the initial boot state. Use this to decide when to dump the ring.
// Returns false while the host has always been connected since boot.
bool flightLogHostJustReconnected();

// Dump the ring over the current log channel (newest last) and clear it.
void flightLogDumpAndClear();

}  // namespace lodestar::sys
