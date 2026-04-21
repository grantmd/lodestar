# Lodestar

A navigation + control firmware project for an ESP32-based RC vehicle (car or boat, TBD).

The name nods to the magnetometer in the IMU — a lodestone was the original navigation instrument, and this project is fundamentally about fusing orientation and position into useful vehicle control.

## Hardware

- **MCU:** SparkFun Thing Plus — ESP32-C5 (dual-band Wi-Fi 6, BLE 5, RISC-V)
- **IMU:** SparkFun 9DoF IMU Breakout — ICM-20948 (Qwiic). 3-axis accel + gyro, plus an embedded AK09916 magnetometer accessible via I²C master passthrough. SparkFun maintains the `SparkFun_ICM-20948_ArduinoLibrary`.
- **GPS:** SparkFun GNSS Receiver Breakout — MAX-M10S (Qwiic), with external antenna. Multi-constellation (GPS, Galileo, GLONASS, BeiDou), up to 10 Hz, low power. Use `SparkFun_u-blox_GNSS_v3` Arduino library.
- **Future I/O:**
  - RC receiver input (protocol TBD — see open questions)
  - PWM output to 1× ESC (throttle)
  - PWM output to 1× servo (steering/rudder)
  - Possibly a second ESC for differential thrust if it ends up being a boat

## Stack & approach

- **Framework:** ESP-IDF 5.5, CMake-based project. This is the primary platform — already installed locally and has first-class production support for the ESP32-C5.
- **Sensor drivers (initial phase only):** Pull in `arduino-esp32` as an ESP-IDF component so the SparkFun ICM-20948 and u-blox GNSS v3 Arduino libraries work out of the box. Goal is to get IMU + GPS streaming as fast as possible.
- **Real-time code (native IDF from day one):** RC receiver decode and ESC/servo PWM output must be written against native ESP-IDF APIs — MCPWM for motor output, RMT or GPIO ISR + hardware timer for RC input decode, proper FreeRTOS task structure. These paths do not go through the Arduino runtime. Timing precision and deterministic scheduling matter too much to abstract.
- **Migration plan:** Once IMU + GPS are reliably streaming via the Arduino libraries, replace them one at a time with native ESP-IDF drivers (direct I²C driver for the ICM-20948 including mag passthrough config, and a native UBX parser for the MAX-M10S). Arduino-as-component is scaffolding, not the long-term target. A successful Lodestar v1.0 is pure IDF.
- **Prior art / known pain point:** A previous attempt at a similar stack in embedded Rust hit serious issues with the u-blox GPS module. Treat GPS bring-up as a known-tricky area. The main reason we're accepting Arduino-as-component for phase 1 is to lean on the battle-tested `SparkFun_u-blox_GNSS_v3` library to skip past the UBX protocol pain, then port later once the behavior is understood.

## Goals

### Near-term (MVP)
1. Bring up the ESP32-C5 toolchain and confirm Qwiic bus is alive.
2. Read and log IMU data (accel, gyro, mag) at a stable rate.
3. Read and log GPS fixes (lat/lon, speed, heading, fix quality).
4. Produce a fused heading estimate (tilt-compensated compass + gyro integration).
5. Drive one servo and one ESC from test inputs (no RC yet — just sanity).

### Medium-term
6. Decode an RC receiver signal and passthrough to ESC/servo outputs (manual mode).
7. Telemetry stream (over Wi-Fi or BLE) for live debugging — IMU, GPS, input, output.
8. Migrate IMU driver from SparkFun Arduino library to native ESP-IDF I²C driver (including magnetometer passthrough config).
9. Migrate GPS driver from SparkFun Arduino library to native ESP-IDF UBX parser. Drop `arduino-esp32` as a component entirely once this lands.
10. Pick a vehicle form factor and mount everything.

### Longer-term / stretch
11. Assisted modes: heading hold, return-to-home, waypoint following.
12. Dead reckoning during GPS dropout using IMU + last known velocity.
13. Onboard logging to flash or SD for post-run analysis.

## Open questions / decisions to make

- **RC protocol:** PPM, SBUS, iBUS, or CRSF (ExpressLRS)? Depends on what remote I end up using. CRSF is the modern choice if buying new. Decoder implementation strategy (RMT vs. GPIO ISR + timer) depends on this.
- **Sensor fusion approach:** Madgwick, Mahony, or a proper EKF? Start simple, upgrade if needed.
- **Vehicle:** car or boat? Decide before mechanical integration — affects servo sizing, waterproofing, and whether I need one or two ESCs.
- **PWM generation:** MCPWM is the intended peripheral for ESC/servo output. Verify MCPWM is fully exposed for the C5 in IDF 5.5; LEDC is the fallback if not.
- **Power:** separate BECs for MCU vs. servo rail? Almost certainly yes — servos are noisy.

## Non-goals (for now)

- No autonomous racing / aggressive control loops. First pass is manual with assists.
- No custom PCB. Breadboard/Qwiic cabling until the software is proven.
- No mobile app. Telemetry can live in a terminal or a simple web page.

## Success criteria for v0.1

A bench demo where:
- IMU + GPS stream live over Wi-Fi to my laptop.
- A heading estimate is visibly correct when I rotate the board.
- A potentiometer (standing in for RC input) moves a servo and spins a motor on an ESC.

---

*Claude Code: please read this, ask any clarifying questions, and propose a concrete first-milestone plan with file/folder structure, CMake component layout, and a sequence of small, testable steps. The stack decision (ESP-IDF 5.5 primary, `arduino-esp32` as a component for phase-1 sensor bring-up only, native IDF for all real-time code) is made — please respect it. Don't write code yet; let's agree on the plan first.*
