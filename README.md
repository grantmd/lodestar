# Lodestar

Navigation + control firmware for an ESP32-C5 RC vehicle. See [`PLAN.md`](PLAN.md) for the full project charter, hardware list, and long-term roadmap.

## Current state: `v0.0.2-fused-heading`

Boots on the SparkFun Thing Plus ESP32-C5 and streams three sensors plus a fused attitude estimate over USB serial:

- **IMU** (ICM-20948 @ 0x69): accel / gyro / magnetometer sampled at 50 Hz, summary logged ~2 Hz.
- **Attitude** (Madgwick MARG filter): quaternion + roll/pitch/yaw in degrees, logged at the same 2 Hz cadence under the `att:` tag. Tilt-compensated heading — `roll`/`pitch` converge within a few degrees of ground truth; `yaw` tracks rotation monotonically (has a constant offset and some bias until real magnetometer calibration goes into `main/board/mag_cal.hpp`).
- **GPS** (MAX-M10S @ 0x42): 1 Hz PVT fixes, UBX-only on the I²C port.
- **Battery** (MAX17048 @ 0x36, on-board fuel gauge): voltage / SoC / charge rate every 30 s.

Also shipping as general infrastructure:

- **UBX-MON-RF polling** every 10 s — antenna status, AGC, I/Q magnitudes, jamming. Cheap to keep on; earned its keep diagnosing GPS environment problems during bring-up.
- **Flight recorder** — in-RAM ring buffer of ~8 min of per-second GPS+RF samples. Dumps over USB on the rising edge of host reconnection, so untethered/battery runs can be reviewed after the board returns to a desk.
- **Host-side unit tests** for the fusion math (`test/` directory, doctest-based, no IDF required).

## Build + flash

Prereq: ESP-IDF v5.5.x installed (project targets `esp32c5`).

```bash
. ~/esp/esp-idf-v5.5/export.sh     # or wherever your IDF lives
./tools/flash monitor              # build + flash + idf.py monitor
```

Env overrides: `ESPPORT=/dev/cu.usbmodemXXXX`, `ESPBAUD=921600`, `LODESTAR_AUTO=1` (skip the flash prompts).

Flashing is interactive — see the Gotchas section.

## Host-side tests

The fusion math in `main/fusion/attitude.{hpp,cpp}` has no IDF or Arduino dependencies, so it builds and runs on the host against a standalone CMake project in `test/`:

```bash
cmake -S test -B test/build
cmake --build test/build
ctest --test-dir test/build --output-on-failure
```

Covers quaternion-to-Euler conversion, magnetometer calibration transforms, and Madgwick convergence on synthetic static inputs. Runs in well under a second. Also runs on every push/PR via `.github/workflows/test.yml`.

## Directory layout

```
CMakeLists.txt, sdkconfig.defaults*, partitions.csv    IDF project top-level
components/                                            vendored SparkFun libs (git submodules)
  sparkfun_icm20948/                                     IMU driver
  sparkfun_ublox_gnss_v3/                                GPS driver
main/
  CMakeLists.txt, idf_component.yml                    arduino-esp32 pulled via component registry
  main.cpp                                             app_main; spawns the sensor tasks
  board/
    pins.hpp                                           single source of truth for GPIOs
    mag_cal.hpp                                        magnetometer calibration (identity today)
  sys/
    i2c_bus.{hpp,cpp}                                  Qwiic bus init + scanner
    flight_log.{hpp,cpp}                               in-RAM ring buffer for untethered runs
  sensors/
    imu.{hpp,cpp}                                      ICM-20948; runs fusion per sample
    gnss.{hpp,cpp}                                     MAX-M10S
    battery.{hpp,cpp}                                  MAX17048
  fusion/
    attitude.{hpp,cpp}                                 Madgwick MARG filter (pure C++, no IDF deps)
test/                                                  host-side CMake project, doctest-based
tools/flash                                            flash wrapper (see Gotchas)
```

Sensor drivers are intentionally narrow C++ interfaces; the SparkFun-library-backed implementations live entirely inside their `.cpp` files. When PLAN.md phase 2 swaps in native IDF drivers, only those `.cpp` files change. The fusion module is deliberately kept free of IDF dependencies so it's exercised by the host test suite, not just integration testing on the bench.

## Gotchas (Thing Plus ESP32-C5 specific)

### Flashing requires the BOOT+RESET dance

The board has no USB-UART bridge — USB goes straight to the chip's native USB-Serial/JTAG. `esptool` v4.12 on macOS can't drive the C5's USB-level reset reliably, so `./tools/flash` prompts twice per cycle:

1. Put board in download mode: hold BOOT, press RESET, release BOOT.
2. Flash.
3. Press RESET once to boot the newly-flashed app.
4. Monitor.

When esptool catches up to C5 USB-reset support, flip `--before no_reset --after no_reset` back to `--before usb_reset --after hard_reset` in `tools/flash` and delete the prompts.

### 2-second boot delay

`app_main` waits 2 s before anything else so `idf.py monitor` has time to reopen the TTY after the USB peripheral re-enumerates on reset. Without it the entire boot log (banner, I²C scan, sensor startup) gets silently dropped by the VFS driver. Untethered boots pay the same 2 s; irrelevant alongside GPS cold TTFF.

### Office RF interference can kill GPS

If `UBX-MON-RF` reports `magI`/`magQ` > ~200 with `agcCnt` pinned low, the GPS front-end is saturated by nearby interference and will never acquire a fix. This is the same failure mode the earlier Rust prototype hit and is called out as a known issue in PLAN.md. Diagnosis procedure:

1. Flash and monitor at the desk. Note the initial MON-RF line.
2. Move the rig (or just the antenna on long coax) to a quiet RF environment.
3. For untethered runs, keep the board powered via JST LiPo so the flight recorder survives the USB hot-plug on return.
4. Plug USB back in at the desk; the flight recorder dumps the session history automatically.

Healthy MON-RF reference ranges: `magI/magQ ≈ 100–160`, `agcCnt ≈ 500–4000`, `noisePerMS ≈ 40–100`, `antStatus=OK`, `antPower=ON`.

## Next

Goal 5 (MCPWM servo + ESC drive) is next in PLAN.md but needs hardware that isn't yet on hand. Practical follow-ups in the meantime: a magnetometer calibration routine so `yaw` becomes a real magnetic heading instead of a stable-but-offset angle, or starting on Wi-Fi telemetry (goal 7) so bench sessions don't have to be USB-tethered.
