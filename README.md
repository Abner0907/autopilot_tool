# autopilot_tools

Qt5 desktop app that reads MAVLink telemetry over serial or UDP and shows a live
red/green status panel for `HIGHRES_IMU` freshness.

Tracked groups (indicator turns red if no new value observed for > 1s):
- `HIGHRES_IMU` message reception
- Accel: `xacc`, `yacc`, `zacc`
- Gyro: `xgyro`, `ygyro`, `zgyro`
- Mag: `xmag`, `ymag`, `zmag`
- `pressure_alt`
- `DISTANCE_SENSOR.current_distance`

## Build (Ubuntu)

```sh
sudo apt-get install qtbase5-dev qtbase5-dev-tools libqt5serialport5-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
```

## Run

```sh
./build/mavlink_monitor --serial /dev/ttyUSB0 --baud 57600
./build/mavlink_monitor --udp-port 14550
```

## CI

GitHub Actions (`.github/workflows/build.yml`) builds both an Ubuntu and a
Windows binary on every push/PR.

## Third-party

`third_party/mavlink` contains the generated MAVLink C headers (`common`,
`standard`, `minimal` dialects), vendored for offline builds.
