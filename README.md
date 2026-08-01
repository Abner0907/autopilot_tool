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
./build/mavlink_monitor
```

On launch, a dialog lets you choose Serial (port + baud rate) or UDP
(listen port) and connect. The main window then shows the freshness panel.

## Parameters

Below the freshness panel, one row per parameter lets you read and set
values on the connected vehicle: `COM_STEAL_MODE` and `LED_STROB_EN`.
- Each row is an editable combo box: known enum values (e.g. "0: Disabled")
  are offered as a dropdown, but you can also type any custom integer.
- **Refresh** sends `PARAM_REQUEST_READ` and shows the value once
  `PARAM_VALUE` comes back.
- **Set** sends `PARAM_SET` with the selected/typed value.
- All rows are auto-refreshed once the vehicle's first `HEARTBEAT` is seen.
- Non-float parameter values are bit-packed into the wire float per
  `mavlink_param_union_t` (matching PX4/ArduPilot/QGC), not numerically
  cast — required for `PARAM_SET`/`PARAM_VALUE` to round-trip correctly.

## CI

GitHub Actions (`.github/workflows/build.yml`) builds both an Ubuntu and a
Windows binary on every push/PR.

## Third-party

`third_party/mavlink` contains the generated MAVLink C headers (`common`,
`standard`, `minimal` dialects), vendored for offline builds.
