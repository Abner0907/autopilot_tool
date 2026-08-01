# autopilot_tools

Qt5 desktop app that reads MAVLink telemetry over serial or UDP and shows a live
red/green status panel for `HIGHRES_IMU` freshness.

Tracked groups (indicator turns red if no new value observed for > 1s):
- `HIGHRES_IMU` message reception
- Accel: `xacc`, `yacc`, `zacc`
- Gyro: `xgyro`, `ygyro`, `zgyro`
- Mag: `xmag`, `ymag`, `zmag`
- `pressure_alt`
- `DISTANCE_SENSOR.current_distance` — green while a *valid* reading (not
  `65535`/`UINT16_MAX`, MAVLink's out-of-range sentinel) keeps arriving;
  red immediately on an invalid reading or after 1s of silence. Judged by
  "did we just get a valid reading", not "did the value change", since
  `current_distance` often holds steady while looking at the same object.
- `BATTERY_STATUS.fault_bitmask` (Battery Lock) — green while
  `fault_bitmask == 1` keeps being reported; red immediately for any other
  value (e.g. `5`) or after 1s of silence.

Each row also shows the current value next to its indicator: the vector
norm (`sqrt(x^2+y^2+z^2)`) for Accel/Gyro/Mag, or the raw scalar itself for
`pressure_alt`/`current_distance`/`fault_bitmask`. This keeps showing the
last received value even while its indicator is stale/red.

For Accel/Gyro/Mag/`pressure_alt`, the standard deviation of that value
over the last 1s is also shown. If it exceeds 0.2, the indicator turns
**yellow** instead of green (still red if stale) to flag an unstable
reading.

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

## Motor test

Below the parameters, a motor test panel sends `MAV_CMD_DO_MOTOR_TEST` for
each motor:
- One slider per motor (1-4), each showing 1100-1900 PWM, sends a test
  command for just that motor when released (not on every tick while
  dragging - see below).
- An "All motors" slider drives all 4 sliders/motors together to the same
  value.
- **Stop All** snaps every slider back to 1100 and sends an explicit stop
  to every motor.
- Since the vehicle only holds a motor test throttle for a few seconds, any
  motor left above idle (1100) is resent automatically once per second so
  it keeps running until you move its slider back down or hit Stop All.
- The panel is disabled until the vehicle's first `HEARTBEAT` is seen.

On the wire, the slider's 1100-1900 range is mapped to 0-100% and sent as
`MOTOR_TEST_THROTTLE_PERCENT` with `param5`/`param7` left at 0 - matching
`quick_test_motor`/`send_motor_test_command` in `mavftp_gui.py`, the
known-working reference for this vehicle. `MOTOR_TEST_THROTTLE_PWM`
combined with a non-default motor-test-order parameter (as QGC's
`MotorComponent` sends) was rejected by this firmware. A slider at 1100
(idle) sends an explicit stop (`MavlinkReceiver::stopMotor`, 0%/0s timeout)
rather than routing through the percent formula, which would otherwise
send a nonzero throttle at the "idle" position.

Sliders only send when released, not on every intermediate tick while
being dragged (the label still updates live) - sending continuously while
dragging was flooding the link with commands, starving the incoming
telemetry stream and desyncing the MAVLink parser, which showed up as
every status LED going red while a motor was being adjusted.

**Safety switch:** as in QGC's `MotorComponent.qml` and `mavftp_gui.py`'s
motor safety checkbox, the sliders are locked out behind a **"Propellers
are removed - Enable motor sliders"** checkbox that starts unchecked - no
slider sends anything until it's checked. Unchecking it (or **Stop All**)
immediately snaps every slider back to 1100 and sends an explicit stop to
the vehicle.

## CI

GitHub Actions (`.github/workflows/build.yml`) builds both an Ubuntu and a
Windows binary on every push/PR.

## Third-party

`third_party/mavlink` contains the generated MAVLink C headers (`common`,
`standard`, `minimal` dialects), vendored for offline builds.
