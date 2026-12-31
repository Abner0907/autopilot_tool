# Athena

Qt5 desktop app that reads MAVLink telemetry over serial or UDP and shows a live
red/green status panel for `HIGHRES_IMU` freshness.

`MavlinkReceiver` sends its own `HEARTBEAT` (type `MAV_TYPE_GCS`) immediately
on connect and every second after, like QGroundControl does. Some
autopilots - PX4 included - throttle or withhold certain streams (notably
`STATUSTEXT`) until they've seen a GCS heartbeat, so without this the app
could receive normal telemetry but never see status text messages.

A small artificial-horizon icon in the top-right corner shows the
vehicle's current attitude (roll/pitch) from the `ATTITUDE` message,
rotating/shifting live as it updates. Heading (yaw) is shown as a red "N"
marker that swings around the ring (like a mini compass rose) plus a
numeric "HDG" readout underneath.

The top-left corner shows **"Firmware Version: major.minor.patch"**,
from `AUTOPILOT_VERSION.flight_custom_version[2]/[1]/[0]` - PX4's custom
version bytes, matching the "Custom Fw. Ver." row in QGC/FlyDynamics3's
`AirframeComponentSummary.qml`. Requested automatically each time a
vehicle is discovered (its first `HEARTBEAT`) via
`MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES`; shows "--" until the reply
arrives.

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

## Offline flight reports

With the desktop app built, run one log per command. The destination must be
a new PDF path or a new directory under an existing parent. On headless Linux use the Qt
offscreen platform.

```sh
QT_QPA_PLATFORM=offscreen ./build/AthenaReport flight.ulg flight-review.pdf
python3 tools/test_log_report.py
```

The command uses the same analyzers as the viewer and runs independently
of the desktop interface. It supports ULog and DataFlash. Encrypted logs that
require a custom password must be opened in the viewer.

The viewer PDF export and the command above produce one complete English PDF.
The opening review, subsystem measurements, charts, analysis matrix, event
timeline and recorder extracts share one contents page and PDF bookmarks.
The command adds the source hash. For an optional multi-format export, pass
a new directory name instead of a PDF path to get `report.pdf`,
`report.docx` and `analysis.json`.
The English edition replaces fields containing unsupported characters,
including Chinese recorder text and filenames, with English omission markers.
Keep the original log for a complete record.
A warning or critical assessment is a successful export.
The bundle contains recorder text and hardware identifiers. Review it before
sharing.

JSON schema 1 includes the original file SHA-256, UTC generation time,
analysis version, assessed sections, formatted metrics and tables, findings
and timestamped timeline entries. The numeric section ID is internal.
Use finding IDs to join evidence within one report. Use the source hash and
analysis version when comparing runs. Time is in seconds from the earliest
recorded topic sample, consistent with the viewer.

Generic limits are intended for engineering review. Check the coverage table,
flight interval source and recorder messages before interpreting findings.
A recorded mode change alone cannot establish the cause of a return or its
success. Aircraft-specific limits and operational approval require independent
validation.

## Build

Builds on Ubuntu/Linux, Windows, macOS, and Android (Qt 6).

### Ubuntu

```sh
sudo apt-get install qtbase5-dev qtbase5-dev-tools libqt5serialport5-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
```

### macOS

```sh
brew install qt@5
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$(brew --prefix qt@5)"
cmake --build build -j$(sysctl -n hw.ncpu)
```

### Windows

Install Qt 6 with SerialPort and CMake. CI uses Qt 6.6.1 for MSVC x64.
Run these commands in a Qt-enabled command prompt.

```bat
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

### Android

Use Qt 6.6.1 for Android (`android_arm64_v8a`), Android SDK platform 34, and
Android NDK r25b (`25.2.9519653`). Configure with the Android Qt kit's
`qt-cmake` wrapper, then build its `apk` target:

```sh
<Qt>/6.6.1/android_arm64_v8a/bin/qt-cmake -S . -B build-android -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build-android --target apk --parallel
```

The resulting debug APK is under `build-android/android-build/`. It supports
the UDP connection mode; serial-port availability depends on the Android
device and its USB permissions.

## Run

```sh
./build/Athena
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

On the right side of the window, a motor test panel sends
`MAV_CMD_DO_MOTOR_TEST` for each motor:
- One slider per motor (1-4), each showing 1100-1900 PWM.
- An "All motors" slider drives all 4 sliders/motors together to the same
  value.
- **Stop All** snaps every slider back to 1100 and sends an explicit stop
  to every motor.
- Since the vehicle only holds a motor test throttle for a few seconds, any
  motor left above idle (1100) is resent automatically once per second so
  it keeps running until you move its slider back down or hit Stop All.
- The panel is disabled until the vehicle's first `HEARTBEAT` is seen.
- Each motor row shows that motor's live RPM (`ESC_STATUS.rpm[4]`, ESCs
  indexed in motor order) and, at the head of the row right after "Motor
  N", that ESC's firmware version from the `ESC_0_VER`..`ESC_3_VER`
  parameters (requested automatically once the vehicle is discovered).

On the wire, the slider's 1100-1900 range is mapped to 0-100% and sent as
`MOTOR_TEST_THROTTLE_PERCENT` with `param5`/`param7` left at 0 - matching
`quick_test_motor`/`send_motor_test_command` in `mavftp_gui.py`, the
known-working reference for this vehicle. `MOTOR_TEST_THROTTLE_PWM`
combined with a non-default motor-test-order parameter (as QGC's
`MotorComponent` sends) was rejected by this firmware. A slider at 1100
(idle) sends an explicit stop (`MavlinkReceiver::stopMotor`, 0%/0s timeout)
rather than routing through the percent formula, which would otherwise
send a nonzero throttle at the "idle" position.

While a slider is being dragged, commands are rate-limited to at most one
every 200ms (plus one final send on release), instead of one per pixel of
drag or none at all until release: sending on every intermediate tick was
flooding the link and desyncing the MAVLink parser (all status LEDs going
red), but only sending on release meant the motor never visibly responded
while a slider was actively being moved.

Whenever more than one motor is commanded at once (the "All motors"
slider, Stop All, or the periodic resend), each motor's command is
staggered by 20ms rather than sent back-to-back in the same tick - sending
all 4 simultaneously was overwhelming the link/parser on the vehicle side
so only the first motor's command reliably landed, same as
`mavftp_gui.py`'s `test_all_motors`/`stop_all_motors`, which stagger with
`time.sleep(0.02)` between each motor for the same reason.

**Safety switch:** as in QGC's `MotorComponent.qml` and `mavftp_gui.py`'s
motor safety checkbox, the sliders are locked out behind a **"Propellers
are removed - Enable motor sliders"** checkbox that starts unchecked - no
slider sends anything until it's checked. Unchecking it (or **Stop All**)
immediately snaps every slider back to 1100 and sends an explicit stop to
the vehicle.

## Status text log

The bottom of the window is a scrolling log of every `STATUSTEXT`
message the vehicle sends: `mavlink_statustext_t.text`, timestamped and
labeled/color-coded by `severity` (`MAV_SEVERITY`, an RFC-5424 log level -
Emergency/Alert/Critical/Error/Warning/Notice/Informational/Debug).
Colors are bucketed the same way as `UASMessageHandler::handleTextMessage`
in FlyDynamics3/QGC: red for Emergency/Alert/Critical/Error, orange for
Notice/Warning, grey for Info/Debug. Chunked `STATUSTEXT` messages (text
split across multiple messages sharing a non-zero `id`, reassembled in
`chunk_seq` order) are joined into a single line before display - missing
chunks are shown as `...` - mirroring
`Vehicle::_handleStatusText`/`_chunkedStatusTextCompleted` in
FlyDynamics3/QGC.

## MAVLink console

To the left of the status text log is a shell console over MAVLink
`SERIAL_CONTROL` (device `SERIAL_CONTROL_DEV_SHELL`), matching
`MAVLinkConsoleController`/`MAVLinkConsolePage.qml` in FlyDynamics3/QGC:
type a command in the input box and press Enter to send it (with flags
`EXCLUSIVE | RESPOND | MULTI`, chunked into
`MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN`-sized pieces); output is
appended to the log above as it streams back. Up/Down arrows in the input
box recall command history. The input is disabled until the vehicle's
first `HEARTBEAT` is seen.

This is a lightweight port, not a full terminal emulator: ANSI escape
codes are stripped rather than interpreted (no cursor-addressed redraw),
unlike `MAVLinkConsoleController`'s ANSI state machine in FlyDynamics3/QGC.

Below the input box, a grid of one-click NSH commands mirrors
`mavftp_gui.py`'s "Quick Commands" row (also disabled until the vehicle is
discovered):

| Button | Command |
| --- | --- |
| Bootloader Update | `bl_update /etc/extras/bootloader.bin` |
| Parameter Reset | `param reset_all` |
| ESC ID Config | `tap_esc stop`, then (2s later) `tap_esc_config identify -d /dev/ttyS4 -n 4` |
| ESC Version | `tap_esc stop`, then (2s later) `tap_esc_config log_versions -d /dev/ttyS4 -n 4` |
| ESC Update | `tap_esc stop`, then (2s later) `tap_esc_config upload SDCARD -d /dev/ttyS4 -n 4` |
| ESC Stop | `tap_esc stop` |
| Ver All | `ver all` |
| Dmesg | `dmesg` |
| Sensors Status | `sensors status` |
| Gps Status | `gps status` |
| Sdcard Speeds | `sd_bench -r 10` |
| Check Memory | `df -h` |
| Px4io Status | `px4io status` |

The 2-step ESC buttons match `update_esc_sequence`/`check_version_sequence`/
`esc_id_config_sequence` in `mavftp_gui.py`: the ESC bus needs to be
stopped before `tap_esc_config` can use it, and the 2s gap gives it time
to actually stop. The button disables itself for the duration of the
sequence and re-enables once the follow-up command is sent; "[tool] Step
N: ..." lines mark each step in the output log (these are local status
messages, not vehicle output).

## MAVLink Inspector

The plot panes render through the same path as the ULog viewer's plots
(`app/src/plot_render.h`), so both behave like PlotJuggler: min/max
decimation rather than one polyline point per sample, a width-1 cosmetic
pen and no antialiasing on dense curves (both of which keep Qt on its
fast raster path), and "nice" 1/2/5 axis ticks. Right-clicking a plot
offers the same **Line Style** set as PlotJuggler
(`PlotWidgetBase::CurveStyle`) - Lines, Dots, Lines and Dots, Sticks,
Steps - plus the rolling **Time Window** length.

Curves are assigned to plots by **dragging fields from the table onto the
plot you want them on**, the way PlotJuggler does it, rather than by a
per-row "target plot" selector. Select one or more numeric fields, drag
them onto any plot pane, and they start graphing there; the same field
can be dropped onto several plots at once. Curves come off again through
the plot's right-click menu (**Remove Curve** / **Remove All Curves**).

The "MAVLink Inspector..." button in the top row opens a separate window
for browsing *any* MAVLink message type and plotting its numeric fields
live, modeled on `MAVLinkInspectorController`/`QGCMAVLinkMessage` in
FlyDynamics3/QGC and PlotJuggler's live-timeseries plotting - but
self-contained (no QtCharts/PlotJuggler dependency, no per-message code):
- **Left**: every message type seen so far, with its live update rate in
  Hz (an exponential moving average refreshed once a second, matching
  `QGCMAVLinkMessage::updateFreq`).
- **Middle**: the selected message's fields and current values, decoded
  generically via `mavlink_get_message_info()` reflection - the same
  technique `QGCMAVLinkMessage::_updateFields` uses to read a field's
  value straight out of the message's payload buffer at its `wire_offset`,
  without needing a `mavlink_msg_..._decode()` call for every message
  type. Numeric array fields are expanded into `name[0]`, `name[1]`, ...
  Check a numeric field's box to plot it, and use its **Target Plot**
  dropdown (blue-bordered so it reads as clickable, not just a label) to
  choose which plot panel it goes to.
- **Right**: one or more independent scrolling plot panels (default 30s
  window, auto-scaled Y axis, sampled 5x/second), stacked vertically. The
  blue **+ Add Plot** button is pinned at the top of this column (not
  buried below a possibly-tall stack of plots) and creates another panel;
  each panel has its own **Remove** button (at least one always remains).
  Group fields with different units/scales onto separate plots by picking
  a different one in their Target Plot dropdown - moving a checked
  field's selection live-migrates its series between panels.

The three panels sit in a draggable splitter (default widths roughly
110/130/860px, strongly favoring the plot column) so you can resize any
of them to taste.

The field table fully rebuilds whenever the selected message changes
(tracked by msgid, not just row count - two different messages can
happen to have the same field count) rather than reusing row widgets in
place, so a row's Target Plot dropdown never ends up silently bound to a
stale field from a previously-selected message.

Note on correctness: MAVLink2 trims trailing all-zero bytes from a
message and writes the CRC checksum directly into that trimmed region of
the payload buffer. A field campaign of testing found that reading such a
trimmed field's raw bytes back out (as `QGCMAVLinkMessage::_updateFields`
does, with no such guard) can return checksum bytes instead of the
field's real (implicitly zero) value - so field decoding here checks
`wire_offset + size <= message.len` and reports `0` for anything beyond
that, matching what the generated `mavlink_msg_..._decode()` functions do
safely.

## Parameter Viewer

The "Parameter Viewer..." button opens a read-only window listing every
parameter the vehicle reports - modeled on `mavftp_gui.py`'s "Parameter
Viewer" (`open_parameter_viewer`/`_load_parameters`) and
`ParameterManager.cc` in FlyDynamics3/QGC:
- **Refresh All** sends `PARAM_REQUEST_LIST`; a progress bar and
  "Parameters: N/M" counter track how many of the vehicle's declared
  total have arrived so far (from each `PARAM_VALUE`'s `param_count`).
- Table columns: **Name**, **Value**, **Type**, **Description** -
  sortable by clicking a header, filterable by the search box (matches
  name or description).
- **Search** filters by substring against name or description.

Type handling: the **Value** and **Type** columns always come from the
live `PARAM_VALUE` message's `param_type`, decoded through the same
`mavlink_param_union_t` bit-reinterpretation `MavlinkReceiver` uses
everywhere else in this app - never inferred from the separate
descriptive metadata file. **Description** comes from a vendored copy of
PX4's `parameters.xml` (`resources/parameters.xml`, embedded via Qt
resources at build time - the same file `mavftp_gui.py` parses locally),
looked up by parameter name; parameters not present in that file (e.g.
very new or vendor-specific ones) show a blank description rather than a
guess. These two data sources are kept strictly separate on purpose:
trusting the metadata file's declared type over the wire type was an
earlier mistake in this project.

## Log Download

The "Log Download..." button opens a window for browsing and downloading
the vehicle's onboard binary logs (`.ulg`), over either serial or UDP -
modeled on `LogDownloadController.cc` in FlyDynamics3/QGC and
`mavftp_gui.py`'s Log Download window (`open_log_download`/
`download_logs`):
- **Refresh** sends `LOG_REQUEST_END` (to make sure any previous,
  half-finished log operation on the vehicle is terminated first, per
  `mavftp_gui.py`) then `LOG_REQUEST_LIST`, and populates a table (ID,
  Date, Size, Status) from the resulting `LOG_ENTRY` messages, newest log
  first (entries with an unknown timestamp always sort last).
- Check the logs you want, click **Download Selected...**, and pick a
  save directory. Logs download one at a time as
  `log_<id>_<timestamp>.ulg`.

Downloading follows `mavftp_gui.py`'s windowed-request approach rather
than requesting the whole file in one shot: the file is requested in
32KB chunks (`LOG_REQUEST_DATA`), each chunk's 90-byte bins (the
`LOG_DATA` payload size) are tracked until the chunk is complete, then
the next chunk is requested. If no new data arrives for 2 seconds
(`LOG_DATA` isn't guaranteed reliable or ordered), only the missing
sub-range of the current chunk is re-requested rather than the whole
chunk. **Cancel Download** stops after the current log and deletes its
partial file. While downloading, the Status column shows live progress
as "N% - X.X KB/s", the speed averaged over a ~500ms window (matching
`mavftp_gui.py`'s update interval) rather than jittering per ~90-byte
`LOG_DATA` packet.

## Log Viewer

### MCAP plots

Use **Open without connection → Log Viewer → Open Log File…**. Choose an
MCAP file, select topics and choose publish time (default, falling back to
log time for a zero timestamp) or log time. Files without a channel summary
load all topics. To skip the connection and topic dialogs, run
`./build/Athena recording.mcap` or `./build/Athena --plot recording.mcap`.

Search the Plot tree and double-click or drag fields onto a plot. For
Octopus logs, try `/imu/data/gyro_rads[0]`, `/vio/odom/velocity[2]` or
`/vio/pose/pose/position/x`. Each MCAP opens with empty plots and
video hidden. The tab and split arrangement is preserved. Use **Load Layout**
to explicitly restore a saved selection of curves.
Use Split for separate axes or select X, Y and Z and press **3D Plot**.
Each topic includes `_mcap/sequence` and `_mcap/dt_ms` (signed interval in
file order before sorting by the chosen clock). The first interval is NaN.
The shared plot axis uses seconds relative to the earliest selected sample,
with timestamps stored in microseconds.

Search for `euler` to plot `roll_deg`, `pitch_deg` and `yaw_deg` in degrees
using the ULog convention (intrinsic ZYX). Octopus exposes these under
`/vio/pose/pose/orientation_euler` and `/slam/frontend_stats/vio/q_euler`.
JSON quaternion objects use named components. Four-element `q` and `q_d`
arrays use WXYZ, except Octopus `/slam/frontend_stats/vio/q` which uses
XYZW. Explicit `_xyzw` and `_wxyz` suffixes specify the order. Missing or
zero quaternions produce no angle sample. Raw components remain available.

Log Viewer opens recordings with a missing footer in read-only recovery mode.
**Incomplete** marks the file. See **Info** for skipped tail bytes. Athena
uses complete records only, checks chunk decoding and available chunk CRCs,
and leaves the source file untouched. A missing tail can hide lost samples.
Calibration and batch reports still require a completed file.

The reader streams MCAP v0, including uncompressed, Zstd and LZ4 chunks.
Install `libzstd-dev` and `liblz4-dev` before configuring CMake on Ubuntu
to enable both codecs. Numeric and boolean JSON fields become curves.
Camera image metadata and Octopus stereo HUD counts are plottable.
Other image annotations and non-JSON
encodings (including CDR and Protobuf) have timing only. Check **Info**
for skipped data. Payloads over 8 MiB after image removal, arrays over
64 elements, nesting beyond 16 levels and fields beyond 512 columns per
topic are skipped. Records and decompressed chunks are limited to 256 MiB.
The 64-bit Log Viewer accepts up to 128 million numeric cells per import.
32-bit builds and batch reports retain the 64 million cell limit. Timestamps
and padding for sparse fields count toward the limit. Select fewer topics
if a recording exceeds it.
Run `cmake --build build --target McapTest && ./build/McapTest` to test.

#### VIO Replay (desktop)

Open a complete Octopus MCAP with `/vio/odom` selected and **Sync camera
images** checked. Keep `vio_obs.vobs.zst` (or `vio_obs.vobs`),
`octopus_rig.yaml` and `imu_calibration.yaml` in the same directory. Click
**VIO Replay** in the Log Viewer toolbar. **Stop replay** cancels the
current job without removing completed comparisons.

Athena runs the external `octopus_vio_replay` program in `msckf_slam`
mode. It streams recorded IMU samples and visual observations into the
backend. The camera video is for inspection. Feature detection and
matching are not rerun. Zstd input uses the MCAP build's Zstd support.

Use the arrow beside **VIO Replay → Choose backend…** to select a trusted
executable. Athena remembers that choice. Otherwise it checks the
`ATHENA_VIO_REPLAY` environment variable, the optional CMake setting
`ATHENA_VIO_REPLAY_EXECUTABLE`, the application directory and then PATH.
Use an absolute path for either setting. The backend is built separately.

Each successful run adds a numbered **VIO** group and opens **Compare**.
The following tabs are populated automatically. Optional diagnostics
appear only when both sources provide samples on the same matched frames.

| Tab | Plots |
| --- | --- |
| Compare | XY tracks, horizontal separation, signed Z difference, velocity difference magnitude and wrapped yaw difference |
| Motion | Recorded and replayed X, Y, Z positions and velocities |
| Attitude | Roll, pitch and yaw with wrapped signed differences |
| IMU bias | Three-axis gyroscope (rad/s) and accelerometer (m/s²) biases |
| Filter | Health score, accepted MSCKF features, landmarks and XYZ position standard deviations (m) |

The summary shows the matched frame count, final horizontal separation
and root mean square differences over matched samples. XY and velocity
use the lengths of the 2D and 3D difference vectors respectively.
The update rate and 95th percentile filter time come from the backend's
whole-run report. Click **Peak XY** to seek to the largest horizontal
separation. Switching numbered tabs restores that run's statistics.

Drag additional fields from the tree, including clone counts, ZUPT
and control validity when available. Click a track or time curve to seek, or
use the common play, step and slider controls. Without image indexing
the playhead still drives the plots. Results live in this viewer session
until another log is loaded. The recording is read-only.

Only initialized replay frames with an exact monotonic `stamp_ns` match
to a recorded visual posterior's `input_stamp_ns` are compared. The
recorded row's selected MCAP timestamp places both poses on the video
timeline. Differences use replay minus recorded in the original world
frames, without spatial alignment. A cold start can differ from a running
estimator. These differences measure agreement between the two runs.

Run `cmake --build build --target VioReplayTest && ./build/VioReplayTest`
to test streaming, alignment and failure handling with a mock backend.

#### VIO health

Check **Show VIO health during playback** on import to include the VIO
topics, or toggle **VIO health** next to **Show video** after loading.
Both start off for each file. The panel shares the plot cursor and Play,
seek and speed controls with video. It also works without image indexing.
If you imported only unrelated topics, reopen with the health option checked.

- The panel uses the last sample at or before the playhead. Odometry
  and stereo annotations expire after 100 ms, frontend stats after 1.5 s.
  These are display limits for Octopus logs. A stale odometry stream
  clears the score and control state even when stats keep arriving.
- Score, flags and output validity come from `/vio/odom`. **Healthy**
  uses a recorded boolean if present. **Yes (derived)** requires an
  initialized, valid estimate and control with original reference, no IMU
  coast, score ≥ 70 and zero flags. Reported quarantine, calibration shift
  or loss of tracking overrides this derived result. Missing inputs may
  leave the result blank. This is a replay aid, not a control signal.
- **Frame** uses the Octopus HUD in `/stereo0/annotations` and
  `/stereo1/annotations`. **Stats** indicates fallback to
  `/slam/frontend_stats`. Quarantine and keypoint counts always use
  frontend statistics. Their age is in the Filter header.
- Position covariance shows recorded XYZ standard deviations and their
  squares. The off-diagonal entries cannot be inferred. ESKF, IEKF and
  FEJ require explicit enable fields in odometry or frontend `vio`, such
  as `fej_enabled`, `fej/enabled` or `use_fej`. **Not logged** means the
  loaded fields provide no switch state.

#### Properties → Continuity

Opening an MCAP keeps **Plot** empty and **Properties** hidden. Left-click
the loaded file name ten times to open the IMU and camera summary. Each
new MCAP starts with the tab hidden and the click count reset.
Continuity checks the entire recording in file order,
including unchecked sensor topics, independently of video playback. It
uses the Octopus JSON fields on `/imu/data` and `/camN/image`. Non-JSON
camera topics only have recorder timing and sequence information.

- Choose **IMU**, **All cameras** or a CSI stream. Click an event to zoom
  to its interval. Use the mouse wheel, **Longest gap** and **Full range**
  to navigate. **Events CSV** exports all events for the selected streams.
  **Save PNG** exports the current chart range.
- Times are relative to the earliest MCAP log timestamp, independently
  of the Plot time axis. An interval uses two valid `mono_ns` values or
  falls back to two log timestamps. The IMU period is the median positive
  interval. Cameras use 30 Hz. A gap exceeds 1.5 periods. A short interval
  is less than half a period.
- Camera sequence priority is DMA FSYNC, pulse ID, frame sequence, then
  recorder sequence. One source is used per camera. Missing IDs may
  overlap estimated time slots. Recorder IDs cannot prove sensor delivery.
  Camera coverage is compared with other cameras, excluding IMU pre-roll.
- IMU checks include invalid axes, the ICM 0x6868 pattern and runs of at
  least 40 identical six-axis samples. The check does not decode pixels.
  Above 2 million sensor messages or 256 sensor streams the page reports
  the limit instead of displaying partial results.

#### Synchronized cameras

Leave **Sync camera images** checked to index the JSON
`foxglove.CompressedImage` streams (JPEG and PNG), even when selecting
only numeric topics such as `/imu/data`. Use **Show video** above the plots
to toggle the panel, or **Hide video** beside the playback controls to
pause and close it. Reopening the panel keeps the current time and camera
selection within a recording. Drag the horizontal divider to adjust the panel height.

- Hover over a time plot to preview. Click to pin the red marker and pause.
  Enable **Follow hover** to resume previewing. Rectangle zoom and Ctrl-pan
  still work. XY plots have no time axis and cannot seek the cameras.
- Select the camera grid, a pair, an individual image or a stereo match
  stream. Double-click a tile for a larger view, then double-click to return.
- Use Play, speed, the slider or the seconds input to move the plot marker.
  The step buttons use the first displayed camera’s actual timestamps.
  The player can skip frames to keep up with the requested speed.
- Each header shows the MCAP sequence number and the signed frame time
  minus the marker time. The nearest frame is chosen independently for
  each topic on the same publish/log clock as the plots. A gap over 50 ms
  shows a missing-frame message. This does not estimate exposure times
  or correct hardware clock offsets.

Keep the MCAP file available during playback. Images are read on demand
from file offsets or cached chunks (32 MiB cache), with a 32 MiB payload
and 32 megapixel limit per image. The index is capped at four million frames.

### ULog

The "Log Viewer" button opens a window for browsing and plotting a
`.ulg` file already on disk (typically one just fetched via Log
Download...). Parsing is done by `app/src/ulog_parser.{h,cpp}`, a port of
PlotJuggler's `DataLoadULog` plugin
(FORMAT/ADD_LOGGED_MSG/DATA/PARAMETER/INFO/LOGGING messages).

**Open .ulg File...** parses the file fully into memory. Three tabs:

- **Plot** - modeled on PlotJuggler:
  - A searchable tree of every logged field on the left (filter by topic
    or field name; multi-instance topics keep their `.00`/`.01` suffix).
    Topics carrying a `q`/`q_d` quaternion also expose derived
    `q_euler/roll_deg`, `pitch_deg` and `yaw_deg` curves - the same
    convenience `addEulerAngleData()` provides in PlotJuggler's
    `DataLoadULog`, since Euler angles are far more readable than raw
    quaternion components.
  - **Drag** curves onto any plot, or **double-click** to send them to
    the highlighted plot.
  - **Tiled plots**: split any plot horizontally or vertically (toolbar
    or right-click) and close them again, building an arbitrary layout of
    nested panes.
  - **Shared time axis**: zooming or panning any plot moves every plot,
    so all panes always show the same time window.
  - **Shared time tracker**: hovering shows a cursor line plus each
    curve's value at that instant, on every plot at once.
  - Mouse: wheel = zoom about the cursor, drag = pan, Ctrl+drag = zoom to
    a rectangle, double-click = zoom to fit. Y auto-scales to whatever is
    inside the visible time window.
  - **Multiple plot tabs** (PlotJuggler's `TabbedPlotWidget`): "+" adds a
    tab, each tab holds its own independently-tiled grid, tabs can be
    closed, reordered, and renamed by double-clicking them.
  - **XY plots**: select exactly two curves and drag them with the
    **right** mouse button to plot one against the other (first = X axis,
    second = Y axis) - PlotJuggler's `new_XY_axis` gesture. The two
    signals are paired by nearest timestamp, since they are usually
    logged at different rates. XY plots are excluded from the shared time
    axis and tracker, whose X axis is a value rather than a time.
  - **Line style** (right-click → Line Style): Lines, Dots, Lines and
    Dots, Sticks, Steps - the same set as `PlotWidgetBase::CurveStyle`.
    On a decimated curve the dot overlay is skipped, since at that
    density it would be a solid smear.
  - **Apply filter to data...** (right-click): First Derivative, Integral,
    Moving Average/RMS/Variance, Scale/Offset, Absolute Value and Outlier
    Removal, ported from `plotjuggler_app/transforms/`. The unfiltered
    data is retained, so a filter can be changed or reset to None.
  - **Save/Load Layout**: writes the tabs, tiling, curves, line styles,
    filters and view ranges to a JSON file and restores them
    (PlotJuggler's `buttonSaveLayout`/`buttonLoadLayout`, which use XML -
    JSON here avoids a dependency on the Qt XML module). Curve names are
    resolved against whatever log is currently open, so a layout can be
    reused across flights; names absent from the new log are skipped.
- **Trajectory** - the flight path drawn over a map, built from
  `vehicle_gps_position`. Only fixes with `fix_type >= 3` (a 3D fix) are
  used; anything below that has no trustworthy position, and "valid"
  fixes sitting at exactly 0/0 (an uninitialised receiver) are dropped
  too. The header shows the kept/rejected counts, ground distance and
  altitude range; the start and end of the track are marked green and
  red. Drag to pan, wheel to zoom, **Zoom to Track** to reframe.

  The **Map** selector offers Google (Hybrid/Normal/Satellite) and AMap /
  Gaode (Hybrid/Normal/Satellite) - the same tile sources
  `mavftp_gui.py`'s map view uses. Tiles are ordinary XYZ raster requests
  through `QNetworkAccessManager`, so this needs no QtWebEngine, no map
  SDK and no API key, and the widget is painted with `QPainter` like the
  rest of the app. With no network the track still renders over an empty
  tile grid.

  One correctness detail: Google serves WGS-84 tiles while AMap serves
  **GCJ-02** ("Mars coordinates"). PX4 logs WGS-84, so the track is run
  through a WGS-84 → GCJ-02 shift when an AMap source is selected -
  without it the path sits a few hundred metres off the roads inside
  China (~556 m in Beijing). Outside China GCJ-02 equals WGS-84 and the
  conversion is a no-op.
- **Info** - the file's `INFO` key/value properties (build tag, hardware
  and firmware version, vehicle UUID, ...).
- **Message Logs** - the `LOGGING` messages recorded during the flight
  (timestamp, syslog level, text), with a search box.

### Plot performance

Real flight logs contain hundreds of thousands of samples per topic, and
drawing one polyline point per sample is what made an earlier version of
this view unusably slow. `ULogPlotWidget` uses the same approach that
keeps PlotJuggler responsive - Qwt's `FilterPointsAggressive`, here
reimplemented directly as **min/max decimation**: for each horizontal
pixel column only the minimum and maximum value are drawn, bounding the
work by plot width rather than sample count. Because both extremes are
kept, even a single-sample spike among hundreds of thousands of points
still shows up (unlike naive subsampling).

Two further details matter as much as the decimation itself: the
decimated polylines are **cached** and only rebuilt when the view or
canvas actually changes (moving the time tracker repaints every plot on
every mouse move), and dense curves are drawn with a **1px cosmetic pen**
and antialiasing off, which keeps Qt on its fast raster path. Together
these took a 6-curve / 700k-sample view from ~46 ms to ~1.4 ms per frame.

## VIO Calibration

Athena hides **VIO Calibration** and the MCAP **Calibrate…** shortcut
until the top-right version badge is clicked ten times in succession and
the password is accepted. Unlocking lasts until Athena exits. A directly
opened MCAP has its own version badge. The standalone AthenaCalibration
executable remains independent. The same unlock is required when starting
offline with `build/Athena --calibrate [file.mcap]`.
A session directory containing one MCAP also works. Opening the workspace
does not connect to a vehicle. It has its own window, log and worker.
Log Viewer keeps its current plots, playback position and visibility settings.

The desktop build adds a sibling executable, **AthenaCalibration**, when
Eigen3, yaml-cpp, nlohmann_json, Qt Widgets and OpenCV 4.6 (contrib aruco) or 4.7+ (objdetect)
are available. Disable it with `-DATHENA_ENABLE_VIO_CALIBRATION=OFF`.
Mobile builds omit it. Athena and Log Viewer do not link the calibration
solver. The standalone build needs neither the flight application nor a device.

```sh
cmake -S calibration -B build-calibration -DCMAKE_BUILD_TYPE=Release
cmake --build build-calibration --target AthenaCalibration --parallel 4
build-calibration/AthenaCalibration [recording.mcap]
```

The executable includes the solver, detector, reports and preset resources.
It starts a copy of itself for isolated, cancellable work. No Python runtime,
solver checkout, code generator or external calibration installation is used.
Keep the executable name. Install the native shared libraries and Qt plugins
(including offscreen for workers) on the destination. The GCC and Clang x86-64 builds
use the original solver's x86-64-v3 CPU target. See [native engine](calibration/README.md).

1. **Continuity** opens first. Browse to a recording or folder and check the
   streams, gaps and sequence events. The default chart reuses Athena's MCAP
   parser. **Timing tools** contains thresholds, CSV/PNG exports and Log Viewer.
   Use **Scan quality windows** beside the CSI selector. Check each proposed
   interval and select **Apply windows** once. **Review windows** reopens
   the last scan. Use **Options** for a fresh scan or a joint-only scan.
2. **IMU Allan** uses its own stationary MCAP. Select the IMU topic, plot
   and inflation factors. Analyze writes a PNG. Save calibration also
   requests the selected YAML outputs and prompts before writing them.
   Motion prevents noise calibration writes. Use a long stationary recording.
3. **Stereo cameras** supports per-camera models, corner preview, window
   scans, inspection of shared support, standalone calibration and
   **Run stereo + IMU**. Scan on load applies when loading from either
   calibration tab. The combined run scans missing windows automatically.
   DMA stereo and joint intervals can differ. Windows use seconds relative
   to MCAP start. After scanning, drag the edges on either stage's chart
   or edit From and To directly. Reset clears that stage's endpoints for a
   standalone whole-recording run. **Results** groups diagnostics and reports.
4. **Camera-IMU** accepts a stereo result or an external chain. Verify the
   IMU YAML, time estimation and stereo refinement settings before running.
   The two stages share the recording, slots, target, output prefix, pixel
   sigma, tolerance and reporting options. Sampling rates are separate.
   Only fresh results that pass the quality gates advance to the next step.
   Diagnostics reads the solver audit and checks its digest. Quality warnings
   remain in the log. Change the output name to keep multiple runs.
5. **Apply to config** accepts a single chain or two disjoint stereo
   Camera-IMU chains. Check the first chain's slot order. Use **New or existing**
   to choose a YAML path. **Review and save** checks the proposal before
   creating or updating the rig. Partial rigs are drafts. Import both pairs
   to complete a fresh rig. See [rig import](calibration/README.md#rig-import).
   No calibration run deploys anything. A quality override cannot override
   a mixed clock or mismatched camera identities.
6. **Rig 3D View** uses the selected rig YAML and RFU body axes. The camera
   centres and rotations come from the transforms. Housings and the mounting
   plate are schematic. Drag to orbit, right-drag to pan and scroll to zoom.
   Select a camera for mounting angles, lens, relative pair and IMU geometry.
   Coverage uses the calibrated lens models sampled on a 0.5 degree sphere.

7. **Setup** groups the AprilGrid, output folder, sampling options and presets. Save paths to retain custom target,
   IMU and rig YAML selections.

Use Ctrl+1 through Ctrl+7 to switch tabs. Stop cancels active computation.
A stopped solver may leave partial files. Re-run before using a result.
The default result directory is `<recording stem>_athena` beside the MCAP.
A verified detection cache is reused only for matching inputs.

### Regression with Octopus CSI01 and CSI23

The opt-in test runs the same Qt job as the desktop window. Supply two
moving AprilGrid recordings, a rig with two stereo pairs and an existing
output parent. It uses a new subdirectory and a copy of the rig. The test
checks timing, midpoint detections, independent windows, solver gates, PDFs,
diagnostics, CSV/PNG exports, motion rejection and configuration import.

```sh
cmake --build build --target CalibrationTest --parallel
build/CalibrationTest ./calibration /path/to/csi01.mcap /path/to/csi23.mcap /tmp
```

Append `01` or `23` to run one pair and its single-pair import separately.

## CI

GitHub Actions (`.github/workflows/build.yml`) builds Ubuntu, Windows, macOS,
and Android debug APKs on pushes to master, version tags, and pull requests.

Windows CI builds only Qt 6 and requires VIO Calibration. Extract the
entire `Athena-<version>-windows.zip` archive (for example,
`Athena-v1.66.005-windows.zip`) before launching Athena.
Keep AthenaCalibration.exe, the DLLs and the
platforms folder beside Athena.exe. CI builds the native dependencies
from the pinned vcpkg revision and the manifest in .github/windows,
tests the ten-click dialog, then runs the worker from the extracted ZIP
with development paths removed. For a strict local build with Qt Test,
pass `-DATHENA_REQUIRE_VIO_CALIBRATION=ON`.

The macOS job targets Apple Silicon on macos-15. Once retry-macos.yml is
on the default branch, a first-attempt Build failure with an unassigned
hosted Mac and the matching GitHub annotation triggers one job retry.
It needs Actions write and Checks read permissions. Compilation, packaging
and signing failures remain visible. If automatic retries are unavailable,
use Re-run jobs on the macOS job in GitHub Actions.

## Third-party

`third_party/mavlink` contains the generated MAVLink C headers (`common`,
`standard`, `minimal` dialects), vendored for offline builds.
