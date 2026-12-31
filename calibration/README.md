# Native calibration engine

From the Athena source root run the following commands.

```sh
cmake -S calibration -B build-calibration -DCMAKE_BUILD_TYPE=Release
cmake --build build-calibration --parallel 4
build-calibration/AthenaCalibration
```

The standalone build uses the Qt window and native MCAP continuity sources
from the same source tree. It requires C++17, CMake 3.16+, Qt 5.15 Widgets or Qt 6,
Eigen 3, nlohmann_json, yaml-cpp, OpenCV 4.6 with contrib aruco or OpenCV 4.7+ with objdetect.
OpenMP accelerates detection and fitting. Install the Zstd and LZ4 development
libraries before configuring CMake to enable compressed MCAP chunks in the
calibration window. Continuity checks and timing exports skip plot columns
and playback indexes. The native image reader decompresses chunks on demand
for frame access and caches up to 64 MiB per recording.
Tested on Linux, Qt 5.15 and OpenCV 4.6.

The UI copies missing presets to the user configuration directory shown
in Setup. Existing files are kept. The bundled example rig is editable locally.
Verify the board dimensions, IMU noise and camera order for your hardware.
The optional Log Viewer shortcut expects Athena in the same directory.

## Implementation and provenance

- The AprilGrid progress bar counts individual camera images in the selected
  window. The time estimate covers the remaining detection batches only.
  Solving, repeatability checks, quality checks and PDF generation follow.
  A verified detection cache skips detection and its progress bar.
- `core` contains the C++ camera and spline Camera-IMU solvers, sparse LM,
  calibration I/O and common camera model from revision
  `ece523f4836fd8e686f20446663e1e12d1e30eab` of the original calibration
  project. `gen` contains the corresponding pre-generated residuals and
  SymForce C++ runtime subset (see LICENSE-SymForce). The files are local.
- `src/markers.cpp` adapts the OpenCV 5.1 ArUco detector (LICENSE-OpenCV)
  to the AprilTag 36h11 settings. OpenCV image primitives, rounding and
  parallel floating point reductions can cause small numerical differences.
- Each stage writes a detection CSV with a native input signature and content
  hash, a camchain, residuals, split fits, timing and quality diagnostics.
  Previous detector caches are intentionally regenerated. The digest binds
  quality results to their camchain and solver summary. Interrupted jobs
  can leave partial files. Run the stage to completion before importing.
- Automatic windows score image support, gaps, angular excitation and duration.
  Raw stereo/IMU checks use the recorder's own timestamps, FSYNC edges
  and sequence counters. A stereo-only timing warning does not verify an
  IMU interval. Clock and slot validation also runs on the proposed rig.
## Rig import

In **Apply to config**, choose one *-camchain-imucam.yaml per stereo pair.
For a new four-camera file use the CSI01 and CSI23 joint results in either
order. Topic names determine the physical CSI slots independently of the
loaded recording. If both stages of the same pair are selected, matching
exports from the same prefix are checked and the joint result is used once.
Use **Preview** to inspect the field changes and the exact proposed VIO YAML.
**Apply and save** rechecks the preview, writes the file and verifies the
saved bytes. Incomplete configurations offer **Save draft** only. Select a new or
existing YAML destination. With the example preset selected, the initial
suggestion is octopus_rig.yaml beside your camchain. An explicitly selected
custom rig is reused. Review the destination before saving.

- Review parses the existing document, fills missing IMU fields from the
  ICM-42688 preset and restores the two stereo pair mappings. Check the
  displayed defaults against the board. Existing unrelated settings are kept.
- Missing body poses or time offsets leave the pair disabled. Stereo-only
  geometry can be saved as a draft. Import the Camera-IMU results to finish
  a draft. Do not deploy drafts. No other camera poses come from the example.
- The preview shows the old and proposed YAML. Saving normalizes formatting
  and removes comments. Each changed file is backed up as a unique sibling
  ending in .bak before atomic replacement. Invalid mappings, duplicate keys,
  mixed clocks and changes since review block the update.

To test the import path with existing csi01_1080p and csi23_1080p camchains,
solver summaries and quality JSON, build the CalibrationTest target and run
the following from the source root. The last argument is a writable directory.

```sh
build-calibration/CalibrationTest calibration --import-only /path/to/results /tmp
```

See the main README for the CSI regression driver.
