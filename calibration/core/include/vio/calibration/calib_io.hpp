// Copyright (c) 2026 hybrid_vio
#pragma once

#include <string>
#include <vector>

#include "vio/calibration/camera_calibrator.hpp"
#include "vio/calibration/imu_camera_calibrator.hpp"

namespace vio::calib {

/// A Kalibr imu.yaml: the noise model and the topic.
struct ImuConfig {
  ImuNoise noise;
  std::string topic;
};

/// A camchain (calibrate_cameras' or Kalibr's): lenses, baselines, topics.
CameraChain ReadCamchain(const std::string& path, const std::string& basis);

ImuConfig ReadImuConfig(const std::string& path);

struct VerifiedImuWindow {
  Timestamp first = 0, last = 0;
  std::size_t count = 0;
};

/// The corners python/calibration/detect_aprilgrid.py found, one CameraFrames per camera.
std::vector<CameraFrames> ReadDetections(const std::string& path, const std::string& clock = "unknown",
                                         VerifiedImuWindow* window = nullptr);

/// Kalibr's camchain layout, so `python/calibration/kalibr_to_config.py` and anything else
/// that reads Kalibr output takes it unchanged.  Camera i >= 1 carries T_cn_cnm1, the pose of
/// camera i-1 in camera i.
void WriteCamchain(const std::string& path, const std::vector<CameraFrames>& cameras,
                   const CalibrationResult& result, const std::string& basis = "unknown",
                   bool stereo_only = false);

/// Human-readable results in the layout of Kalibr's results-cam.txt.
void WriteResults(const std::string& path, const std::vector<CameraFrames>& cameras,
                  const CalibrationResult& result, const AprilGrid& grid);

/// Per-corner errors and per-frame target poses, for python/calibration/calib_report.py.
void WriteReportData(const std::string& prefix, const CalibrationResult& result);

/// Kalibr's camchain-imucam layout: the camchain plus T_cam_imu and timeshift_cam_imu per
/// camera, which python/calibration/kalibr_to_config.py applies to the rig YAML.
void WriteImuCamchain(const std::string& path, const CameraChain& chain,
                      const ImuCameraResult& result, const std::string& basis = "unknown",
                      const VerifiedImuWindow* window = nullptr);

/// Human-readable results in the layout of Kalibr's results-imucam.txt.
void WriteImuResults(const std::string& path, const CameraChain& chain, const ImuConfig& imu,
                     const ImuCameraOptions& options, const ImuCameraResult& result);

/// Per-corner errors and per-sample IMU fit, for calib_report.py's `imu` report.
void WriteImuReportData(const std::string& prefix, const ImuCameraResult& result);

// Independent half-window fits. The primary estimate is never used to initialize a split.
void WriteDiagnostics(const std::string& prefix, const CalibrationResult& result,
                      const CameraCalibrator& solver, const std::vector<CameraFrames>& cameras);
void WriteDiagnostics(const std::string& prefix, const ImuCameraResult& result,
                      const ImuCameraCalibrator& solver, const std::vector<CameraFrames>& cameras,
                      const std::vector<ImuMeasurement>& imu);

}  // namespace vio::calib
