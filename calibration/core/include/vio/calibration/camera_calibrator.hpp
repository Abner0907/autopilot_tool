// Copyright (c) 2026 hybrid_vio
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include <sym/pose3.h>

#include "vio/calibration/aprilgrid.hpp"
#include "vio/calibration/lens.hpp"
#include "vio/calibration/sparse_lm.hpp"
#include "vio/common/types.hpp"

namespace vio::calib {

/// Everything one camera saw of the target, keyed by frame time.
struct CameraFrames {
  std::string topic;  // provenance only, written to the camchain
  int width{0};
  int height{0};
  std::map<Timestamp, GridObservation> frames;
  std::optional<Timestamp> recording_start;
};

/// One corner in the final solve, for the report.
struct CornerRecord {
  int camera{0};
  Timestamp stamp{0};
  int point{0};
  Eigen::Vector2d pixel;
  Eigen::Vector2d error;  // projected - detected [px]
  bool outlier{false};
};

struct CameraResult {
  Lens lens;
  /// 1-sigma of the Kalibr-ordered intrinsics and distortion (empty if unavailable).
  std::vector<double> intrinsics_std;
  std::vector<double> distortion_std;
  int views{0};
  int corners{0};
  int outliers{0};
  Eigen::Vector2d error_mean{Eigen::Vector2d::Zero()};
  Eigen::Vector2d error_std{Eigen::Vector2d::Zero()};
};

struct CalibrationResult {
  MatX covariance;
  std::vector<CameraResult> cameras;
  /// T_cam_i <- cam0, identity for camera 0.
  std::vector<sym::Pose3d> T_cam_cam0;
  /// 1-sigma of each baseline's tangent [rotation(3) rad, translation(3) m].
  std::vector<Eigen::Matrix<double, 6, 1>> baseline_std;
  std::map<Timestamp, sym::Pose3d> T_cam0_target;
  std::vector<CornerRecord> corners;
  SolverSummary summary;
};

struct CalibratorOptions {
  std::vector<CameraModelType> models;  // one per camera
  double pixel_sigma{1.0};              // corner noise that whitens the residuals [px]
  double outlier_sigma{4.0};            // Kalibr's per-axis outlier gate
  int outlier_rounds{2};
  int max_iterations{100};
  int focal_search_views{25};
  bool verbose{false};
};

/// T_cam_target for one view through a known lens, by PnP on the unprojected corners; nullopt
/// if too few corners unproject within 80 degrees of the axis or PnP fails.
std::optional<sym::Pose3d> EstimateTargetPose(const Camera& camera, const AprilGrid& grid,
                                              const GridObservation& observation);

/// Intrinsic + extrinsic calibration of a rig of cameras against an AprilGrid, following
/// Kalibr's multi-camera calibration: every camera's lens, each camera's pose relative to
/// cam0, and one target pose per frame, solved jointly on the corner reprojection errors.
class CameraCalibrator {
 public:
  CameraCalibrator(const AprilGrid& grid, CalibratorOptions options);

  /// Throws std::runtime_error with the reason if the data cannot support a calibration
  /// (a camera that never sees the target, or never together with cam0).
  CalibrationResult Calibrate(const std::vector<CameraFrames>& cameras) const;

  /// Lens and per-frame poses for one camera on its own: the focal search plus a
  /// single-camera bundle adjustment.  Exposed for testing.
  struct Initialization {
    Lens lens;
    std::map<Timestamp, sym::Pose3d> T_cam_target;
  };
  std::optional<Initialization> InitializeCamera(const CameraFrames& camera,
                                                 CameraModelType model) const;

 private:
  /// Median reprojection error [px] of one frame at `pose`, +inf if nothing projects.
  double MedianError(const Lens& lens, const sym::Pose3d& T_cam_target,
                     const GridObservation& observation) const;

  const AprilGrid& grid_;
  CalibratorOptions options_;
};

}  // namespace vio::calib
