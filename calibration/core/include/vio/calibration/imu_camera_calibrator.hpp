// Copyright (c) 2026 hybrid_vio
#pragma once

#include <string>
#include <vector>

#include <sym/pose3.h>

#include "vio/calibration/aprilgrid.hpp"
#include "vio/calibration/bag_source.hpp"
#include "vio/calibration/camera_calibrator.hpp"
#include "vio/calibration/lens.hpp"
#include "vio/calibration/sparse_lm.hpp"

namespace vio::calib {

/// A calibrated camera rig, as a camchain from calibrate_cameras (or Kalibr) describes it.
struct CameraChain {
  std::vector<Lens> lenses;
  /// T_cam_i <- cam0, identity for camera 0.
  std::vector<sym::Pose3d> T_cam_cam0;
  std::vector<std::string> topics;
};

/// Kalibr's IMU noise model (imu.yaml): continuous-time densities.
struct ImuNoise {
  double gyro_noise_density{0};   // [rad/s/sqrt(Hz)]
  double gyro_random_walk{0};     // [rad/s^2/sqrt(Hz)]
  double accel_noise_density{0};  // [m/s^2/sqrt(Hz)]
  double accel_random_walk{0};    // [m/s^3/sqrt(Hz)]
  double update_rate{200};        // [Hz]
};

struct ImuCameraOptions {
  // Kalibr's defaults for kalibr_calibrate_imu_camera.
  int pose_spline_order{6};
  double pose_knots_per_second{100};
  int bias_spline_order{6};
  double bias_knots_per_second{50};
  double gravity_magnitude{9.80655};
  double pixel_sigma{1.0};
  bool estimate_time_shift{true};
  /// Also refine the baselines between the cameras (Kalibr: --recompute-camera-chain-
  /// extrinsics).  Off by default: calibrate_cameras has already measured them better.
  bool estimate_chain_extrinsics{false};
  /// Range searched for the initial time shift [s].
  double max_time_shift{0.5};
  int max_iterations{30};
  bool verbose{false};
};

struct ImuCameraResult {
  /// T_cam_imu for every camera: the camera pose relative to the IMU (Kalibr's T_ci).
  std::vector<sym::Pose3d> T_cam_imu;
  /// t_imu = t_cam + time_shift [s], per camera (Kalibr's timeshift_cam_imu).
  std::vector<double> time_shift;
  /// 1-sigma of T_cam0_imu's tangent [rotation(3) rad, translation(3) m] and of each shift.
  Eigen::Matrix<double, 6, 1> T_cam0_imu_std{Eigen::Matrix<double, 6, 1>::Zero()};
  std::vector<double> time_shift_std;
  /// Gravity in the target frame [m/s^2].
  Eigen::Vector3d gravity_target{Eigen::Vector3d::Zero()};

  /// What initialization found, for the results file.
  std::vector<double> time_shift_prior;
  std::vector<double> time_shift_correlations;
  MatX covariance;
  std::vector<int> shift_leaders;
  Eigen::Vector3d gyro_bias_prior{Eigen::Vector3d::Zero()};

  struct CameraErrors {
    int corners{0};
    Eigen::Vector2d mean{Eigen::Vector2d::Zero()};
    Eigen::Vector2d std{Eigen::Vector2d::Zero()};
  };
  std::vector<CameraErrors> reprojection;
  /// Norm of the gyro / accelerometer error per IMU sample: mean and standard deviation.
  Eigen::Vector2d gyro_error{Eigen::Vector2d::Zero()};
  Eigen::Vector2d accel_error{Eigen::Vector2d::Zero()};

  /// Per-sample records for the report.
  struct CornerRecord {
    int camera{0};
    double time{0};  // [s] since the first IMU sample
    Eigen::Vector2d error{Eigen::Vector2d::Zero()};
    Timestamp stamp;
    int point;
    Eigen::Vector2d pixel;
  };
  struct ImuRecord {
    double time{0};
    Eigen::Vector3d gyro_measured, gyro_predicted, accel_measured, accel_predicted;
    Eigen::Vector3d gyro_bias, accel_bias;
  };
  std::vector<CornerRecord> corners;
  std::vector<ImuRecord> imu;

  SolverSummary summary;
};

/// Camera-IMU calibration after Kalibr's kalibr_calibrate_imu_camera (Furgale et al., "Unified
/// Temporal and Spatial Calibration for Multi-Sensor Systems", IROS 2013).
///
/// The IMU's trajectory is a B-spline in a world frame fixed to the target; gyro and
/// accelerometer biases are B-splines of their own under a random-walk prior; gravity's
/// direction, T_cam0_imu and one time shift per camera are unknowns.  Every corner, gyro and
/// accelerometer sample contributes a residual, and all of it is solved jointly.  The lenses
/// and (by default) the baselines between the cameras are held at the camchain's values.
class ImuCameraCalibrator {
 public:
  ImuCameraCalibrator(const AprilGrid& grid, CameraChain chain, ImuNoise noise,
                      ImuCameraOptions options);

  /// `cameras[i]` are the detections of the chain's camera i; `imu` in time order.  Throws
  /// std::runtime_error with the reason if the data cannot support a calibration.
  ImuCameraResult Calibrate(const std::vector<CameraFrames>& cameras,
                            const std::vector<ImuMeasurement>& imu) const;

 private:
  const AprilGrid& grid_;
  CameraChain chain_;
  ImuNoise noise_;
  ImuCameraOptions options_;
};

}  // namespace vio::calib
