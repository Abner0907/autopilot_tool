// Copyright (c) 2026 hybrid_vio
#pragma once

#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <sym/pose3.h>

#include "vio/common/types.hpp"

namespace vio {
class Camera;
}

namespace vio::calib {

/// A lens being calibrated.  `params` is the SymForce calibration storage for `type`, so
/// residuals go straight to the generated functions:
///
///   pinhole   [fx fy cx cy]
///   radial    [fx fy cx cy critical_radius k1 k2 k3]
///   fisheye   [fx fy cx cy critical_theta d0 d1 d2 d3 p0 p1]   (Kannala-Brandt)
///   ds        [fx fy cx cy xi alpha]                            (double sphere)
///
/// The critical radius/theta is not an unknown: it is the edge of the region where the
/// model is invertible, recomputed from the other parameters after every update.
struct Lens {
  CameraModelType type{CameraModelType::kPinhole};
  int width{0};
  int height{0};
  Eigen::VectorXd params;

  /// Kalibr-style model name: "pinhole-radial", "pinhole-equi", "ds-none", "pinhole-none".
  /// Not "pinhole-radtan": the estimator has no tangential distortion.
  static std::optional<CameraModelType> TypeFromKalibrModel(const std::string& name);
  static std::string KalibrModel(CameraModelType type);

  /// A lens from a camchain entry, the inverse of KalibrIntrinsics/KalibrDistortion.
  /// Throws std::runtime_error for a model the estimator has no counterpart for.
  static Lens FromKalibr(const std::string& camera_model, const std::string& distortion_model,
                         const std::vector<double>& intrinsics,
                         const std::vector<double>& distortion, int width, int height);

  /// A lens with principal point at the image centre, focal length `focal` and the
  /// model's neutral distortion (for double sphere: xi = 0, alpha = 0.5).
  static Lens Initial(CameraModelType type, int width, int height, double focal);

  /// Which entries of `params` the calibration may change.
  std::vector<bool> FreeParameters() const;

  /// Recompute the invertibility cutoff after `params` changed.
  void UpdateCriticalRadius();

  /// This lens as the estimator's camera model, for unprojection.
  CameraModel ToCameraModel() const;

  /// Reprojection residual [px] of `p_target` seen through T_cam_cam0 * T_cam0_target, and
  /// its Jacobians (each may be null).  Returns false if the point does not project.
  bool Residual(const sym::Pose3d& T_cam0_target, const sym::Pose3d& T_cam_cam0,
                const Eigen::Vector3d& p_target, const Eigen::Vector2d& pixel,
                Eigen::Vector2d* residual, Eigen::MatrixXd* d_target_pose,
                Eigen::MatrixXd* d_camera_pose, Eigen::MatrixXd* d_params) const;

  /// Reprojection residual [px] of the world point `p_world` from a camera on the moving
  /// body: the body pose is the pose spline's value (rotation vector `r_world_body`, position
  /// `p_world_body`), the camera sits at T_cam_cam0 * T_cam0_body.  The lens is held fixed.
  /// Returns false if the point does not project.
  bool BodyResidual(const Eigen::Vector3d& r_world_body, const Eigen::Vector3d& p_world_body,
                    const sym::Pose3d& T_cam0_body, const sym::Pose3d& T_cam_cam0,
                    const Eigen::Vector3d& p_world, const Eigen::Vector2d& pixel,
                    Eigen::Vector2d* residual, Eigen::Matrix<double, 2, 3>* d_r,
                    Eigen::Matrix<double, 2, 3>* d_p, Eigen::Matrix<double, 2, 6>* d_body,
                    Eigen::Matrix<double, 2, 6>* d_chain) const;

  /// Kalibr camchain `intrinsics` and `distortion_coeffs` for this lens.
  std::vector<double> KalibrIntrinsics() const;
  std::vector<double> KalibrDistortion() const;
  std::string KalibrDistortionModel() const;
  std::string KalibrCameraModel() const;
};

}  // namespace vio::calib
