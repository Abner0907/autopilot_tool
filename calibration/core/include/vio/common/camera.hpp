// Copyright (c) 2026 hybrid_vio
#pragma once

#include <array>
#include <memory>
#include <optional>
#include <vector>

#include <sym/double_sphere_camera_cal.h>
#include <sym/linear_camera_cal.h>
#include <sym/polynomial_camera_cal.h>
#include <sym/spherical_camera_cal.h>

#include "vio/common/types.hpp"

namespace vio {

/// Validity cutoff stored alongside a SymForce calibration (`critical_theta` for
/// Kannala-Brandt, `critical_undistorted_radius` for the Brown radial model).
///
/// It is the smaller of two bounds:
///
///  * the first stationary point of the distortion polynomial, past which the radial map
///    stops being monotone and the projection is no longer invertible; and
///  * the angle/radius whose projection reaches the furthest image corner.
///
/// The second bound matters more than it looks.  A Kannala-Brandt polynomial fitted to a
/// 163-degree lens is often formally monotone all the way to 180 degrees, so without it a
/// landmark *behind* the camera projects to a finite pixel, reports `valid`, and hands the
/// estimator a confident, wrong measurement.
Scalar ComputeCriticalRadius(CameraModelType type, const std::array<Scalar, 6>& coeffs,
                             const Intrinsics& intrinsics, int width, int height);

/// Runtime-typed wrapper around the three SymForce calibration classes.
///
/// The estimator is generic over lens model; the only place that switches on
/// `CameraModelType` is here and in the factor adapters, which pick the matching generated
/// specialisation.  Nothing re-derives lens geometry by hand -- including `Unproject`,
/// which is a damped Newton solve driven entirely by the generated forward model and its
/// generated Jacobian.
class Camera {
 public:
  Camera() = default;
  explicit Camera(const CameraModel& model);
  /// `build_unproject_grid = false` skips the lookup table that makes `Unproject` fast.
  /// For short-lived cameras (calibration builds one per candidate focal length) the table
  /// costs more than it saves; `Unproject` then falls back to `UnprojectExact`.
  Camera(const CameraModel& model, bool build_unproject_grid);

  const CameraModel& model() const { return model_; }
  CameraModel& mutable_model() { return model_; }
  CameraId id() const { return model_.id; }
  CameraModelType type() const { return model_.distortion.type; }

  const Pose3& T_B_C() const { return model_.T_B_C; }
  void set_T_B_C(const Pose3& T) { model_.T_B_C = T; }

  /// SymForce cal storage for this camera, in the layout documented in
  /// `vio_codegen/cameras.py`.  Passed straight into the generated functions.
  const sym::LinearCameraCal<Scalar>& pinhole_cal() const { return pinhole_; }
  const sym::PolynomialCameraCal<Scalar>& radial_cal() const { return radial_; }
  const sym::SphericalCameraCal<Scalar>& fisheye_cal() const { return fisheye_; }
  const sym::DoubleSphereCameraCal<Scalar>& ds_cal() const { return ds_; }

  /// Project a camera-frame point; returns nullopt when the generated model reports the
  /// projection invalid (behind the camera, or beyond the lens's critical angle/radius).
  std::optional<Vec2> Project(const Vec3& p_C) const;

  /// As above, plus the 2x3 Jacobian w.r.t. `p_C`.
  std::optional<Vec2> Project(const Vec3& p_C, Eigen::Matrix<Scalar, 2, 3>* d_pixel_d_point) const;

  /// Unit bearing for a pixel.
  ///
  /// For a fisheye or radial lens this is, by default, a bilinear lookup into a table
  /// precomputed once at construction -- see `UnprojectGrid` below for why.  Falls back to
  /// the exact damped-Newton solve (`UnprojectExact`) near the lens's valid-region boundary,
  /// where interpolating between a valid and an invalid neighbour would be meaningless.
  std::optional<Vec3> Unproject(const Vec2& pixel) const;

  /// The damped-Newton solve `Unproject` approximates.  Exposed so the grid can be built
  /// from it and so tests can measure the approximation's error directly against it.
  /// Typically converges in 3-4 Newton iterations after the bisection warm start.
  /// Returns nullopt if it fails to converge to `kUnprojectPixelTol`.
  std::optional<Vec3> UnprojectExact(const Vec2& pixel) const;

  /// True when the pixel is inside the image with `margin` px of border.
  bool InImage(const Vec2& pixel, Scalar margin = 0) const;

  /// Bearing-space angular resolution at the image centre, used to convert pixel noise
  /// into the angular units the triangulation gate works in.
  Scalar FocalLength() const { return Scalar(0.5) * (model_.intrinsics.fx + model_.intrinsics.fy); }

  static constexpr Scalar kUnprojectPixelTol = 1e-4;
  static constexpr int kUnprojectMaxIters = 12;

  /// Pixel spacing of the `UnprojectGrid` below.
  static constexpr int kUnprojectGridStep = 4;

 private:
  void BuildCalibrations();
  void BuildUnprojectGrid();

  /// Gauss-Newton polish only, starting from a caller-supplied (theta, phi) -- the second
  /// half of the solve `UnprojectExact` does after its bisection warm start.  Shared by
  /// `UnprojectExact` (which warm-starts from bisection) and the fast grid path in
  /// `Unproject` (which warm-starts from the interpolated table entry instead), so both
  /// converge to the identical `kUnprojectPixelTol` acceptance test -- the grid path is a
  /// cheaper warm start, not a different answer.
  std::optional<Vec3> PolishBearing(const Vec2& pixel, Scalar theta0, Scalar phi0) const;

  /// Forward projection in (theta, phi), dispatched by lens model.  Used by both the
  /// bisection warm start and the Newton polish; factored out so they cannot drift apart.
  void ProjectBearing(Scalar theta, Scalar phi, Vec2* projected, Vec2* d_theta,
                      Vec2* d_phi) const;

  /// Precomputed pixel-to-bearing table for a fisheye or radial lens, built once from
  /// `UnprojectExact` and reused for the life of the camera.
  ///
  /// Why this exists: `UnprojectExact` is a 50-iteration bisection warm start followed by a
  /// damped Newton polish, and the frontend calls it on every detected keypoint every frame
  /// to build that keypoint's observation -- not just on matched ones. Measured on the real
  /// rig's fisheye calibration: 4200 calls/frame (700 keypoints x 6 cameras) cost ~27 ms,
  /// which was nearly the whole of `tracking_ms`. The lens's intrinsics and distortion never
  /// change after construction (`SetExtrinsic` touches only `T_B_C`), so the pixel-to-bearing
  /// map is fixed for the camera's lifetime and can be computed once instead of 4200 times a
  /// frame.
  ///
  /// A grid, not a full-resolution table: at `kUnprojectGridStep` px spacing the table is a
  /// few thousand entries instead of ~1M, so building it (still calling the exact solve, just
  /// once per node) costs tens of milliseconds at startup rather than seconds, and a query is
  /// one bilinear interpolation over already-unit bearings, renormalised. The interpolation
  /// error this trades away is checked in `Camera.UnprojectGridMatchesExactSolve` against the
  /// exact solve directly, not assumed.
  ///
  /// Shared rather than owned outright: Camera is copied whenever a Rig snapshot is
  /// republished (online extrinsic calibration), and only `T_B_C` differs between those
  /// copies -- the grid is identical, so sharing it avoids re-copying a multi-hundred-KB
  /// table on every copy for a value that is already immutable.
  struct UnprojectGrid {
    int step{1};
    int cols{0};
    int rows{0};
    std::vector<Vec3> bearing;   // row-major, cols x rows
    std::vector<std::uint8_t> valid;
  };
  std::shared_ptr<const UnprojectGrid> unproject_grid_;

  CameraModel model_{};
  sym::LinearCameraCal<Scalar> pinhole_{Vec2(1, 1), Vec2(0, 0)};
  sym::PolynomialCameraCal<Scalar> radial_{Vec2(1, 1), Vec2(0, 0), Scalar(1), Vec3::Zero()};
  sym::SphericalCameraCal<Scalar> fisheye_{Vec2(1, 1), Vec2(0, 0), Scalar(1),
                                           Eigen::Matrix<Scalar, 6, 1>::Zero()};
  sym::DoubleSphereCameraCal<Scalar> ds_{Vec2(1, 1), Vec2(0, 0), Scalar(0), Scalar(0.5)};
};

/// The six-camera rig, plus the derived relative extrinsics the frontend needs.
class Rig {
 public:
  Rig() = default;
  explicit Rig(const CameraRig& models);

  const Camera& camera(CameraId id) const { return cameras_[Index(id)]; }
  Camera& mutable_camera(CameraId id) { return cameras_[Index(id)]; }
  bool enabled(CameraId id) const { return cameras_[Index(id)].model().enabled; }

  /// Ids of the enabled cameras, in ascending order.
  const std::vector<CameraId>& active() const { return active_; }
  /// Ids of the enabled stereo pairs (left camera id of each).
  const std::vector<CameraId>& active_pairs() const { return active_pairs_; }

  /// T_Cl_Cr for a pair, derived from the two extrinsics.  Used for stereo matching and
  /// for the two-view initial triangulation that seeds the optimizer.
  Pose3 StereoTransform(CameraId left) const;

  void SetExtrinsic(CameraId id, const Pose3& T_B_C);

 private:
  void Rebuild();

  std::array<Camera, kMaxCameras> cameras_{};
  std::vector<CameraId> active_{};
  std::vector<CameraId> active_pairs_{};
};

}  // namespace vio
