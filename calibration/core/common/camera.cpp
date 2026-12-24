// Copyright (c) 2026 hybrid_vio
#include "vio/common/camera.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>

#include <vio_gen/cam_project_bearing_ds.h>
#include <vio_gen/cam_project_bearing_fisheye.h>
#include <vio_gen/cam_project_bearing_pinhole.h>
#include <vio_gen/cam_project_bearing_radial.h>
#include <vio_gen/cam_project_ds.h>
#include <vio_gen/cam_project_fisheye.h>
#include <vio_gen/cam_project_pinhole.h>
#include <vio_gen/cam_project_radial.h>

namespace vio {
namespace {

constexpr Scalar kEpsilon = 1e-9;

/// The largest angle off the optical axis [rad] the lens model still maps monotonically --
/// the bound on theta for the bearing solves below.  `critical_radius` is that angle for
/// the fisheye and double-sphere models, but an undistorted RADIUS (tan theta) for the Brown
/// radial one.  Read as an angle there, it let the bisection run far past the turning point
/// of the polynomial (sb02: 1.46 rad, tan = 8.9, against r = 1.46), land on the wrong
/// branch, and reject every pixel whose distorted radius was over ~0.73 -- a quarter of
/// each USB camera's image, all of it at the edges.
Scalar MaxBearingAngle(const Distortion& distortion) {
  switch (distortion.type) {
    case CameraModelType::kBrownRadial:
      return std::atan(distortion.critical_radius);
    case CameraModelType::kPinhole:
      return std::min(distortion.critical_radius, Scalar(M_PI_2) - Scalar(1e-6));
    default:
      return distortion.critical_radius;
  }
}

}  // namespace

CameraModelType CameraModelTypeFromString(const std::string& name) {
  // Accepts both this config's names and the calibration's (Kalibr's) spellings, so a
  // camchain's `distortion_model` means the same thing wherever it is read:
  //   none -> pinhole,  radial -> radial,  equidistant -> fisheye,  ds -> ds
  // (python/calibration/kalibr_to_config.py, PINHOLE_DISTORTIONS).
  if (name == "pinhole" || name == "none" || name == "rectified") {
    return CameraModelType::kPinhole;
  }
  if (name == "radial") {
    return CameraModelType::kBrownRadial;
  }
  // Radial-tangential is NOT `radial`.  Kalibr's radtan is [k1 k2 p1 p2] and ROS's
  // plumb_bob is [k1 k2 p1 p2 k3]; `radial` reads [k1 k2 k3].  These names used to map to
  // `radial`, which accepted such a block silently -- p1 read as k3, p2 dropped -- and
  // mis-projected every observation with nothing to say so.  "brown" is refused too:
  // Brown-Conrady conventionally includes the tangential terms.
  if (name == "radtan" || name == "plumb_bob" || name == "brown") {
    throw std::runtime_error(
        "distortion model '" + name + "' is radial-tangential [k1 k2 p1 p2 ...], which this "
        "estimator does not model.  Calibrate with pinhole-radial (distortion_model: radial, "
        "coefficients [k1 k2 k3]), pinhole-equi or ds-none");
  }
  if (name == "fisheye" || name == "equidistant" || name == "kannala_brandt" || name == "kb4") {
    return CameraModelType::kKannalaBrandt;
  }
  if (name == "ds" || name == "double_sphere" || name == "doublesphere") {
    return CameraModelType::kDoubleSphere;
  }
  throw std::runtime_error("unknown camera distortion model: " + name);
}

const char* ToString(CameraModelType type) {
  switch (type) {
    case CameraModelType::kPinhole:
      return "pinhole";
    case CameraModelType::kBrownRadial:
      return "radial";
    case CameraModelType::kKannalaBrandt:
      return "fisheye";
    case CameraModelType::kDoubleSphere:
      return "ds";
  }
  return "unknown";
}

Scalar ComputeCriticalRadius(CameraModelType type, const std::array<Scalar, 6>& coeffs,
                             const Intrinsics& intrinsics, int width, int height) {
  // Bisect the first sign change of the derivative of the radial map on (0, limit].
  const auto first_stationary_point = [](const std::function<double(double)>& derivative,
                                         double limit) {
    constexpr int kSamples = 4096;
    double previous = derivative(0.0);
    for (int i = 1; i <= kSamples; ++i) {
      const double x = limit * i / kSamples;
      const double current = derivative(x);
      if (previous > 0 && current <= 0) {
        double low = limit * (i - 1) / kSamples;
        double high = x;
        for (int k = 0; k < 60; ++k) {
          const double mid = 0.5 * (low + high);
          (derivative(mid) > 0 ? low : high) = mid;
        }
        return 0.5 * (low + high);
      }
      previous = current;
    }
    return limit;
  };

  // Bisect where the radial map first reaches `target`.
  const auto radius_reaching = [](const std::function<double(double)>& radius, double target,
                                  double limit) {
    constexpr int kSamples = 4096;
    double previous = 0.0;
    for (int i = 1; i <= kSamples; ++i) {
      const double x = limit * i / kSamples;
      if (radius(x) >= target) {
        double low = previous;
        double high = x;
        for (int k = 0; k < 60; ++k) {
          const double mid = 0.5 * (low + high);
          (radius(mid) < target ? low : high) = mid;
        }
        return 0.5 * (low + high);
      }
      previous = x;
    }
    return limit;
  };

  const double focal = 0.5 * (intrinsics.fx + intrinsics.fy);
  const double corner_radius =
      (width > 0 && height > 0 && focal > 0)
          ? std::hypot(std::max<double>(intrinsics.cx, width - intrinsics.cx),
                       std::max<double>(intrinsics.cy, height - intrinsics.cy)) /
                focal
          : std::numeric_limits<double>::infinity();

  switch (type) {
    case CameraModelType::kPinhole:
      return Scalar(M_PI_2);

    case CameraModelType::kBrownRadial: {
      // r_d(r) = r * (1 + k1 r^2 + k2 r^4 + k3 r^6), in undistorted-radius units.
      const auto radius = [&](double r) {
        const double r2 = r * r;
        return r * (1.0 + coeffs[0] * r2 + coeffs[1] * r2 * r2 + coeffs[2] * r2 * r2 * r2);
      };
      const auto derivative = [&](double r) {
        const double r2 = r * r;
        return 1.0 + 3.0 * coeffs[0] * r2 + 5.0 * coeffs[1] * r2 * r2 +
               7.0 * coeffs[2] * r2 * r2 * r2;
      };
      constexpr double kMaxRadius = 10.0;
      return static_cast<Scalar>(
          std::min(first_stationary_point(derivative, kMaxRadius),
                   std::isfinite(corner_radius) ? radius_reaching(radius, corner_radius, kMaxRadius)
                                                : kMaxRadius));
    }

    case CameraModelType::kKannalaBrandt: {
      // r(theta) = theta + d0 theta^3 + d1 theta^5 + d2 theta^7 + d3 theta^9
      const auto radius = [&](double t) {
        const double t2 = t * t;
        return t * (1.0 + coeffs[0] * t2 + coeffs[1] * t2 * t2 + coeffs[2] * t2 * t2 * t2 +
                    coeffs[3] * t2 * t2 * t2 * t2);
      };
      const auto derivative = [&](double t) {
        const double t2 = t * t;
        return 1.0 + 3.0 * coeffs[0] * t2 + 5.0 * coeffs[1] * t2 * t2 +
               7.0 * coeffs[2] * t2 * t2 * t2 + 9.0 * coeffs[3] * t2 * t2 * t2 * t2;
      };
      return static_cast<Scalar>(
          std::min(first_stationary_point(derivative, M_PI),
                   std::isfinite(corner_radius) ? radius_reaching(radius, corner_radius, M_PI)
                                                : M_PI));
    }

    case CameraModelType::kDoubleSphere: {
      // Radius and validity both come from the generated projection itself, evaluated along
      // phi = 0.  SymForce's DS validity test is its own derivation (it notes that its w2 is
      // not the paper's), so re-deriving the cutoff by hand here would risk a bound that
      // disagrees with the function that actually decides.  An invalid angle reads as an
      // infinite radius, which both searches below treat as the end of the lens.
      const sym::DoubleSphereCameraCal<Scalar> cal(
          Vec2(intrinsics.fx, intrinsics.fy), Vec2(intrinsics.cx, intrinsics.cy), coeffs[0],
          coeffs[1]);
      const auto radius = [&](double t) {
        Vec2 pixel = Vec2::Zero();
        Scalar valid = 0;
        vio_gen::CamProjectBearingDs<Scalar>(cal, t, Scalar(0), kEpsilon, &pixel, &valid,
                                             nullptr, nullptr);
        if (valid < Scalar(0.5) || !pixel.allFinite()) {
          return std::numeric_limits<double>::infinity();
        }
        return static_cast<double>((pixel.x() - intrinsics.cx) / intrinsics.fx);
      };
      const auto derivative = [&](double t) {
        constexpr double h = 1e-6;
        const double below = std::max(t - h, 0.0);
        const double r0 = radius(below);
        const double r1 = radius(t + h);
        if (!std::isfinite(r0) || !std::isfinite(r1)) return -1.0;
        return (r1 - r0) / (t + h - below);
      };
      return static_cast<Scalar>(
          std::min(first_stationary_point(derivative, M_PI),
                   std::isfinite(corner_radius) ? radius_reaching(radius, corner_radius, M_PI)
                                                : M_PI));
    }
  }
  return Scalar(M_PI);
}

Camera::Camera(const CameraModel& model) : Camera(model, true) {}

Camera::Camera(const CameraModel& model, bool build_unproject_grid) : model_(model) {
  BuildCalibrations();
  if (build_unproject_grid) BuildUnprojectGrid();
}

void Camera::BuildCalibrations() {
  const Vec2 focal(model_.intrinsics.fx, model_.intrinsics.fy);
  const Vec2 principal(model_.intrinsics.cx, model_.intrinsics.cy);
  const auto& d = model_.distortion.coeffs;

  pinhole_ = sym::LinearCameraCal<Scalar>(focal, principal);

  radial_ = sym::PolynomialCameraCal<Scalar>(focal, principal, model_.distortion.critical_radius,
                                             Vec3(d[0], d[1], d[2]));

  Eigen::Matrix<Scalar, 6, 1> fisheye_coeffs;
  fisheye_coeffs << d[0], d[1], d[2], d[3], d[4], d[5];
  fisheye_ = sym::SphericalCameraCal<Scalar>(focal, principal, model_.distortion.critical_radius,
                                             fisheye_coeffs);

  ds_ = sym::DoubleSphereCameraCal<Scalar>(focal, principal, d[0], d[1]);
}

std::optional<Vec2> Camera::Project(const Vec3& p_C) const { return Project(p_C, nullptr); }

std::optional<Vec2> Camera::Project(const Vec3& p_C,
                                    Eigen::Matrix<Scalar, 2, 3>* d_pixel_d_point) const {
  Vec2 pixel = Vec2::Zero();
  Scalar valid = 0;

  switch (model_.distortion.type) {
    case CameraModelType::kPinhole:
      vio_gen::CamProjectPinhole<Scalar>(pinhole_, p_C, kEpsilon, &pixel, &valid, d_pixel_d_point);
      break;
    case CameraModelType::kBrownRadial:
      vio_gen::CamProjectRadial<Scalar>(radial_, p_C, kEpsilon, &pixel, &valid, d_pixel_d_point);
      break;
    case CameraModelType::kKannalaBrandt:
      vio_gen::CamProjectFisheye<Scalar>(fisheye_, p_C, kEpsilon, &pixel, &valid, d_pixel_d_point);
      break;
    case CameraModelType::kDoubleSphere:
      vio_gen::CamProjectDs<Scalar>(ds_, p_C, kEpsilon, &pixel, &valid, d_pixel_d_point);
      break;
  }

  if (valid < Scalar(0.5) || !pixel.allFinite()) {
    return std::nullopt;
  }
  return pixel;
}

void Camera::BuildUnprojectGrid() {
  unproject_grid_.reset();
  if (model_.distortion.type == CameraModelType::kPinhole) return;
  if (model_.width <= 0 || model_.height <= 0) return;

  auto grid = std::make_shared<UnprojectGrid>();
  grid->step = kUnprojectGridStep;
  // One node past each edge, so a query pixel anywhere in [0, width) x [0, height) always
  // has four real (not extrapolated) neighbours to interpolate between.
  grid->cols = model_.width / grid->step + 2;
  grid->rows = model_.height / grid->step + 2;
  grid->bearing.assign(static_cast<std::size_t>(grid->cols) * grid->rows, Vec3::Zero());
  grid->valid.assign(static_cast<std::size_t>(grid->cols) * grid->rows, 0);

  for (int j = 0; j < grid->rows; ++j) {
    for (int i = 0; i < grid->cols; ++i) {
      const Vec2 node_pixel(static_cast<Scalar>(i * grid->step),
                            static_cast<Scalar>(j * grid->step));
      const auto bearing = UnprojectExact(node_pixel);
      const std::size_t index = static_cast<std::size_t>(j) * grid->cols + i;
      if (bearing) {
        grid->bearing[index] = *bearing;
        grid->valid[index] = 1;
      }
    }
  }

  unproject_grid_ = std::move(grid);
}

std::optional<Vec3> Camera::Unproject(const Vec2& pixel) const {
  if (unproject_grid_) {
    const UnprojectGrid& grid = *unproject_grid_;
    const Scalar fx = pixel.x() / grid.step;
    const Scalar fy = pixel.y() / grid.step;
    const int i0 = static_cast<int>(std::floor(fx));
    const int j0 = static_cast<int>(std::floor(fy));

    // Off the built table (a pixel well outside the image, which should not happen for a
    // real keypoint) or straddling the invalid region at the lens's edge: fall through to
    // the full exact solve rather than interpolate something meaningless.
    if (i0 >= 0 && j0 >= 0 && i0 + 1 < grid.cols && j0 + 1 < grid.rows) {
      const std::size_t i00 = static_cast<std::size_t>(j0) * grid.cols + i0;
      const std::size_t i10 = i00 + 1;
      const std::size_t i01 = i00 + static_cast<std::size_t>(grid.cols);
      const std::size_t i11 = i01 + 1;
      if (grid.valid[i00] && grid.valid[i10] && grid.valid[i01] && grid.valid[i11]) {
        const Scalar tx = fx - static_cast<Scalar>(i0);
        const Scalar ty = fy - static_cast<Scalar>(j0);
        const Vec3 interpolated =
            (Scalar(1) - ty) *
                ((Scalar(1) - tx) * grid.bearing[i00] + tx * grid.bearing[i10]) +
            ty * ((Scalar(1) - tx) * grid.bearing[i01] + tx * grid.bearing[i11]);
        const Scalar norm = interpolated.norm();
        if (norm > kEpsilon) {
          // The interpolated bearing is only a warm start, not the answer: bilinear
          // interpolation of a curved manifold is not itself exact, so it goes through the
          // same Gauss-Newton polish and the same kUnprojectPixelTol acceptance test that
          // the bisection warm start does.  What the grid buys is the starting point --
          // typically within a fraction of a pixel already -- so this converges in 1-2
          // iterations instead of the ~4 a phi-only warm start needs, and skips the
          // 50-iteration bisection entirely.
          const Vec3 unit = interpolated / norm;
          const Scalar theta0 = std::acos(std::clamp(unit.z(), Scalar(-1), Scalar(1)));
          const Scalar phi0 = std::atan2(unit.y(), unit.x());
          if (auto polished = PolishBearing(pixel, theta0, phi0)) return polished;
        }
      }
    }
  }
  return UnprojectExact(pixel);
}

void Camera::ProjectBearing(Scalar theta, Scalar phi, Vec2* projected, Vec2* d_theta,
                           Vec2* d_phi) const {
  Scalar valid = 0;
  switch (model_.distortion.type) {
    case CameraModelType::kBrownRadial:
      vio_gen::CamProjectBearingRadial<Scalar>(radial_, theta, phi, kEpsilon, projected, &valid,
                                               d_theta, d_phi);
      break;
    case CameraModelType::kKannalaBrandt:
      vio_gen::CamProjectBearingFisheye<Scalar>(fisheye_, theta, phi, kEpsilon, projected, &valid,
                                                d_theta, d_phi);
      break;
    case CameraModelType::kPinhole:
      vio_gen::CamProjectBearingPinhole<Scalar>(pinhole_, theta, phi, kEpsilon, projected, &valid,
                                                d_theta, d_phi);
      break;
    case CameraModelType::kDoubleSphere:
      vio_gen::CamProjectBearingDs<Scalar>(ds_, theta, phi, kEpsilon, projected, &valid, d_theta,
                                           d_phi);
      break;
  }
}

std::optional<Vec3> Camera::UnprojectExact(const Vec2& pixel) const {
  // The pinhole case is exactly invertible; skip the iteration.
  if (model_.distortion.type == CameraModelType::kPinhole) {
    const Vec3 ray((pixel.x() - model_.intrinsics.cx) / model_.intrinsics.fx,
                   (pixel.y() - model_.intrinsics.cy) / model_.intrinsics.fy, Scalar(1));
    return ray.normalized();
  }

  const Vec2 principal_point(model_.intrinsics.cx, model_.intrinsics.cy);
  const Scalar target_radius = (pixel - principal_point).norm();

  // Azimuth is exact for any radially symmetric lens; only the tangential terms disturb it,
  // and those are corrected by the polish step.
  const Scalar phi = std::atan2((pixel.y() - model_.intrinsics.cy) / model_.intrinsics.fy,
                                (pixel.x() - model_.intrinsics.cx) / model_.intrinsics.fx);
  Scalar theta = 0;

  // Bracketed bisection on theta.  The radial map is monotone on [0, critical_radius] by
  // construction -- that is exactly what `critical_radius` means -- so bisection cannot
  // land on the wrong branch, which an undamped Newton step easily can near the cutoff
  // where the derivative vanishes.  This is the expensive, unconditional part of the exact
  // solve (50 forward evaluations with no early exit -- see `PolishBearing` and the
  // `UnprojectGrid` comment for why `Unproject` skips it in the common case); it stays
  // fixed-iteration here because this path exists specifically for pixels the grid could
  // not warm-start, where a cheap-but-wrong guess is worse than a slow-but-safe one.
  {
    Scalar low = 0;
    Scalar high = MaxBearingAngle(model_.distortion);
    for (int i = 0; i < 50; ++i) {
      const Scalar mid = Scalar(0.5) * (low + high);
      Vec2 projected = Vec2::Zero();
      ProjectBearing(mid, phi, &projected, nullptr, nullptr);
      ((projected - principal_point).norm() < target_radius ? low : high) = mid;
    }
    theta = Scalar(0.5) * (low + high);
  }

  return PolishBearing(pixel, theta, phi);
}

std::optional<Vec3> Camera::PolishBearing(const Vec2& pixel, Scalar theta0, Scalar phi0) const {
  Scalar theta = theta0;
  Scalar phi = phi0;
  const Scalar max_theta = MaxBearingAngle(model_.distortion);

  // Gauss-Newton polish in (theta, phi), which picks up the tangential terms the radial
  // component of the warm start cannot see.  Steps are capped so a near-axis pixel -- where
  // phi is barely observable -- cannot throw the solution across the image.
  for (int iteration = 0; iteration < kUnprojectMaxIters; ++iteration) {
    Vec2 projected = Vec2::Zero();
    Vec2 d_theta = Vec2::Zero();
    Vec2 d_phi = Vec2::Zero();
    ProjectBearing(theta, phi, &projected, &d_theta, &d_phi);

    const Vec2 residual = projected - pixel;
    if (residual.norm() < kUnprojectPixelTol) break;

    Mat2 jacobian;
    jacobian.col(0) = d_theta;
    jacobian.col(1) = d_phi;

    const Mat2 normal = jacobian.transpose() * jacobian + Scalar(1e-9) * Mat2::Identity();
    Vec2 step = normal.ldlt().solve(jacobian.transpose() * residual);
    if (!step.allFinite()) break;

    constexpr Scalar kMaxStep = 0.2;  // rad
    if (step.norm() > kMaxStep) step *= kMaxStep / step.norm();

    theta = std::clamp(theta - step.x(), Scalar(0), max_theta);
    phi -= step.y();
  }

  const Vec3 bearing(std::sin(theta) * std::cos(phi), std::sin(theta) * std::sin(phi),
                     std::cos(theta));

  // Final acceptance: sub-pixel or nothing.  A pixel we cannot invert is one the lens model
  // does not actually cover, and a silently wrong bearing is far worse than a dropped
  // feature.
  const auto check = Project(bearing);
  if (!check || (*check - pixel).norm() > Scalar(0.5)) return std::nullopt;

  return bearing;
}

bool Camera::InImage(const Vec2& pixel, Scalar margin) const {
  return pixel.x() >= margin && pixel.y() >= margin &&
         pixel.x() < static_cast<Scalar>(model_.width) - margin &&
         pixel.y() < static_cast<Scalar>(model_.height) - margin;
}

// ---------------------------------------------------------------------------------------
// Rig
// ---------------------------------------------------------------------------------------

Rig::Rig(const CameraRig& models) {
  for (std::size_t i = 0; i < kMaxCameras; ++i) {
    cameras_[i] = Camera(models[i]);
  }
  Rebuild();
}

void Rig::Rebuild() {
  active_.clear();
  active_pairs_.clear();
  for (std::size_t i = 0; i < kMaxCameras; ++i) {
    if (cameras_[i].model().enabled) {
      active_.push_back(MakeCameraId(i));
    }
  }
  for (std::size_t pair = 0; pair < kNumStereoPairs; ++pair) {
    const CameraId left = MakeCameraId(pair * 2);
    const CameraId right = MakeCameraId(pair * 2 + 1);
    if (cameras_[Index(left)].model().enabled && cameras_[Index(right)].model().enabled) {
      active_pairs_.push_back(left);
    }
  }
}

Pose3 Rig::StereoTransform(CameraId left) const {
  const Pose3& T_B_Cl = cameras_[Index(left)].T_B_C();
  const Pose3& T_B_Cr = cameras_[Index(StereoPartner(left))].T_B_C();
  return T_B_Cl.Inverse() * T_B_Cr;
}

void Rig::SetExtrinsic(CameraId id, const Pose3& T_B_C) { cameras_[Index(id)].set_T_B_C(T_B_C); }

}  // namespace vio
