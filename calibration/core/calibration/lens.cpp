// Copyright (c) 2026 hybrid_vio
#include "vio/calibration/lens.hpp"

#include <stdexcept>

#include <vio_gen/calib_reprojection_ds.h>
#include <vio_gen/calib_reprojection_fisheye.h>
#include <vio_gen/calib_reprojection_pinhole.h>
#include <vio_gen/calib_reprojection_radial.h>
#include <vio_gen/imu_camera_reprojection_ds.h>
#include <vio_gen/imu_camera_reprojection_fisheye.h>
#include <vio_gen/imu_camera_reprojection_pinhole.h>
#include <vio_gen/imu_camera_reprojection_radial.h>

#include "vio/common/camera.hpp"

namespace vio::calib {
namespace {

constexpr double kEpsilon = 1e-9;

/// Index of the derived invertibility cutoff in `params`, or -1.
int CriticalIndex(CameraModelType type) {
  return (type == CameraModelType::kBrownRadial || type == CameraModelType::kKannalaBrandt)
             ? 4
             : -1;
}

std::array<Scalar, 6> DistortionCoeffs(CameraModelType type, const Eigen::VectorXd& p) {
  std::array<Scalar, 6> coeffs{};
  switch (type) {
    case CameraModelType::kPinhole:
      break;
    case CameraModelType::kBrownRadial:
      for (int i = 0; i < 3; ++i) coeffs[i] = p(5 + i);
      break;
    case CameraModelType::kKannalaBrandt:
      for (int i = 0; i < 6; ++i) coeffs[i] = p(5 + i);
      break;
    case CameraModelType::kDoubleSphere:
      coeffs[0] = p(4);
      coeffs[1] = p(5);
      break;
  }
  return coeffs;
}

template <typename Cal, int N, typename Generated>
bool Evaluate(Generated generated, const Eigen::VectorXd& params,
              const sym::Pose3d& T_cam0_target, const sym::Pose3d& T_cam_cam0,
              const Eigen::Vector3d& p_target, const Eigen::Vector2d& pixel,
              Eigen::Vector2d* residual, Eigen::MatrixXd* d_target_pose,
              Eigen::MatrixXd* d_camera_pose, Eigen::MatrixXd* d_params) {
  const typename Cal::DataVec data = params.head<N>();
  const Cal cal(data, /*normalize=*/false);
  Eigen::Vector2d r;
  double valid = 0;
  Eigen::Matrix<double, 2, 6> d_target, d_camera;
  Eigen::Matrix<double, 2, N> d_cal;
  generated(T_cam0_target, T_cam_cam0, cal, p_target, pixel, kEpsilon, &r, &valid,
            d_target_pose ? &d_target : nullptr, d_camera_pose ? &d_camera : nullptr,
            d_params ? &d_cal : nullptr);
  if (valid < 0.5 || !r.allFinite()) return false;
  if (residual) *residual = r;
  if (d_target_pose) *d_target_pose = d_target;
  if (d_camera_pose) *d_camera_pose = d_camera;
  if (d_params) *d_params = d_cal;
  return true;
}

template <typename Cal, int N, typename Generated>
bool EvaluateBody(Generated generated, const Eigen::VectorXd& params, const Eigen::Vector3d& r,
                  const Eigen::Vector3d& p, const sym::Pose3d& T_cam0_body,
                  const sym::Pose3d& T_cam_cam0, const Eigen::Vector3d& p_world,
                  const Eigen::Vector2d& pixel, Eigen::Vector2d* residual,
                  Eigen::Matrix<double, 2, 3>* d_r, Eigen::Matrix<double, 2, 3>* d_p,
                  Eigen::Matrix<double, 2, 6>* d_body, Eigen::Matrix<double, 2, 6>* d_chain) {
  const typename Cal::DataVec data = params.head<N>();
  const Cal cal(data, /*normalize=*/false);
  Eigen::Vector2d e;
  double valid = 0;
  generated(r, p, T_cam0_body, T_cam_cam0, cal, p_world, pixel, kEpsilon, &e, &valid, d_r, d_p,
            d_body, d_chain);
  if (valid < 0.5 || !e.allFinite()) return false;
  if (residual) *residual = e;
  return true;
}

}  // namespace

bool Lens::BodyResidual(const Eigen::Vector3d& r_world_body, const Eigen::Vector3d& p_world_body,
                        const sym::Pose3d& T_cam0_body, const sym::Pose3d& T_cam_cam0,
                        const Eigen::Vector3d& p_world, const Eigen::Vector2d& pixel,
                        Eigen::Vector2d* residual, Eigen::Matrix<double, 2, 3>* d_r,
                        Eigen::Matrix<double, 2, 3>* d_p, Eigen::Matrix<double, 2, 6>* d_body,
                        Eigen::Matrix<double, 2, 6>* d_chain) const {
#define VIO_BODY_RESIDUAL(CAL, N, FUNCTION)                                                  \
  return EvaluateBody<CAL, N>([](auto&&... a) { vio_gen::FUNCTION<double>(a...); }, params, \
                              r_world_body, p_world_body, T_cam0_body, T_cam_cam0, p_world,  \
                              pixel, residual, d_r, d_p, d_body, d_chain)
  switch (type) {
    case CameraModelType::kPinhole:
      VIO_BODY_RESIDUAL(sym::LinearCameraCal<double>, 4, ImuCameraReprojectionPinhole);
    case CameraModelType::kBrownRadial:
      VIO_BODY_RESIDUAL(sym::PolynomialCameraCal<double>, 8, ImuCameraReprojectionRadial);
    case CameraModelType::kKannalaBrandt:
      VIO_BODY_RESIDUAL(sym::SphericalCameraCal<double>, 11, ImuCameraReprojectionFisheye);
    case CameraModelType::kDoubleSphere:
      VIO_BODY_RESIDUAL(sym::DoubleSphereCameraCal<double>, 6, ImuCameraReprojectionDs);
  }
#undef VIO_BODY_RESIDUAL
  return false;
}

std::optional<CameraModelType> Lens::TypeFromKalibrModel(const std::string& name) {
  if (name == "pinhole-none") return CameraModelType::kPinhole;
  if (name == "pinhole-radial") return CameraModelType::kBrownRadial;
  if (name == "pinhole-equi") return CameraModelType::kKannalaBrandt;
  if (name == "ds-none") return CameraModelType::kDoubleSphere;
  return std::nullopt;
}

std::string Lens::KalibrModel(CameraModelType type) {
  switch (type) {
    case CameraModelType::kPinhole:
      return "pinhole-none";
    case CameraModelType::kBrownRadial:
      return "pinhole-radial";
    case CameraModelType::kKannalaBrandt:
      return "pinhole-equi";
    case CameraModelType::kDoubleSphere:
      return "ds-none";
  }
  return "unknown";
}

Lens Lens::Initial(CameraModelType type, int width, int height, double focal) {
  Lens lens;
  lens.type = type;
  lens.width = width;
  lens.height = height;
  const double cx = 0.5 * (width - 1);
  const double cy = 0.5 * (height - 1);
  switch (type) {
    case CameraModelType::kPinhole:
      lens.params = (Eigen::VectorXd(4) << focal, focal, cx, cy).finished();
      break;
    case CameraModelType::kBrownRadial:
      lens.params = Eigen::VectorXd::Zero(8);
      break;
    case CameraModelType::kKannalaBrandt:
      lens.params = Eigen::VectorXd::Zero(11);
      break;
    case CameraModelType::kDoubleSphere:
      lens.params = (Eigen::VectorXd(6) << focal, focal, cx, cy, 0.0, 0.5).finished();
      break;
  }
  lens.params.head<4>() << focal, focal, cx, cy;
  lens.UpdateCriticalRadius();
  return lens;
}

Lens Lens::FromKalibr(const std::string& camera_model, const std::string& distortion_model,
                      const std::vector<double>& intrinsics,
                      const std::vector<double>& distortion, int width, int height) {
  const auto require = [&](bool ok) {
    if (!ok) {
      throw std::runtime_error("unsupported or malformed camchain camera: camera_model " +
                               camera_model + ", distortion_model " + distortion_model);
    }
  };
  Lens lens;
  lens.width = width;
  lens.height = height;
  if (camera_model == "ds") {
    require(distortion_model == "none" && intrinsics.size() == 6);
    lens.type = CameraModelType::kDoubleSphere;
    lens.params = (Eigen::VectorXd(6) << intrinsics[2], intrinsics[3], intrinsics[4],
                   intrinsics[5], intrinsics[0], intrinsics[1])
                      .finished();
  } else {
    require(camera_model == "pinhole" && intrinsics.size() == 4);
    if (distortion_model == "none") {
      lens.type = CameraModelType::kPinhole;
      lens.params = Eigen::VectorXd(4);
    } else if (distortion_model == "radial") {
      require(distortion.size() == 3);
      lens.type = CameraModelType::kBrownRadial;
      lens.params = Eigen::VectorXd::Zero(8);
      for (int i = 0; i < 3; ++i) lens.params(5 + i) = distortion[i];
    } else if (distortion_model == "equidistant") {
      require(distortion.size() == 4);
      lens.type = CameraModelType::kKannalaBrandt;
      lens.params = Eigen::VectorXd::Zero(11);
      for (int i = 0; i < 4; ++i) lens.params(5 + i) = distortion[i];
    } else {
      require(false);
    }
    lens.params.head<4>() << intrinsics[0], intrinsics[1], intrinsics[2], intrinsics[3];
  }
  lens.UpdateCriticalRadius();
  return lens;
}

std::vector<bool> Lens::FreeParameters() const {
  std::vector<bool> free(params.size(), true);
  if (const int critical = CriticalIndex(type); critical >= 0) free[critical] = false;
  // Kalibr's equidistant model has no tangential terms; keep ours comparable.
  if (type == CameraModelType::kKannalaBrandt) free[9] = free[10] = false;
  return free;
}

void Lens::UpdateCriticalRadius() {
  const int critical = CriticalIndex(type);
  if (critical < 0) return;
  const Intrinsics intrinsics{params(0), params(1), params(2), params(3)};
  params(critical) =
      ComputeCriticalRadius(type, DistortionCoeffs(type, params), intrinsics, width, height);
}

CameraModel Lens::ToCameraModel() const {
  CameraModel model;
  model.width = width;
  model.height = height;
  model.intrinsics = {params(0), params(1), params(2), params(3)};
  model.distortion.type = type;
  model.distortion.coeffs = DistortionCoeffs(type, params);
  const int critical = CriticalIndex(type);
  model.distortion.critical_radius =
      critical >= 0 ? params(critical)
                    : ComputeCriticalRadius(type, model.distortion.coeffs, model.intrinsics,
                                            width, height);
  return model;
}

bool Lens::Residual(const sym::Pose3d& T_cam0_target, const sym::Pose3d& T_cam_cam0,
                    const Eigen::Vector3d& p_target, const Eigen::Vector2d& pixel,
                    Eigen::Vector2d* residual, Eigen::MatrixXd* d_target_pose,
                    Eigen::MatrixXd* d_camera_pose, Eigen::MatrixXd* d_params) const {
  switch (type) {
    case CameraModelType::kPinhole:
      return Evaluate<sym::LinearCameraCal<double>, 4>(
          [](auto&&... a) { vio_gen::CalibReprojectionPinhole<double>(a...); }, params,
          T_cam0_target, T_cam_cam0, p_target, pixel, residual, d_target_pose, d_camera_pose,
          d_params);
    case CameraModelType::kBrownRadial:
      return Evaluate<sym::PolynomialCameraCal<double>, 8>(
          [](auto&&... a) { vio_gen::CalibReprojectionRadial<double>(a...); }, params,
          T_cam0_target, T_cam_cam0, p_target, pixel, residual, d_target_pose, d_camera_pose,
          d_params);
    case CameraModelType::kKannalaBrandt:
      return Evaluate<sym::SphericalCameraCal<double>, 11>(
          [](auto&&... a) { vio_gen::CalibReprojectionFisheye<double>(a...); }, params,
          T_cam0_target, T_cam_cam0, p_target, pixel, residual, d_target_pose, d_camera_pose,
          d_params);
    case CameraModelType::kDoubleSphere:
      return Evaluate<sym::DoubleSphereCameraCal<double>, 6>(
          [](auto&&... a) { vio_gen::CalibReprojectionDs<double>(a...); }, params,
          T_cam0_target, T_cam_cam0, p_target, pixel, residual, d_target_pose, d_camera_pose,
          d_params);
  }
  return false;
}

std::string Lens::KalibrCameraModel() const {
  return type == CameraModelType::kDoubleSphere ? "ds" : "pinhole";
}

std::string Lens::KalibrDistortionModel() const {
  switch (type) {
    case CameraModelType::kBrownRadial:
      return "radial";
    case CameraModelType::kKannalaBrandt:
      return "equidistant";
    default:
      return "none";
  }
}

std::vector<double> Lens::KalibrIntrinsics() const {
  if (type == CameraModelType::kDoubleSphere) {
    // Kalibr's double sphere order: [xi alpha fu fv pu pv].
    return {params(4), params(5), params(0), params(1), params(2), params(3)};
  }
  return {params(0), params(1), params(2), params(3)};
}

std::vector<double> Lens::KalibrDistortion() const {
  switch (type) {
    case CameraModelType::kBrownRadial:
      return {params(5), params(6), params(7)};
    case CameraModelType::kKannalaBrandt:
      return {params(5), params(6), params(7), params(8)};
    default:
      return {};
  }
}

}  // namespace vio::calib
