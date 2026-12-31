// Copyright (c) 2026 hybrid_vio
#include "vio/calibration/camera_calibrator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>

#include "vio/common/camera.hpp"

namespace vio::calib {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

// Corners further than this off the optical axis are left out of PnP: PnP works on
// normalised image coordinates x/z, y/z, which blow up towards 90 degrees.  Kalibr uses the
// same 80 degree cut.
const double kMinBearingZ = std::cos(80.0 * M_PI / 180.0);

double Median(std::vector<double> values) {
  if (values.empty()) return kInf;
  const auto middle = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

void ClampLens(Lens* lens) {
  if (lens->type == CameraModelType::kDoubleSphere) {
    // alpha outside [0, 1) is not a lens; the generated model guards the division but a
    // step that lands there would only be undone by the next one.
    lens->params(5) = std::clamp(lens->params(5), 0.0, 0.999);
  }
  lens->UpdateCriticalRadius();
}

/// Maps a lens's free-parameter covariance diagonal to Kalibr's intrinsics/distortion order.
void LensStd(const Lens& lens, const std::vector<double>& free_std, CameraResult* out) {
  std::vector<double> by_index(lens.params.size(), 0.0);
  const std::vector<bool> free = lens.FreeParameters();
  std::size_t next = 0;
  for (std::size_t i = 0; i < free.size(); ++i) {
    if (free[i] && next < free_std.size()) by_index[i] = free_std[next++];
  }
  switch (lens.type) {
    case CameraModelType::kDoubleSphere:
      out->intrinsics_std = {by_index[4], by_index[5], by_index[0],
                             by_index[1], by_index[2], by_index[3]};
      break;
    case CameraModelType::kBrownRadial:
      out->intrinsics_std = {by_index[0], by_index[1], by_index[2], by_index[3]};
      out->distortion_std = {by_index[5], by_index[6], by_index[7]};
      break;
    case CameraModelType::kKannalaBrandt:
      out->intrinsics_std = {by_index[0], by_index[1], by_index[2], by_index[3]};
      out->distortion_std = {by_index[5], by_index[6], by_index[7], by_index[8]};
      break;
    case CameraModelType::kPinhole:
      out->intrinsics_std = {by_index[0], by_index[1], by_index[2], by_index[3]};
      break;
  }
}

/// Component-wise median of rotation vectors and translations, as Kalibr seeds a baseline:
/// robust to the few views whose PnP flipped or was poorly conditioned.
sym::Pose3d MedianPose(const std::vector<sym::Pose3d>& poses) {
  std::array<std::vector<double>, 6> components;
  for (const auto& pose : poses) {
    const Eigen::Vector3d r = pose.Rotation().ToTangent();
    const Eigen::Vector3d t = pose.Position();
    for (int k = 0; k < 3; ++k) {
      components[k].push_back(r(k));
      components[3 + k].push_back(t(k));
    }
  }
  Eigen::Vector3d r, t;
  for (int k = 0; k < 3; ++k) {
    r(k) = Median(components[k]);
    t(k) = Median(components[3 + k]);
  }
  return sym::Pose3d(sym::Rot3d::FromTangent(r), t);
}

struct Corner {
  int camera;
  Timestamp stamp;
  int point;
  Eigen::Vector2d pixel;
  bool outlier{false};
};

}  // namespace

std::optional<sym::Pose3d> EstimateTargetPose(const Camera& camera, const AprilGrid& grid,
                                              const GridObservation& observation) {
  std::vector<cv::Point3d> object;
  std::vector<cv::Point2d> normalized;
  for (std::size_t i = 0; i < observation.ids.size(); ++i) {
    const auto bearing = camera.UnprojectExact(observation.pixels[i]);
    if (!bearing || bearing->z() < kMinBearingZ) continue;
    const Eigen::Vector3d& p = grid.Points()[observation.ids[i]];
    object.emplace_back(p.x(), p.y(), p.z());
    normalized.emplace_back(bearing->x() / bearing->z(), bearing->y() / bearing->z());
  }
  if (object.size() < 8) return std::nullopt;

  cv::Mat rvec, tvec;
  const cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
  if (!cv::solvePnP(object, normalized, K, cv::noArray(), rvec, tvec, false,
                    cv::SOLVEPNP_IPPE)) {
    return std::nullopt;
  }
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  Eigen::Matrix3d rotation;
  Eigen::Vector3d translation;
  cv::cv2eigen(R, rotation);
  cv::cv2eigen(tvec, translation);
  if (!rotation.allFinite() || !translation.allFinite() || translation.z() <= 0) {
    return std::nullopt;
  }
  return sym::Pose3d(sym::Rot3d::FromRotationMatrix(rotation), translation);
}

CameraCalibrator::CameraCalibrator(const AprilGrid& grid, CalibratorOptions options)
    : grid_(grid), options_(std::move(options)) {}

double CameraCalibrator::MedianError(const Lens& lens, const sym::Pose3d& T_cam_target,
                                     const GridObservation& observation) const {
  std::vector<double> errors;
  const sym::Pose3d identity;
  for (std::size_t i = 0; i < observation.ids.size(); ++i) {
    Eigen::Vector2d r;
    if (lens.Residual(T_cam_target, identity, grid_.Points()[observation.ids[i]],
                      observation.pixels[i], &r, nullptr, nullptr, nullptr)) {
      errors.push_back(r.norm());
    }
  }
  return errors.size() < observation.ids.size() / 2 ? kInf : Median(errors);
}

std::optional<CameraCalibrator::Initialization> CameraCalibrator::InitializeCamera(
    const CameraFrames& camera, CameraModelType model) const {
  // The views with the most corners constrain the focal length best.
  std::vector<const GridObservation*> views;
  for (const auto& [stamp, observation] : camera.frames) views.push_back(&observation);
  std::sort(views.begin(), views.end(),
            [](const auto* a, const auto* b) { return a->ids.size() > b->ids.size(); });
  if (views.size() > static_cast<std::size_t>(options_.focal_search_views)) {
    views.resize(options_.focal_search_views);
  }
  if (views.size() < 3) return std::nullopt;

  // A focal length search rather than Kalibr's vanishing-point initializer: every model
  // here is scored the same way -- PnP through the candidate lens, reprojection error with
  // the full model -- so one routine seeds pinhole, Kannala-Brandt and double sphere alike.
  // The range spans a 200+ degree fisheye (f ~ 0.1 w) to a narrow lens (f ~ 2.5 w).
  constexpr int kCandidates = 48;
  double best_focal = 0, best_score = kInf;
  for (int k = 0; k < kCandidates; ++k) {
    const double focal =
        camera.width * 0.08 * std::pow(2.5 / 0.08, static_cast<double>(k) / (kCandidates - 1));
    const Lens lens = Lens::Initial(model, camera.width, camera.height, focal);
    const Camera candidate(lens.ToCameraModel(), /*build_unproject_grid=*/false);
    std::vector<double> scores;
    for (const auto* view : views) {
      const auto pose = EstimateTargetPose(candidate, grid_, *view);
      scores.push_back(pose ? MedianError(lens, *pose, *view) : kInf);
    }
    const double score = Median(scores);
    if (score < best_score) {
      best_score = score;
      best_focal = focal;
    }
  }
  if (!std::isfinite(best_score)) return std::nullopt;

  Initialization init;
  init.lens = Lens::Initial(model, camera.width, camera.height, best_focal);
  {
    const Camera seed(init.lens.ToCameraModel(), false);
    for (const auto& [stamp, observation] : camera.frames) {
      if (auto pose = EstimateTargetPose(seed, grid_, observation)) {
        init.T_cam_target[stamp] = *pose;
      }
    }
  }
  if (options_.verbose) {
    std::printf("  %s: focal %.1f px (median error %.2f px), %zu of %zu frames posed\n",
                Lens::KalibrModel(model).c_str(), best_focal, best_score,
                init.T_cam_target.size(), camera.frames.size());
  }

  Problem problem;
  Block* lens_block = problem.AddVector(&init.lens.params, [&] { ClampLens(&init.lens); });
  const std::vector<bool> free = init.lens.FreeParameters();
  for (std::size_t i = 0; i < free.size(); ++i) lens_block->SetActive(i, free[i]);

  const double inv_sigma = 1.0 / options_.pixel_sigma;
  const sym::Pose3d identity;
  for (auto& [stamp, pose] : init.T_cam_target) {
    Block* pose_block = problem.AddPose(&pose);
    const GridObservation& observation = camera.frames.at(stamp);
    for (std::size_t i = 0; i < observation.ids.size(); ++i) {
      const Eigen::Vector3d p = grid_.Points()[observation.ids[i]];
      const Eigen::Vector2d pixel = observation.pixels[i];
      const sym::Pose3d* T = &pose;
      const Lens* lens = &init.lens;
      problem.AddResidual({{pose_block, lens_block}, 2,
                           [=](VecX* r, std::vector<MatX>* J) {
                             Eigen::Vector2d e;
                             MatX dT, dP;
                             if (!lens->Residual(*T, identity, p, pixel, &e,
                                                 J ? &dT : nullptr, nullptr,
                                                 J ? &dP : nullptr)) {
                               return false;
                             }
                             *r = e * inv_sigma;
                             if (J) {
                               (*J)[0] = dT * inv_sigma;
                               (*J)[1] = dP * inv_sigma;
                             }
                             return true;
                           }});
    }
  }
  SolverOptions solver;
  solver.max_iterations = options_.max_iterations;
  const SolverSummary summary = problem.Solve(solver);
  if (options_.verbose) {
    std::printf("  single-camera solve: cost %.4g -> %.4g in %d iterations\n",
                summary.initial_cost, summary.final_cost, summary.iterations);
  }
  return init;
}

CalibrationResult CameraCalibrator::Calibrate(const std::vector<CameraFrames>& cameras) const {
  const std::size_t n = cameras.size();
  if (n == 0 || options_.models.size() != n) {
    throw std::runtime_error("CameraCalibrator: need one model per camera");
  }

  CalibrationResult result;
  result.cameras.resize(n);
  result.T_cam_cam0.assign(n, sym::Pose3d());
  result.baseline_std.assign(n, Eigen::Matrix<double, 6, 1>::Zero());

  // --- each camera on its own -----------------------------------------------------------
  std::vector<Initialization> init(n);
  for (std::size_t c = 0; c < n; ++c) {
    if (options_.verbose) std::printf("camera %zu (%s)\n", c, cameras[c].topic.c_str());
    auto camera_init = InitializeCamera(cameras[c], options_.models[c]);
    if (!camera_init) {
      throw std::runtime_error("camera " + std::to_string(c) + " (" + cameras[c].topic +
                               "): could not initialise -- fewer than 3 usable views of the "
                               "target, or no focal length fits them");
    }
    init[c] = std::move(*camera_init);
  }

  // --- baselines, seeded via maximum-overlap spanning tree rooted at cam0 ----------------
  // Supports both 2-cam stereo and 4-cam multi-view rigs where distant cameras (e.g. cam0
  // and cam3 at 122 deg) have zero mutual overlap and connect via intermediate cameras.
  std::vector<bool> connected(n, false);
  connected[0] = true;
  for (std::size_t step = 1; step < n; ++step) {
    int best_c = -1;
    int best_parent = -1;
    std::vector<sym::Pose3d> best_relative;
    for (std::size_t c = 0; c < n; ++c) {
      if (connected[c]) continue;
      for (std::size_t p = 0; p < n; ++p) {
        if (!connected[p]) continue;
        std::vector<sym::Pose3d> relative;
        for (const auto& [stamp, T_cp_t] : init[p].T_cam_target) {
          const auto it = init[c].T_cam_target.find(stamp);
          if (it != init[c].T_cam_target.end()) relative.push_back(it->second * T_cp_t.Inverse());
        }
        if (relative.size() > best_relative.size()) {
          best_relative = std::move(relative);
          best_c = static_cast<int>(c);
          best_parent = static_cast<int>(p);
        }
      }
    }
    if (best_c < 0 || best_relative.size() < 3) {
      std::string missing;
      for (std::size_t c = 0; c < n; ++c) {
        if (!connected[c]) {
          if (!missing.empty()) missing += ", ";
          missing += std::to_string(c);
        }
      }
      throw std::runtime_error("camera(s) [" + missing + "] share fewer than 3 simultaneous "
                               "target frames with any connected camera (best=" +
                               std::to_string(best_relative.size()) +
                               "); at least 3 shared frames along a connected chain are required");
    }
    const sym::Pose3d T_c_p = MedianPose(best_relative);
    result.T_cam_cam0[best_c] = T_c_p * result.T_cam_cam0[best_parent];
    connected[best_c] = true;
    if (options_.verbose) {
      std::printf("  seeded cam%d <- cam%d (%zu shared views)\n", best_c, best_parent,
                  best_relative.size());
    }
  }

  // --- one target pose per frame, from whichever camera saw it --------------------------
  for (std::size_t c = 0; c < n; ++c) {
    for (const auto& [stamp, T_c_t] : init[c].T_cam_target) {
      if (!result.T_cam0_target.count(stamp)) {
        result.T_cam0_target[stamp] = result.T_cam_cam0[c].Inverse() * T_c_t;
      }
    }
  }

  std::vector<Lens> lenses(n);
  for (std::size_t c = 0; c < n; ++c) lenses[c] = init[c].lens;

  std::vector<Corner> corners;
  for (std::size_t c = 0; c < n; ++c) {
    for (const auto& [stamp, observation] : cameras[c].frames) {
      if (!result.T_cam0_target.count(stamp)) continue;
      for (std::size_t i = 0; i < observation.ids.size(); ++i) {
        corners.push_back({static_cast<int>(c), stamp, observation.ids[i],
                           observation.pixels[i]});
      }
    }
  }

  const double inv_sigma = 1.0 / options_.pixel_sigma;
  const sym::Pose3d identity;

  // --- joint solve, with outlier rejection between rounds -------------------------------
  std::vector<Block*> covariance_blocks;
  std::vector<Block*> lens_blocks(n, nullptr), baseline_blocks(n, nullptr);
  for (int round = 0; round <= options_.outlier_rounds; ++round) {
    Problem problem;
    for (std::size_t c = 0; c < n; ++c) {
      Lens* lens = &lenses[c];
      lens_blocks[c] = problem.AddVector(&lens->params, [lens] { ClampLens(lens); });
      const std::vector<bool> free = lens->FreeParameters();
      for (std::size_t i = 0; i < free.size(); ++i) lens_blocks[c]->SetActive(i, free[i]);
      if (c > 0) baseline_blocks[c] = problem.AddPose(&result.T_cam_cam0[c]);
    }
    // Only include target poses constrained by >= 4 inlier corners (a 6-DoF pose with
    // 0..3 surviving corners after outlier rejection makes the undamped Hessian singular
    // and causes LM oscillation & Covariance() failure).
    std::map<Timestamp, int> stamp_inliers;
    for (const Corner& corner : corners) {
      if (!corner.outlier) ++stamp_inliers[corner.stamp];
    }
    for (Corner& corner : corners) {
      if (!corner.outlier && stamp_inliers[corner.stamp] < 4) corner.outlier = true;
    }
    std::map<Timestamp, Block*> pose_blocks;
    for (auto& [stamp, pose] : result.T_cam0_target) {
      if (stamp_inliers[stamp] >= 4) pose_blocks[stamp] = problem.AddPose(&pose);
    }

    for (const Corner& corner : corners) {
      if (corner.outlier || !pose_blocks.count(corner.stamp)) continue;
      const int c = corner.camera;
      const Lens* lens = &lenses[c];
      const sym::Pose3d* T_target = &result.T_cam0_target.at(corner.stamp);
      const sym::Pose3d* T_cam = c > 0 ? &result.T_cam_cam0[c] : &identity;
      const Eigen::Vector3d p = grid_.Points()[corner.point];
      const Eigen::Vector2d pixel = corner.pixel;
      std::vector<Block*> blocks = {pose_blocks.at(corner.stamp), lens_blocks[c]};
      if (c > 0) blocks.push_back(baseline_blocks[c]);
      problem.AddResidual({blocks, 2, [=](VecX* r, std::vector<MatX>* J) {
                             Eigen::Vector2d e;
                             MatX dT, dP, dE;
                             if (!lens->Residual(*T_target, *T_cam, p, pixel, &e,
                                                 J ? &dT : nullptr, J && c > 0 ? &dE : nullptr,
                                                 J ? &dP : nullptr)) {
                               return false;
                             }
                             *r = e * inv_sigma;
                             if (J) {
                               (*J)[0] = dT * inv_sigma;
                               (*J)[1] = dP * inv_sigma;
                               if (c > 0) (*J)[2] = dE * inv_sigma;
                             }
                             return true;
                           }});
    }

    SolverOptions solver;
    solver.max_iterations = options_.max_iterations;
    solver.verbose = options_.verbose;
    result.summary = problem.Solve(solver);
    if (options_.verbose) {
      std::printf("joint solve (round %d): cost %.6g -> %.6g, %d iterations, %d corners\n",
                  round, result.summary.initial_cost, result.summary.final_cost,
                  result.summary.iterations, result.summary.residuals_used);
    }

    // Errors of every corner at this solution, outliers included, for the gate and report.
    std::vector<Eigen::Vector2d> errors(corners.size(), Eigen::Vector2d::Constant(kInf));
    for (std::size_t k = 0; k < corners.size(); ++k) {
      const Corner& corner = corners[k];
      const int c = corner.camera;
      Eigen::Vector2d e;
      if (lenses[c].Residual(result.T_cam0_target.at(corner.stamp),
                             c > 0 ? result.T_cam_cam0[c] : identity,
                             grid_.Points()[corner.point], corner.pixel, &e, nullptr, nullptr,
                             nullptr)) {
        errors[k] = e;
      }
    }

    const bool last = round == options_.outlier_rounds;
    if (!last) {
      // Kalibr's gate: a corner whose error on either axis exceeds k standard deviations of
      // that camera's errors.  Per camera because the cameras need not share a noise level.
      bool removed = false;
      for (std::size_t c = 0; c < n; ++c) {
        std::vector<Eigen::Vector2d> inlier_errors;
        for (std::size_t k = 0; k < corners.size(); ++k) {
          if (corners[k].camera == static_cast<int>(c) && !corners[k].outlier &&
              errors[k].allFinite()) {
            inlier_errors.push_back(errors[k]);
          }
        }
        if (inlier_errors.size() < 10) continue;
        Eigen::Vector2d mean = Eigen::Vector2d::Zero(), var = Eigen::Vector2d::Zero();
        for (const auto& e : inlier_errors) mean += e;
        mean /= static_cast<double>(inlier_errors.size());
        for (const auto& e : inlier_errors) var += (e - mean).cwiseAbs2();
        const Eigen::Vector2d sigma =
            (var / static_cast<double>(inlier_errors.size())).cwiseSqrt();
        for (std::size_t k = 0; k < corners.size(); ++k) {
          if (corners[k].camera != static_cast<int>(c) || corners[k].outlier) continue;
          const Eigen::Vector2d& e = errors[k];
          if (!e.allFinite() || std::abs(e.x()) > options_.outlier_sigma * sigma.x() ||
              std::abs(e.y()) > options_.outlier_sigma * sigma.y()) {
            corners[k].outlier = true;
            removed = true;
          }
        }
      }
      if (!removed) round = options_.outlier_rounds - 1;  // nothing changed: go to the end
      continue;
    }

    // --- final round: statistics, uncertainty, records ----------------------------------
    for (std::size_t c = 0; c < n; ++c) {
      CameraResult& out = result.cameras[c];
      out.lens = lenses[c];
      std::vector<Eigen::Vector2d> inlier_errors;
      std::map<Timestamp, bool> views;
      for (std::size_t k = 0; k < corners.size(); ++k) {
        if (corners[k].camera != static_cast<int>(c)) continue;
        if (corners[k].outlier) {
          ++out.outliers;
        } else if (errors[k].allFinite()) {
          inlier_errors.push_back(errors[k]);
          views[corners[k].stamp] = true;
        }
      }
      out.corners = static_cast<int>(inlier_errors.size());
      out.views = static_cast<int>(views.size());
      if (!inlier_errors.empty()) {
        Eigen::Vector2d mean = Eigen::Vector2d::Zero(), var = Eigen::Vector2d::Zero();
        for (const auto& e : inlier_errors) mean += e;
        mean /= static_cast<double>(inlier_errors.size());
        for (const auto& e : inlier_errors) var += (e - mean).cwiseAbs2();
        out.error_mean = mean;
        out.error_std = (var / static_cast<double>(inlier_errors.size())).cwiseSqrt();
      }
    }
    for (std::size_t k = 0; k < corners.size(); ++k) {
      result.corners.push_back({corners[k].camera, corners[k].stamp, corners[k].point,
                                corners[k].pixel, errors[k], corners[k].outlier});
    }

    std::vector<Block*> wanted;
    for (std::size_t c = 0; c < n; ++c) wanted.push_back(lens_blocks[c]);
    for (std::size_t c = 1; c < n; ++c) wanted.push_back(baseline_blocks[c]);
    result.covariance = problem.Covariance(wanted);
    const auto& covariance = result.covariance;
    if (!covariance.size() || !covariance.allFinite() || covariance.diagonal().minCoeff() <= 0)
      throw std::runtime_error("Singular stereo covariance. Check target coverage and pose diversity.");
    {
      int offset = 0;
      for (std::size_t c = 0; c < n; ++c) {
        const int dim = lens_blocks[c]->ActiveDim();
        std::vector<double> sigma(dim);
        for (int i = 0; i < dim; ++i) {
          sigma[i] = std::sqrt(std::max(covariance(offset + i, offset + i), 0.0));
        }
        LensStd(lenses[c], sigma, &result.cameras[c]);
        offset += dim;
      }
      for (std::size_t c = 1; c < n; ++c) {
        for (int i = 0; i < 6; ++i) {
          result.baseline_std[c](i) =
              std::sqrt(std::max(covariance(offset + i, offset + i), 0.0));
        }
        offset += 6;
      }
    }
  }
  return result;
}

}  // namespace vio::calib
