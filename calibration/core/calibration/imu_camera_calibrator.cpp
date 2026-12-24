// Copyright (c) 2026 hybrid_vio
#include "vio/calibration/imu_camera_calibrator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <stdexcept>

#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <vio_gen/imu_calib_accel.h>
#include <vio_gen/imu_calib_gyro.h>

#include "vio/calibration/bspline.hpp"
#include "vio/common/camera.hpp"

namespace vio::calib {
namespace {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Mat23 = Eigen::Matrix<double, 2, 3>;
using Mat26 = Eigen::Matrix<double, 2, 6>;

constexpr double kEpsilon = 1e-9;
// A view whose refined pose still misses its corners by this much is a bad detection or a
// PnP that flipped, not a view worth fitting a trajectory to.
constexpr double kMaxViewError = 5.0;  // [px]
// The camera trajectory used for initialization is only trusted this close to a view.
constexpr double kMaxViewGap = 0.15;  // [s]
// Weight of the second-difference penalty in initial spline fits: small against the data,
// enough to pin coefficients no sample reaches.
constexpr double kSmoothing = 1e-2;

/// One view of the target: which camera, when (its own capture clock), and the pose.
struct View {
  int camera{0};
  double time{0};
  const GridObservation* observation{nullptr};
  sym::Pose3d T_cam_target;
  Timestamp stamp;
};

/// log(R), picking whichever 2 pi alias lies nearest `previous`, so a sequence of rotation
/// vectors stays continuous through 180 degrees.
Vec3 ContinuousLog(const sym::Rot3d& R, const Vec3& previous) {
  const Vec3 r = R.ToTangent(kEpsilon);
  const double angle = r.norm();
  if (angle < 1e-6) return r;
  Vec3 best = r;
  for (const double k : {-1.0, 1.0}) {
    const Vec3 alias = r + k * 2.0 * M_PI * r / angle;
    if ((alias - previous).norm() < (best - previous).norm()) best = alias;
  }
  return best;
}

double Median(std::vector<double> values) {
  if (values.empty()) return std::numeric_limits<double>::infinity();
  const auto middle = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

/// Gauss-Legendre nodes and weights on [0, 1].
void GaussLegendre(int n, std::vector<double>* nodes, std::vector<double>* weights) {
  nodes->resize(n);
  weights->resize(n);
  for (int i = 0; i < n; ++i) {
    double x = std::cos(M_PI * (i + 0.75) / (n + 0.5));
    double derivative = 1;
    for (int iteration = 0; iteration < 100; ++iteration) {
      double p1 = 1, p2 = 0;
      for (int j = 1; j <= n; ++j) {
        const double p3 = p2;
        p2 = p1;
        p1 = ((2.0 * j - 1.0) * x * p2 - (j - 1.0) * p3) / j;
      }
      derivative = n * (x * p1 - p2) / (x * x - 1.0);
      const double step = p1 / derivative;
      x -= step;
      if (std::abs(step) < 1e-15) break;
    }
    (*nodes)[i] = 0.5 * (x + 1.0);
    (*weights)[i] = 1.0 / ((1.0 - x * x) * derivative * derivative);
  }
}

/// Body-frame angular velocity of a pose spline x = [r; p] at t: the gyro model with zero
/// bias and a zero reading, so the kinematics live in one generated place.
Vec3 BodyRate(const UniformBSpline& spline, double t) {
  const Eigen::VectorXd x = spline.Evaluate(t, 0);
  const Eigen::VectorXd x_dot = spline.Evaluate(t, 1);
  Vec3 omega;
  vio_gen::ImuCalibGyro<double>(x.head<3>(), x_dot.head<3>(), Vec3::Zero(), Vec3::Zero(),
                                kEpsilon, &omega);
  return omega;
}

/// Least-squares spline through samples (t_i, x_i).  A light penalty on the coefficients'
/// second difference keeps knots that no sample reaches where their neighbours put them.
UniformBSpline FitSpline(int order, double knots_per_second, double t_begin, double t_end,
                         const std::vector<double>& times,
                         const std::vector<Eigen::VectorXd>& values) {
  const int dim = static_cast<int>(values.front().size());
  UniformBSpline spline =
      UniformBSpline::Spanning(order, dim, t_begin, t_end, 1.0 / knots_per_second);
  auto& coefficients = spline.coefficients();
  // Seed every coefficient with the nearest sample, so the damped solve starts close.
  for (int i = 0; i < spline.NumCoefficients(); ++i) {
    const double t = spline.TMin() + (i - (order - 1) / 2.0) * spline.dt();
    const auto it = std::lower_bound(times.begin(), times.end(), t);
    const std::size_t index =
        it == times.end() ? times.size() - 1 : static_cast<std::size_t>(it - times.begin());
    coefficients[i] = values[index];
  }

  Problem problem;
  std::vector<Block*> blocks;
  for (auto& c : coefficients) blocks.push_back(problem.AddVector(&c));
  for (std::size_t i = 0; i < times.size(); ++i) {
    if (!spline.Contains(times[i])) continue;
    const int s = spline.Segment(times[i]);
    const Eigen::VectorXd w = spline.Weights(times[i], 0);
    const Eigen::VectorXd target = values[i];
    std::vector<Block*> used(blocks.begin() + s, blocks.begin() + s + order);
    problem.AddResidual({used, dim, [&coefficients, s, w, target, order, dim](
                                        VecX* r, std::vector<MatX>* J) {
                           *r = -target;
                           for (int j = 0; j < order; ++j) *r += w(j) * coefficients[s + j];
                           if (J) {
                             for (int j = 0; j < order; ++j) {
                               (*J)[j] = w(j) * MatX::Identity(dim, dim);
                             }
                           }
                           return true;
                         }});
  }
  for (int i = 1; i + 1 < spline.NumCoefficients(); ++i) {
    problem.AddResidual({{blocks[i - 1], blocks[i], blocks[i + 1]}, dim,
                         [&coefficients, i, dim](VecX* r, std::vector<MatX>* J) {
                           *r = kSmoothing * (coefficients[i - 1] - 2.0 * coefficients[i] +
                                              coefficients[i + 1]);
                           if (J) {
                             (*J)[0] = kSmoothing * MatX::Identity(dim, dim);
                             (*J)[1] = -2.0 * kSmoothing * MatX::Identity(dim, dim);
                             (*J)[2] = kSmoothing * MatX::Identity(dim, dim);
                           }
                           return true;
                         }});
  }
  SolverOptions solver;
  solver.max_iterations = 10;
  problem.Solve(solver);
  return spline;
}

/// One camera's trajectory relative to the target, as a spline over [log R_anchor_cam;
/// p_anchor_cam].  The anchor is the camera's orientation at the middle view, so the
/// rotation vectors stay far from the 180-degree wrap: a camera facing the board sits near
/// 180 degrees in the board's own frame.
struct CameraTrajectory {
  sym::Rot3d R_target_anchor;
  UniformBSpline spline;
  std::vector<double> view_times;

  bool Covers(double t) const {
    if (!spline.Contains(t)) return false;
    const auto it = std::lower_bound(view_times.begin(), view_times.end(), t);
    double gap = std::numeric_limits<double>::infinity();
    if (it != view_times.end()) gap = std::min(gap, *it - t);
    if (it != view_times.begin()) gap = std::min(gap, t - *std::prev(it));
    return gap <= kMaxViewGap;
  }

  sym::Pose3d T_target_cam(double t) const {
    const Eigen::VectorXd x = spline.Evaluate(t);
    return sym::Pose3d(R_target_anchor * sym::Rot3d::FromTangent(x.head<3>(), kEpsilon),
                       R_target_anchor * Vec3(x.tail<3>()));
  }
};

struct PoseSample {
  double time{0};
  sym::Pose3d T_target_cam;
};

CameraTrajectory FitCameraTrajectory(std::vector<PoseSample> samples, double max_knots) {
  std::sort(samples.begin(), samples.end(),
            [](const PoseSample& a, const PoseSample& b) { return a.time < b.time; });
  CameraTrajectory trajectory;
  trajectory.R_target_anchor = samples[samples.size() / 2].T_target_cam.Rotation();
  const sym::Rot3d R_anchor_target = trajectory.R_target_anchor.Inverse();

  std::vector<double> times;
  std::vector<Eigen::VectorXd> values;
  Vec3 previous = Vec3::Zero();
  for (const PoseSample& sample : samples) {
    Eigen::VectorXd x(6);
    previous = ContinuousLog(R_anchor_target * sample.T_target_cam.Rotation(), previous);
    x << previous, R_anchor_target * sample.T_target_cam.Position();
    times.push_back(sample.time);
    values.push_back(x);
  }
  trajectory.view_times = times;
  // Half the frame rate while the target is in view -- not the average over the whole
  // recording, which the stretches without the target drag down until the spline can no
  // longer follow a hand-held sweep.  Several cameras seeing one frame share an instant, so
  // coincident samples do not count as spacing.
  std::vector<double> spacing;
  for (std::size_t i = 1; i < times.size(); ++i) {
    if (times[i] - times[i - 1] > 1e-3) spacing.push_back(times[i] - times[i - 1]);
  }
  const double knots = std::clamp(0.5 / Median(spacing), 2.0, max_knots);
  trajectory.spline = FitSpline(6, knots, times.front(), times.back(), times, values);
  return trajectory;
}

/// Kalibr's time-shift prior: the lag at which the camera's angular speed best correlates
/// with the gyro's.  Positive shift: t_imu = t_cam + shift.
double EstimateTimeShift(const CameraTrajectory& camera, const std::vector<double>& imu_times,
                         const std::vector<ImuMeasurement>& imu, double max_shift,
                         double* correlation) {
  std::vector<double> steps;
  for (std::size_t i = 1; i < imu_times.size(); ++i) steps.push_back(imu_times[i] - imu_times[i - 1]);
  const double h = Median(steps);
  const int n = static_cast<int>((imu_times.back() - imu_times.front()) / h) + 1;

  std::vector<double> gyro_speed(n), camera_speed(n, std::numeric_limits<double>::quiet_NaN());
  std::size_t next = 0;
  for (int k = 0; k < n; ++k) {
    const double t = imu_times.front() + k * h;
    while (next + 1 < imu_times.size() && imu_times[next + 1] < t) ++next;
    const std::size_t after = std::min(next + 1, imu_times.size() - 1);
    const double span = imu_times[after] - imu_times[next];
    const double a = span > 0 ? std::clamp((t - imu_times[next]) / span, 0.0, 1.0) : 0.0;
    gyro_speed[k] = (1 - a) * imu[next].gyro.norm() + a * imu[after].gyro.norm();
    if (camera.Covers(t)) camera_speed[k] = BodyRate(camera.spline, t).norm();
  }

  const int max_lag = static_cast<int>(max_shift / h);
  std::vector<double> scores(2 * max_lag + 1, -2.0);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
  for (int lag = -max_lag; lag <= max_lag; ++lag) {
    double sa = 0, sb = 0, saa = 0, sbb = 0, sab = 0;
    int count = 0;
    for (int k = std::max(0, lag); k < n && k - lag < n; ++k) {
      const double b = camera_speed[k - lag];
      if (std::isnan(b)) continue;
      const double a = gyro_speed[k];
      sa += a;
      sb += b;
      saa += a * a;
      sbb += b * b;
      sab += a * b;
      ++count;
    }
    if (count < 2.0 / h) continue;  // under two seconds of overlap says nothing
    const double cov = sab / count - (sa / count) * (sb / count);
    const double var_a = saa / count - (sa / count) * (sa / count);
    const double var_b = sbb / count - (sb / count) * (sb / count);
    if (var_a > 0 && var_b > 0) scores[lag + max_lag] = cov / std::sqrt(var_a * var_b);
  }
  const int best = static_cast<int>(std::max_element(scores.begin(), scores.end()) - scores.begin());
  *correlation = scores[best];
  if (*correlation <= -1.0) throw std::runtime_error("no overlap between the camera and IMU streams");
  double refine = 0;
  if (best > 0 && best + 1 < static_cast<int>(scores.size())) {
    const double left = scores[best - 1], centre = scores[best], right = scores[best + 1];
    const double curvature = left - 2 * centre + right;
    if (curvature < 0) refine = 0.5 * (left - right) / curvature;
  }
  return (best - max_lag + refine) * h;
}

/// Kalibr's orientation prior: R_cam_imu and a constant gyro bias with
/// omega_cam = R (omega_imu - bias), alternating a closed-form rotation (Kabsch) and the bias.
void EstimateRotation(const std::vector<Vec3>& omega_cam, const std::vector<Vec3>& omega_imu,
                      Mat3* R_cam_imu, Vec3* bias) {
  *bias = Vec3::Zero();
  for (int iteration = 0; iteration < 20; ++iteration) {
    Mat3 M = Mat3::Zero();
    for (std::size_t i = 0; i < omega_cam.size(); ++i) {
      M += omega_cam[i] * (omega_imu[i] - *bias).transpose();
    }
    const Eigen::JacobiSVD<Mat3> svd(M, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Vec3 singular = svd.singularValues();
    if (iteration == 0 && singular(2) < 0.02 * singular(0)) {
      throw std::runtime_error(
          "the recording rotates about fewer than three axes, so the camera-IMU rotation is "
          "not observable: re-record, turning the rig about all three of its axes");
    }
    Mat3 D = Mat3::Identity();
    D(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant() < 0 ? -1 : 1;
    *R_cam_imu = svd.matrixU() * D * svd.matrixV().transpose();
    Vec3 sum = Vec3::Zero();
    for (std::size_t i = 0; i < omega_cam.size(); ++i) {
      sum += omega_imu[i] - R_cam_imu->transpose() * omega_cam[i];
    }
    *bias = sum / static_cast<double>(omega_cam.size());
  }
}

/// PnP, then a pose-only refinement through the fixed lens; nullopt if the view is bad.
std::optional<sym::Pose3d> PoseView(const Lens& lens, const Camera& camera,
                                    const AprilGrid& grid, const GridObservation& observation,
                                    double pixel_sigma) {
  auto pose = EstimateTargetPose(camera, grid, observation);
  if (!pose) return std::nullopt;
  const sym::Pose3d identity;
  Problem problem;
  Block* block = problem.AddPose(&*pose);
  const double inv_sigma = 1.0 / pixel_sigma;
  for (std::size_t i = 0; i < observation.ids.size(); ++i) {
    const Vec3 p = grid.Points()[observation.ids[i]];
    const Vec2 pixel = observation.pixels[i];
    sym::Pose3d* T = &*pose;
    problem.AddResidual({{block}, 2, [&lens, T, p, pixel, identity, inv_sigma](
                                         VecX* r, std::vector<MatX>* J) {
                           Vec2 e;
                           MatX dT;
                           if (!lens.Residual(*T, identity, p, pixel, &e, J ? &dT : nullptr,
                                              nullptr, nullptr)) {
                             return false;
                           }
                           *r = e * inv_sigma;
                           if (J) (*J)[0] = dT * inv_sigma;
                           return true;
                         }});
  }
  SolverOptions solver;
  solver.max_iterations = 20;
  problem.Solve(solver);

  std::vector<double> errors;
  for (std::size_t i = 0; i < observation.ids.size(); ++i) {
    Vec2 e;
    if (lens.Residual(*pose, identity, grid.Points()[observation.ids[i]], observation.pixels[i],
                      &e, nullptr, nullptr, nullptr)) {
      errors.push_back(e.norm());
    }
  }
  if (errors.size() < observation.ids.size() / 2 || Median(errors) > kMaxViewError) {
    return std::nullopt;
  }
  return pose;
}

Eigen::Vector2d MeanStd(const std::vector<double>& values) {
  if (values.empty()) return Eigen::Vector2d::Zero();
  double sum = 0, sum_sq = 0;
  for (double v : values) {
    sum += v;
    sum_sq += v * v;
  }
  const double n = static_cast<double>(values.size());
  const double mean = sum / n;
  return {mean, std::sqrt(std::max(sum_sq / n - mean * mean, 0.0))};
}

}  // namespace

ImuCameraCalibrator::ImuCameraCalibrator(const AprilGrid& grid, CameraChain chain,
                                         ImuNoise noise, ImuCameraOptions options)
    : grid_(grid), chain_(std::move(chain)), noise_(noise), options_(std::move(options)) {}

ImuCameraResult ImuCameraCalibrator::Calibrate(const std::vector<CameraFrames>& cameras,
                                               const std::vector<ImuMeasurement>& imu) const {
  const int n = static_cast<int>(chain_.lenses.size());
  if (static_cast<int>(cameras.size()) != n) {
    throw std::runtime_error("the detections hold " + std::to_string(cameras.size()) +
                             " camera(s) but the camchain " + std::to_string(n));
  }
  if (imu.size() < 200) throw std::runtime_error("fewer than 200 IMU samples");
  const Timestamp origin = imu.front().stamp;
  std::vector<double> imu_times;
  for (const auto& sample : imu) imu_times.push_back(ToSeconds(sample.stamp - origin));

  ImuCameraResult result;

  // --- every view posed through its camera's fixed lens -----------------------------------
  std::vector<std::vector<View>> views(n);
  for (int c = 0; c < n; ++c) {
    const Lens& lens = chain_.lenses[c];
    if (cameras[c].width != lens.width || cameras[c].height != lens.height) {
      throw std::runtime_error("camera " + std::to_string(c) + " streams " +
                               std::to_string(cameras[c].width) + "x" +
                               std::to_string(cameras[c].height) + " but the camchain is for " +
                               std::to_string(lens.width) + "x" + std::to_string(lens.height));
    }
    const Camera camera(lens.ToCameraModel(), /*build_unproject_grid=*/false);
    std::vector<std::pair<Timestamp, const GridObservation*>> frame_list;
    frame_list.reserve(cameras[c].frames.size());
    for (const auto& [stamp, observation] : cameras[c].frames) {
      frame_list.emplace_back(stamp, &observation);
    }
    std::vector<std::optional<View>> posed(frame_list.size());
    const int nf = static_cast<int>(frame_list.size());
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic, 4)
#endif
    for (int idx = 0; idx < nf; ++idx) {
      const Timestamp stamp = frame_list[idx].first;
      const GridObservation* observation = frame_list[idx].second;
      const auto pose = PoseView(lens, camera, grid_, *observation, options_.pixel_sigma);
      if (!pose) continue;
      const Timestamp capture = observation->capture ? observation->capture : stamp;
      posed[idx] = View{c, ToSeconds(capture - origin), observation, *pose, stamp};
    }
    for (auto& v : posed) {
      if (v) views[c].push_back(*v);
    }
    std::sort(views[c].begin(), views[c].end(),
              [](const View& a, const View& b) { return a.time < b.time; });
    std::printf("  cam%d %s: %zu of %zu views posed\n", c, chain_.topics[c].c_str(),
                views[c].size(), cameras[c].frames.size());
    if (views[c].size() < 20) {
      throw std::runtime_error("camera " + std::to_string(c) + " has only " +
                               std::to_string(views[c].size()) + " usable views of the target");
    }
  }

  // --- target coverage ------------------------------------------------------------------
  // The trajectory is one continuous spline over the whole recording, and only the target
  // pins it to the cameras.  Where no camera sees the target the IMU alone carries it, and
  // after a few seconds that is not enough to recover the camera's rotation -- which is
  // what the time shift and the rotation are both fitted from.  Say so up front: a solve
  // from a recording like that fails, and it should not look like a calibration problem.
  {
    std::vector<double> times;
    for (const auto& camera_views : views) {
      for (const View& view : camera_views) times.push_back(view.time);
    }
    std::sort(times.begin(), times.end());
    const double span = imu_times.back() - imu_times.front();
    double longest_gap = times.front() - imu_times.front();
    double covered = 0;
    for (std::size_t i = 1; i < times.size(); ++i) {
      const double gap = times[i] - times[i - 1];
      longest_gap = std::max(longest_gap, gap);
      covered += std::min(gap, 0.5);  // a view vouches for the half second around it
    }
    longest_gap = std::max(longest_gap, imu_times.back() - times.back());
    std::printf("  target in view for %.0f%% of the %.0f s recording; longest gap %.1f s\n",
                100.0 * covered / span, span, longest_gap);
    if (longest_gap > 2.0 || covered < 0.7 * span) {
      std::printf("  WARNING: the target is out of view for long stretches.  Camera-IMU "
                  "calibration needs it in view nearly all the time -- keep it in frame while "
                  "you move the rig.  Expect a poor or failed solve from this recording.\n");
    }
  }

  // --- cameras that share a shutter share one time shift ---------------------------------
  // Both eyes of a stereo module are exposed together and carry one capture stamp, so they
  // have one clock offset, not two.  Fitting them separately let them drift apart -- -128 ms
  // and +34 ms for the two eyes of sb01 on the 2026-09-21 bag, whose true offset (from the
  // gyro against tracked features) is -1.75 ms.  Detected from the capture times themselves,
  // so it holds whatever the slots are called.
  std::vector<int> shutter(n);
  for (int c = 0; c < n; ++c) {
    shutter[c] = c;
    for (int d = 0; d < c && shutter[c] == c; ++d) {
      if (shutter[d] != d) continue;
      int shared = 0, same = 0;
      for (const auto& [stamp, observation] : cameras[c].frames) {
        const auto it = cameras[d].frames.find(stamp);
        if (it == cameras[d].frames.end() || !observation.capture || !it->second.capture) continue;
        ++shared;
        if (std::llabs(observation.capture - it->second.capture) < 1'500'000) ++same;  // 1.5 ms
      }
      if (shared >= 5 && same * 20 >= shared * 19) {
        shutter[c] = d;
        std::printf("  cam%d shares cam%d's shutter: one time shift for both\n", c, d);
      }
    }
  }

  // --- time shifts, by correlating each camera's angular speed with the gyro's ------------
  std::vector<CameraTrajectory> trajectories;
  std::vector<double> shift(n, 0.0);
  std::vector<double> correlation(n, 0.0);
  for (int c = 0; c < n; ++c) {
    std::vector<PoseSample> samples;
    for (const View& view : views[c]) samples.push_back({view.time, view.T_cam_target.Inverse()});
    trajectories.push_back(FitCameraTrajectory(samples, options_.pose_knots_per_second));
    if (options_.estimate_time_shift) {
      shift[c] = EstimateTimeShift(trajectories[c], imu_times, imu, options_.max_time_shift,
                                   &correlation[c]);
      std::printf("  cam%d time shift prior: %.2f ms (correlation %.3f)\n", c, shift[c] * 1e3,
                  correlation[c]);
    }
  }
  if (options_.estimate_time_shift) {
    for (int c = 0; c < n; ++c) {
      if (shutter[c] != c) continue;
      // The group's best-correlated estimate stands for all of it.
      int best = c;
      for (int d = 0; d < n; ++d) {
        if (shutter[d] == c && correlation[d] > correlation[best]) best = d;
      }
      double prior = shift[best];
      // A poor correlation means the camera's rotation was not recovered from the target
      // views -- too few, or too far apart -- and the peak it found is noise: -160 ms on the
      // bag above.  The raw stamps are already on the IMU's clock to within a few ms on this
      // rig, so zero is the far better starting point, and the solve refines it from there.
      if (correlation[best] < 0.5) {
        std::printf("  WARNING: cam%d's motion correlates poorly with the gyro's (%.3f), so "
                    "its time shift prior is not trusted; starting from 0 ms instead\n",
                    best, correlation[best]);
        prior = 0.0;
      }
      for (int d = 0; d < n; ++d) {
        if (shutter[d] == c) shift[d] = prior;
      }
    }
    result.time_shift_correlations = correlation;
  }
  result.time_shift_prior = shift;

  // --- cam0's trajectory from every camera's views -------------------------------------------
  // Each view, carried through the camchain baseline into cam0 and through the time shifts
  // onto cam0's clock.  A camera that sees the target less than its neighbour would otherwise
  // leave the trajectory -- and so the whole solve's starting point -- guessed across its gaps.
  std::vector<PoseSample> rig_samples;
  for (int c = 0; c < n; ++c) {
    for (const View& view : views[c]) {
      rig_samples.push_back({view.time + shift[c] - shift[0],
                             view.T_cam_target.Inverse() * chain_.T_cam_cam0[c]});
    }
  }
  const CameraTrajectory rig =
      FitCameraTrajectory(rig_samples, options_.pose_knots_per_second);

  // --- R_cam0_imu and the gyro bias, from matching angular velocities ----------------------
  std::vector<Vec3> omega_cam, omega_imu;
  for (std::size_t i = 0; i < imu.size(); ++i) {
    const double t_cam = imu_times[i] - shift[0];
    if (!rig.Covers(t_cam)) continue;
    omega_cam.push_back(BodyRate(rig.spline, t_cam));
    omega_imu.push_back(imu[i].gyro);
  }
  if (omega_cam.size() < 200) {
    throw std::runtime_error("the IMU and cam0 overlap in time for only " +
                             std::to_string(omega_cam.size()) + " samples");
  }
  Mat3 R_cam0_imu;
  Vec3 gyro_bias;
  EstimateRotation(omega_cam, omega_imu, &R_cam0_imu, &gyro_bias);
  result.gyro_bias_prior = gyro_bias;
  // Translation starts at zero, as Kalibr's does: the solve finds centimetres readily.
  sym::Pose3d T_cam0_body(sym::Rot3d::FromRotationMatrix(R_cam0_imu), Vec3::Zero());

  // --- a world frame: the target's, turned so the body starts near identity ---------------
  const sym::Rot3d R_target_world = rig.R_target_anchor * T_cam0_body.Rotation();
  const sym::Pose3d T_world_target(R_target_world.Inverse(), Vec3::Zero());
  const auto T_world_body_prior = [&](double t_imu) {
    return T_world_target * rig.T_target_cam(t_imu - shift[0]) * T_cam0_body;
  };

  // --- gravity: the mean specific force, turned into the world ----------------------------
  Vec3 mean_force = Vec3::Zero();
  for (std::size_t i = 0; i < imu.size(); ++i) {
    if (!rig.Covers(imu_times[i] - shift[0])) continue;
    mean_force += T_world_body_prior(imu_times[i]).Rotation() * imu[i].accel;
  }
  const Vec3 gravity_direction = -mean_force.normalized();
  sym::Rot3d R_world_gravity(
      Eigen::Quaterniond::FromTwoVectors(Vec3(0, 0, -1), gravity_direction));

  // --- the body trajectory: seeded from the cameras', refined by everything --------------
  // The camera spline rounds its domain up to a full knot. End the body
  // spline on actual IMU samples, otherwise its last segment can be empty
  // and the extra unconstrained coefficient makes the covariance singular.
  const auto first = std::lower_bound(imu_times.begin(), imu_times.end(), rig.spline.TMin() + shift[0]);
  const auto past = std::upper_bound(imu_times.begin(), imu_times.end(), rig.spline.TMax() + shift[0]);
  if (first >= past) throw std::runtime_error("No overlapping IMU samples");
  const double t_begin = *first;
  const double t_end = *(past - 1);
  if (t_end - t_begin < 5.0) {
    throw std::runtime_error("the camera and IMU recordings overlap for under five seconds");
  }
  UniformBSpline pose;
  {
    std::vector<double> times;
    std::vector<Eigen::VectorXd> values;
    Vec3 previous = Vec3::Zero();
    for (std::size_t i = 0; i < imu.size(); ++i) {
      if (imu_times[i] < t_begin || imu_times[i] > t_end) continue;
      const sym::Pose3d T = T_world_body_prior(imu_times[i]);
      Eigen::VectorXd x(6);
      previous = ContinuousLog(T.Rotation(), previous);
      x << previous, T.Position();
      times.push_back(imu_times[i]);
      values.push_back(x);
    }
    // Distribute the fractional final knot over the full span so the two
    // end segments have the same sample support as the interior ones.
    const double span = t_end - t_begin;
    const double rate = std::ceil(span * options_.pose_knots_per_second) / span;
    pose = FitSpline(options_.pose_spline_order, rate, t_begin, t_end, times, values);
  }
  UniformBSpline gyro_bias_spline = UniformBSpline::Spanning(
      options_.bias_spline_order, 3, t_begin, t_end, 1.0 / options_.bias_knots_per_second);
  UniformBSpline accel_bias_spline = gyro_bias_spline;
  for (auto& c : gyro_bias_spline.coefficients()) c = gyro_bias;

  std::vector<sym::Pose3d> T_cam_cam0 = chain_.T_cam_cam0;
  std::vector<Eigen::VectorXd> shift_value(n, Eigen::VectorXd(1));
  for (int c = 0; c < n; ++c) shift_value[c](0) = shift[c];

  const int k = pose.order();
  const int kb = gyro_bias_spline.order();
  const double inv_pixel = 1.0 / options_.pixel_sigma;
  const double inv_gyro = 1.0 / (noise_.gyro_noise_density * std::sqrt(noise_.update_rate));
  const double inv_accel = 1.0 / (noise_.accel_noise_density * std::sqrt(noise_.update_rate));
  const double g = options_.gravity_magnitude;

  // The coefficients a corner's residual may touch are fixed when the problem is built, so
  // each camera's time shift moves within a window of a few knots per build; the outer loop
  // rebuilds around the new shift if a solve ran into the window's edge.
  const double window = options_.estimate_time_shift ? 3.0 * pose.dt() : 0.0;

  struct Corner {
    int camera;
    double time;
    Vec3 p_world;
    Vec2 pixel;
    Timestamp stamp;
    int point;
  };
  std::vector<Corner> corners;
  for (int c = 0; c < n; ++c) {
    for (const View& view : views[c]) {
      for (std::size_t i = 0; i < view.observation->ids.size(); ++i) {
        corners.push_back({c, view.time, T_world_target * grid_.Points()[view.observation->ids[i]],
                           view.observation->pixels[i], view.stamp, view.observation->ids[i]});
      }
    }
  }
  std::vector<std::size_t> imu_used;
  for (std::size_t i = 0; i < imu.size(); ++i) {
    if (imu_times[i] >= t_begin && imu_times[i] <= t_end) imu_used.push_back(i);
  }

  std::vector<double> gauss_nodes, gauss_weights;
  GaussLegendre(kb, &gauss_nodes, &gauss_weights);

  std::vector<Block*> chain_blocks(n, nullptr);
  Block* body_block = nullptr;
  std::vector<Block*> shift_blocks(n, nullptr);
  std::unique_ptr<Problem> problem;
  for (int round = 0; round < 5; ++round) {
    problem = std::make_unique<Problem>();
    std::vector<Block*> pose_blocks, gyro_bias_blocks, accel_bias_blocks;
    for (auto& c : pose.coefficients()) pose_blocks.push_back(problem->AddVector(&c));
    for (auto& c : gyro_bias_spline.coefficients()) {
      gyro_bias_blocks.push_back(problem->AddVector(&c));
    }
    for (auto& c : accel_bias_spline.coefficients()) {
      accel_bias_blocks.push_back(problem->AddVector(&c));
    }
    body_block = problem->AddPose(&T_cam0_body);
    for (int c = 1; c < n; ++c) {
      chain_blocks[c] = problem->AddPose(&T_cam_cam0[c]);
      chain_blocks[c]->SetActive(options_.estimate_chain_extrinsics);
    }
    std::vector<double> centre(n);
    for (int c = 0; c < n; ++c) {
      if (shutter[c] != c) continue;  // shares its group leader's block, set below
      centre[c] = shift_value[c](0);
      const double lo = centre[c] - window, hi = centre[c] + window;
      Eigen::VectorXd* value = &shift_value[c];
      shift_blocks[c] = problem->AddVector(value, [value, lo, hi] {
        (*value)(0) = std::clamp((*value)(0), lo, hi);
      });
      shift_blocks[c]->SetActive(options_.estimate_time_shift);
    }
    for (int c = 0; c < n; ++c) {
      centre[c] = centre[shutter[c]];
      shift_blocks[c] = shift_blocks[shutter[c]];
    }
    Block* gravity_block = problem->AddRotation(&R_world_gravity);
    gravity_block->SetActive(2, false);  // turning about gravity changes nothing

    // Corners.
    int dropped = 0;
    for (const Corner& corner : corners) {
      const int c = corner.camera;
      const double t_lo = corner.time + centre[c] - window;
      const double t_hi = corner.time + centre[c] + window;
      if (t_lo < t_begin || t_hi > t_end) {
        ++dropped;
        continue;
      }
      const int first = pose.Segment(t_lo);
      const int count = pose.Segment(t_hi) - first + k;
      std::vector<Block*> blocks(pose_blocks.begin() + first,
                                 pose_blocks.begin() + first + count);
      blocks.push_back(body_block);
      blocks.push_back(chain_blocks[c] ? chain_blocks[c] : body_block);
      blocks.push_back(shift_blocks[c]);
      const Lens* lens = &chain_.lenses[c];
      const sym::Pose3d* T_chain = &T_cam_cam0[c];
      const Eigen::VectorXd* shift_c = &shift_value[shutter[c]];
      const UniformBSpline* spline = &pose;
      const sym::Pose3d* T_body = &T_cam0_body;
      const bool has_chain = c > 0;
      problem->AddResidual(
          {blocks, 2, [=](VecX* r, std::vector<MatX>* J) {
             const double t = corner.time + (*shift_c)(0);
             const int s = spline->Segment(t);
             if (s < first || s + k > first + count) return false;
             const Eigen::VectorXd w0 = spline->Weights(t, 0);
             const Eigen::VectorXd w1 = spline->Weights(t, 1);
             Eigen::Matrix<double, 6, 1> x = Eigen::Matrix<double, 6, 1>::Zero();
             Eigen::Matrix<double, 6, 1> x_dot = Eigen::Matrix<double, 6, 1>::Zero();
             for (int j = 0; j < k; ++j) {
               x += w0(j) * spline->coefficients()[s + j];
               x_dot += w1(j) * spline->coefficients()[s + j];
             }
             Vec2 e;
             Mat23 d_r, d_p;
             Mat26 d_body, d_chain;
             if (!lens->BodyResidual(x.head<3>(), x.tail<3>(), *T_body, *T_chain,
                                     corner.p_world, corner.pixel, &e, J ? &d_r : nullptr,
                                     J ? &d_p : nullptr, J ? &d_body : nullptr,
                                     J ? &d_chain : nullptr)) {
               return false;
             }
             *r = e * inv_pixel;
             if (J) {
               for (int j = 0; j < k; ++j) {
                 MatX& block = (*J)[s + j - first];
                 block.leftCols<3>() = d_r * (w0(j) * inv_pixel);
                 block.rightCols<3>() = d_p * (w0(j) * inv_pixel);
               }
               (*J)[count] = d_body * inv_pixel;
               // cam0 has no chain block of its own; its slot repeats the body block, whose
               // Jacobian is already in place, so that slot contributes nothing.
               if (has_chain) (*J)[count + 1] = d_chain * inv_pixel;
               (*J)[count + 2] = (d_r * x_dot.head<3>() + d_p * x_dot.tail<3>()) * inv_pixel;
             }
             return true;
           }});
    }
    if (round == 0 && dropped > 0) {
      std::printf("  %d corners fall outside the span the IMU covers and are left out\n",
                  dropped);
    }

    // Gyro and accelerometer.
    for (const std::size_t i : imu_used) {
      const double t = imu_times[i];
      const int s = pose.Segment(t);
      const int sb = gyro_bias_spline.Segment(t);
      const Eigen::VectorXd w0 = pose.Weights(t, 0), w1 = pose.Weights(t, 1),
                            w2 = pose.Weights(t, 2), wb = gyro_bias_spline.Weights(t, 0);
      const UniformBSpline* spline = &pose;
      const UniformBSpline* gyro_bias_ptr = &gyro_bias_spline;
      const UniformBSpline* accel_bias_ptr = &accel_bias_spline;
      const Vec3 gyro = imu[i].gyro, accel = imu[i].accel;

      std::vector<Block*> gyro_blocks(pose_blocks.begin() + s, pose_blocks.begin() + s + k);
      gyro_blocks.insert(gyro_blocks.end(), gyro_bias_blocks.begin() + sb,
                         gyro_bias_blocks.begin() + sb + kb);
      problem->AddResidual({gyro_blocks, 3, [=](VecX* r, std::vector<MatX>* J) {
                              Vec3 rv = Vec3::Zero(), rv_dot = Vec3::Zero(), b = Vec3::Zero();
                              for (int j = 0; j < k; ++j) {
                                rv += w0(j) * spline->coefficients()[s + j].head<3>();
                                rv_dot += w1(j) * spline->coefficients()[s + j].head<3>();
                              }
                              for (int j = 0; j < kb; ++j) {
                                b += wb(j) * gyro_bias_ptr->coefficients()[sb + j];
                              }
                              Vec3 e;
                              Mat3 d_r, d_r_dot, d_b;
                              vio_gen::ImuCalibGyro<double>(rv, rv_dot, b, gyro, kEpsilon, &e,
                                                            J ? &d_r : nullptr,
                                                            J ? &d_r_dot : nullptr,
                                                            J ? &d_b : nullptr);
                              *r = e * inv_gyro;
                              if (J) {
                                for (int j = 0; j < k; ++j) {
                                  (*J)[j].leftCols<3>() =
                                      (d_r * w0(j) + d_r_dot * w1(j)) * inv_gyro;
                                }
                                for (int j = 0; j < kb; ++j) {
                                  (*J)[k + j] = d_b * (wb(j) * inv_gyro);
                                }
                              }
                              return true;
                            }});

      std::vector<Block*> accel_blocks(pose_blocks.begin() + s, pose_blocks.begin() + s + k);
      accel_blocks.insert(accel_blocks.end(), accel_bias_blocks.begin() + sb,
                          accel_bias_blocks.begin() + sb + kb);
      accel_blocks.push_back(gravity_block);
      const sym::Rot3d* R_gravity = &R_world_gravity;
      problem->AddResidual({accel_blocks, 3, [=](VecX* r, std::vector<MatX>* J) {
                              Vec3 rv = Vec3::Zero(), p_ddot = Vec3::Zero(), b = Vec3::Zero();
                              for (int j = 0; j < k; ++j) {
                                rv += w0(j) * spline->coefficients()[s + j].head<3>();
                                p_ddot += w2(j) * spline->coefficients()[s + j].tail<3>();
                              }
                              for (int j = 0; j < kb; ++j) {
                                b += wb(j) * accel_bias_ptr->coefficients()[sb + j];
                              }
                              Vec3 e;
                              Mat3 d_r, d_p, d_b, d_g;
                              vio_gen::ImuCalibAccel<double>(
                                  rv, p_ddot, b, *R_gravity, g, accel, kEpsilon, &e,
                                  J ? &d_r : nullptr, J ? &d_p : nullptr, J ? &d_b : nullptr,
                                  J ? &d_g : nullptr);
                              *r = e * inv_accel;
                              if (J) {
                                for (int j = 0; j < k; ++j) {
                                  (*J)[j].leftCols<3>() = d_r * (w0(j) * inv_accel);
                                  (*J)[j].rightCols<3>() = d_p * (w2(j) * inv_accel);
                                }
                                for (int j = 0; j < kb; ++j) {
                                  (*J)[k + j] = d_b * (wb(j) * inv_accel);
                                }
                                (*J)[k + kb] = d_g * inv_accel;
                              }
                              return true;
                            }});
    }

    // Bias random walk: the integral of |d bias / dt|^2 / sigma_rw^2 over the recording,
    // exactly, by Gauss-Legendre on each segment (the integrand is a polynomial).
    const auto add_random_walk = [&](UniformBSpline* spline, const std::vector<Block*>& blocks,
                                     double sigma) {
      for (int segment = 0; segment + kb <= spline->NumCoefficients(); ++segment) {
        for (std::size_t q = 0; q < gauss_nodes.size(); ++q) {
          const double t = spline->TMin() + (segment + gauss_nodes[q]) * spline->dt();
          const Eigen::VectorXd w =
              spline->Weights(t, 1) * (std::sqrt(gauss_weights[q] * spline->dt()) / sigma);
          std::vector<Block*> used(blocks.begin() + segment, blocks.begin() + segment + kb);
          problem->AddResidual({used, 3, [spline, segment, w](VecX* r, std::vector<MatX>* J) {
                                  *r = Vec3::Zero();
                                  for (int j = 0; j < w.size(); ++j) {
                                    *r += w(j) * spline->coefficients()[segment + j];
                                  }
                                  if (J) {
                                    for (int j = 0; j < w.size(); ++j) {
                                      (*J)[j] = w(j) * Mat3::Identity();
                                    }
                                  }
                                  return true;
                                }});
        }
      }
    };
    add_random_walk(&gyro_bias_spline, gyro_bias_blocks, noise_.gyro_random_walk);
    add_random_walk(&accel_bias_spline, accel_bias_blocks, noise_.accel_random_walk);

    std::printf("  solving (round %d): %zu corners, %zu IMU samples, %d spline knots\n", round,
                corners.size() - dropped, imu_used.size(), pose.NumCoefficients());
    std::fflush(stdout);
    SolverOptions solver;
    solver.max_iterations = options_.max_iterations;
    solver.verbose = options_.verbose;
    result.summary = problem->Solve(solver);
    std::printf("  cost %.6g -> %.6g in %d iterations%s\n", result.summary.initial_cost,
                result.summary.final_cost, result.summary.iterations,
                result.summary.converged ? "" : " (NOT converged)");

    bool at_edge = false;
    for (int c = 0; c < n; ++c) {
      if (window > 0 && std::abs(shift_value[shutter[c]](0) - centre[c]) >= window * (1 - 1e-6)) {
        at_edge = true;
      }
    }
    if (!at_edge) break;
    std::printf("  a time shift reached the edge of its window; rebuilding around it\n");
  }

  // --- results -------------------------------------------------------------------------------
  result.T_cam_imu.resize(n);
  result.time_shift.resize(n);
  for (int c = 0; c < n; ++c) {
    result.T_cam_imu[c] = T_cam_cam0[c] * T_cam0_body;
    result.time_shift[c] = shift_value[shutter[c]](0);
  }
  result.gravity_target =
      R_target_world * (R_world_gravity * Vec3(0, 0, -options_.gravity_magnitude));

  // One covariance column per *distinct* shift block: cameras sharing a shutter share one.
  std::vector<Block*> wanted = {body_block};
  std::vector<int> shift_column(n, -1);
  if (options_.estimate_time_shift) {
    for (int c = 0; c < n; ++c) {
      if (shutter[c] != c) continue;
      shift_column[c] = static_cast<int>(wanted.size()) - 1;
      wanted.push_back(shift_blocks[c]);
      result.shift_leaders.push_back(c);
    }
  }
  if (options_.estimate_chain_extrinsics)
    for (int c = 1; c < n; ++c) wanted.push_back(chain_blocks[c]);
  result.covariance = problem->Covariance(wanted);
  const auto& covariance = result.covariance;
  result.time_shift_std.assign(n, 0.0);
  if (covariance.size() > 0 && covariance.allFinite() && covariance.diagonal().minCoeff() > 0) {
    for (int i = 0; i < 6; ++i) {
      result.T_cam0_imu_std(i) = std::sqrt(std::max(covariance(i, i), 0.0));
    }
    if (options_.estimate_time_shift) {
      for (int c = 0; c < n; ++c) {
        const int column = 6 + shift_column[shutter[c]];
        result.time_shift_std[c] = std::sqrt(std::max(covariance(column, column), 0.0));
      }
    }
  } else {
    throw std::runtime_error("Camera-IMU covariance is singular or invalid. "
                             "Use a continuous window with stronger three-axis motion.");
  }

  result.reprojection.resize(n);
  std::vector<std::vector<Vec2>> errors(n);
  for (const Corner& corner : corners) {
    const int c = corner.camera;
    const double t = corner.time + result.time_shift[c];
    if (!pose.Contains(t)) continue;
    const Eigen::VectorXd x = pose.Evaluate(t);
    Vec2 e;
    if (!chain_.lenses[c].BodyResidual(x.head<3>(), x.tail<3>(), T_cam0_body, T_cam_cam0[c],
                                       corner.p_world, corner.pixel, &e, nullptr, nullptr,
                                       nullptr, nullptr)) {
      continue;
    }
    errors[c].push_back(e);
    result.corners.push_back({c, t, e, corner.stamp, corner.point, corner.pixel});
  }
  for (int c = 0; c < n; ++c) {
    auto& stats = result.reprojection[c];
    stats.corners = static_cast<int>(errors[c].size());
    if (errors[c].empty()) continue;
    for (const auto& e : errors[c]) stats.mean += e;
    stats.mean /= static_cast<double>(errors[c].size());
    for (const auto& e : errors[c]) stats.std += (e - stats.mean).cwiseAbs2();
    stats.std = (stats.std / static_cast<double>(errors[c].size())).cwiseSqrt();
  }

  std::vector<double> gyro_norms, accel_norms;
  for (const std::size_t i : imu_used) {
    const double t = imu_times[i];
    const Eigen::VectorXd x = pose.Evaluate(t, 0), x_dot = pose.Evaluate(t, 1),
                          x_ddot = pose.Evaluate(t, 2);
    const Vec3 bg = gyro_bias_spline.Evaluate(t), ba = accel_bias_spline.Evaluate(t);
    Vec3 gyro_error, accel_error;
    vio_gen::ImuCalibGyro<double>(x.head<3>(), x_dot.head<3>(), bg, imu[i].gyro, kEpsilon,
                                  &gyro_error);
    vio_gen::ImuCalibAccel<double>(x.head<3>(), x_ddot.tail<3>(), ba, R_world_gravity,
                                   options_.gravity_magnitude, imu[i].accel, kEpsilon,
                                   &accel_error);
    gyro_norms.push_back(gyro_error.norm());
    accel_norms.push_back(accel_error.norm());
    result.imu.push_back({t, imu[i].gyro, imu[i].gyro + gyro_error, imu[i].accel,
                          imu[i].accel + accel_error, bg, ba});
  }
  result.gyro_error = MeanStd(gyro_norms);
  result.accel_error = MeanStd(accel_norms);
  return result;
}

}  // namespace vio::calib
