// Copyright (c) 2026 hybrid_vio
#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <sym/pose3.h>
#include <sym/rot3.h>

namespace vio {

using Scalar = double;

using Vec2 = Eigen::Matrix<Scalar, 2, 1>;
using Vec3 = Eigen::Matrix<Scalar, 3, 1>;
using Vec4 = Eigen::Matrix<Scalar, 4, 1>;
using Vec6 = Eigen::Matrix<Scalar, 6, 1>;
using Vec15 = Eigen::Matrix<Scalar, 15, 1>;
using VecX = Eigen::Matrix<Scalar, Eigen::Dynamic, 1>;

using Mat2 = Eigen::Matrix<Scalar, 2, 2>;
using Mat3 = Eigen::Matrix<Scalar, 3, 3>;
using Mat6 = Eigen::Matrix<Scalar, 6, 6>;
using Mat15 = Eigen::Matrix<Scalar, 15, 15>;
using Mat15x12 = Eigen::Matrix<Scalar, 15, 12>;
using MatX = Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic>;

using Pose3 = sym::Pose3<Scalar>;
using Rot3 = sym::Rot3<Scalar>;

/// Monotonic sensor time, nanoseconds since epoch.  We never store float seconds in the
/// pipeline: at 400 Hz over an hour a double holds ~microsecond resolution at best, and
/// the IMU integration is sensitive to it.
using Timestamp = std::int64_t;

constexpr Timestamp kInvalidTime = std::numeric_limits<Timestamp>::min();

inline constexpr double ToSeconds(Timestamp ns) { return static_cast<double>(ns) * 1e-9; }
inline constexpr Timestamp FromSeconds(double s) {
  return static_cast<Timestamp>(s * 1e9 + (s >= 0 ? 0.5 : -0.5));
}

// ---------------------------------------------------------------------------------------
// Rig definition
// ---------------------------------------------------------------------------------------

/// Eight camera streams: four stereo pairs.  Pair index is `id / 2`, and the left camera of
/// a pair is the even id.  CAM0/CAM1 (T265 fisheye) is the primary pair: it defines the
/// body frame and supplies the IMU.  CAM2-CAM5 are the USB modules sb01/sb02, CAM6/CAM7 the
/// D435i's infrared pair.  Slots a rig does not have are simply disabled in the config.
enum class CameraId : std::uint8_t {
  CAM0 = 0,
  CAM1 = 1,
  CAM2 = 2,
  CAM3 = 3,
  CAM4 = 4,
  CAM5 = 5,
  CAM6 = 6,
  CAM7 = 7
};

constexpr std::size_t kMaxCameras = 8;
constexpr std::size_t kNumStereoPairs = kMaxCameras / 2;

inline constexpr std::size_t Index(CameraId id) { return static_cast<std::size_t>(id); }
inline constexpr CameraId MakeCameraId(std::size_t i) { return static_cast<CameraId>(i); }
inline constexpr std::size_t PairOf(CameraId id) { return Index(id) / 2; }
inline constexpr bool IsLeft(CameraId id) { return (Index(id) % 2) == 0; }
inline constexpr CameraId StereoPartner(CameraId id) {
  return MakeCameraId(IsLeft(id) ? Index(id) + 1 : Index(id) - 1);
}

/// Lens model.  Values mirror `vio_codegen/cameras.py::CAMERA_MODELS` ordering, and select
/// which generated `vio_gen::CamProject*` / `vio_gen::MsckfReprojection*` specialisation
/// runs.
enum class CameraModelType : std::uint8_t {
  kPinhole = 0,       ///< sym::LinearCameraCal        -- factory-rectified D4xx infra
  kBrownRadial = 1,   ///< sym::PolynomialCameraCal    -- k1,k2,k3 radial
  kKannalaBrandt = 2, ///< sym::SphericalCameraCal     -- T265 fisheye
  kDoubleSphere = 3   ///< sym::DoubleSphereCameraCal  -- wide fisheye, Kalibr `ds-none`
};

CameraModelType CameraModelTypeFromString(const std::string& name);
const char* ToString(CameraModelType type);

/// Pinhole part of the calibration.
struct Intrinsics {
  Scalar fx{0};
  Scalar fy{0};
  Scalar cx{0};
  Scalar cy{0};

  Vec4 AsVector() const { return Vec4(fx, fy, cx, cy); }
};

/// Lens distortion.  The meaning of `coeffs` depends on `type`:
///   kPinhole        : unused
///   kBrownRadial    : [k1 k2 k3]                (`critical_radius` = undistorted radius
///                                                past which the polynomial is not
///                                                monotonic; computed at load time)
///   kKannalaBrandt  : [d0 d1 d2 d3 p0 p1]       (`critical_radius` holds critical_theta)
///   kDoubleSphere   : [xi alpha]                (`critical_radius` holds the largest
///                                                angle off axis the model still maps
///                                                monotonically; not part of the cal)
struct Distortion {
  CameraModelType type{CameraModelType::kPinhole};
  std::array<Scalar, 6> coeffs{{0, 0, 0, 0, 0, 0}};
  /// SymForce's cal storage carries a validity cutoff alongside the coefficients; see
  /// `Distortion` docs above for its meaning per model.
  Scalar critical_radius{3.14159265358979323846};
  std::size_t num_coeffs{0};
};

/// Everything the estimator knows about one camera stream.
struct CameraModel {
  CameraId id{CameraId::CAM0};

  /// Extrinsic: maps points expressed in the camera frame into the body (IMU) frame.
  /// `T_B_C.Rotation()` is R_BC, `T_B_C.Position()` is p_BC.
  Pose3 T_B_C{};

  Intrinsics intrinsics{};

  Distortion distortion{};

  // --- Non-geometric stream metadata -------------------------------------------------
  int width{0};
  int height{0};
  /// Per-camera time offset: t_imu = t_camera + time_offset.  Estimated online when
  /// `estimate_time_offset` is set.
  Scalar time_offset{0};
  /// 1-sigma pixel noise used to whiten reprojection residuals.
  Scalar pixel_sigma{1.0};
  /// This camera's own FilterParams::motion_pixel_time [s]: how far, in time, its image of
  /// a moving scene is from the instant it is placed at -- exposure smear plus timestamp
  /// error.  A short global-shutter exposure (the T265) is ~1 ms; a long auto-exposure many
  /// times that.  Negative = the filter-wide value.
  Scalar motion_pixel_time{-1};
  bool enabled{true};
  /// False: the camera streams -- the drivers open it, the debugger shows it, a bag records
  /// it, so it can be calibrated -- but the estimator (tracking, filter, depth, maps) leaves
  /// it out.  For a newly mounted pair whose T_B_C is not calibrated yet: used with a guessed
  /// extrinsic, it would pull the whole estimate towards a rig that does not exist.
  bool use_in_estimator{true};
};

using CameraRig = std::array<CameraModel, kMaxCameras>;

// ---------------------------------------------------------------------------------------
// Measurements
// ---------------------------------------------------------------------------------------

struct ImuSample {
  Timestamp stamp{kInvalidTime};
  Vec3 accel{Vec3::Zero()};  ///< specific force, body frame [m/s^2]
  Vec3 gyro{Vec3::Zero()};   ///< angular rate, body frame [rad/s]
};

/// A feature observation in one image.
struct Observation {
  CameraId cam{CameraId::CAM0};
  Vec2 pixel{Vec2::Zero()};
  /// Unit bearing in the camera frame, produced once by CameraModel::Unproject so the
  /// generated factors never need a symbolic lens inverse.
  Vec3 bearing{Vec3::UnitZ()};
  float score{0.f};
};

/// A feature tracked across time and across cameras.
struct FeatureTrack {
  std::uint64_t id{0};
  /// Observations keyed by frame index within the sliding window.
  std::vector<std::pair<Timestamp, Observation>> observations;
  /// Set once the landmark has been triangulated.
  bool has_estimate{false};
  Vec3 p_W{Vec3::Zero()};
  /// Anchor parameterisation used by the optimizer.
  CameraId anchor_cam{CameraId::CAM0};
  Timestamp anchor_stamp{kInvalidTime};
  Vec3 anchor_bearing{Vec3::UnitZ()};
  Scalar inverse_range{0.1};

  std::size_t Size() const { return observations.size(); }
};

/// The estimator's published output.
struct Odometry {
  Timestamp stamp{kInvalidTime};
  Pose3 T_W_B{};
  Vec3 v_W{Vec3::Zero()};
  Vec3 accel_bias{Vec3::Zero()};
  Vec3 gyro_bias{Vec3::Zero()};
  /// 6x6 pose covariance in the [d_theta; d_p] tangent ordering used everywhere else.
  Mat6 pose_covariance{Mat6::Zero()};
  Mat3 velocity_covariance{Mat3::Zero()};
  /// True when no visual update has reached the filter for output.propagated_only_after_s:
  /// the pose is IMU dead reckoning that vision is no longer correcting.
  bool propagated_only{false};
};

}  // namespace vio
