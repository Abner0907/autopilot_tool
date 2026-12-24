// Copyright (c) 2026 hybrid_vio
#include "vio/calibration/calib_io.hpp"

#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace vio::calib {
namespace {

std::string List(const std::vector<double>& values, int precision = 17) {
  std::ostringstream out;
  out << std::setprecision(precision) << "[";
  for (std::size_t i = 0; i < values.size(); ++i) out << (i ? ", " : "") << values[i];
  out << "]";
  return out.str();
}

std::ofstream Open(const std::string& path) {
  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot write " + path);
  return out;
}

void WriteMatrix(std::ofstream& out, const std::string& key, const sym::Pose3d& T) {
  const Eigen::Matrix4d m = T.ToHomogenousMatrix();
  out << "  " << key << ":\n";
  for (int r = 0; r < 4; ++r) out << "  - " << List({m(r, 0), m(r, 1), m(r, 2), m(r, 3)}) << "\n";
}

/// The lens fields of one camchain camera, in Kalibr's (alphabetical) key order.
void WriteLens(std::ofstream& out, std::size_t c, std::size_t n, const Lens& lens,
               const std::string& topic) {
  std::vector<double> overlaps;
  for (std::size_t o = 0; o < n; ++o) {
    if (o != c && (o == 0 || c == 0)) overlaps.push_back(static_cast<double>(o));
  }
  out << "  cam_overlaps: " << List(overlaps) << "\n";
  out << "  camera_model: " << lens.KalibrCameraModel() << "\n";
  out << "  distortion_coeffs: " << List(lens.KalibrDistortion()) << "\n";
  out << "  distortion_model: " << lens.KalibrDistortionModel() << "\n";
  out << "  intrinsics: " << List(lens.KalibrIntrinsics()) << "\n";
  out << "  resolution: [" << lens.width << ", " << lens.height << "]\n";
  out << "  rostopic: " << topic << "\n";
}

std::vector<double> Doubles(const YAML::Node& node) {
  std::vector<double> values;
  if (node) {
    for (const auto& v : node) values.push_back(v.as<double>());
  }
  return values;
}

sym::Pose3d PoseFromMatrix(const YAML::Node& node, const std::string& what) {
  if (!node || node.size() != 4) throw std::runtime_error(what + " is not a 4x4 matrix");
  Eigen::Matrix4d m;
  for (int r = 0; r < 4; ++r) {
    const std::vector<double> row = Doubles(node[r]);
    if (row.size() != 4) throw std::runtime_error(what + " is not a 4x4 matrix");
    for (int c = 0; c < 4; ++c) m(r, c) = row[c];
  }
  return sym::Pose3d(sym::Rot3d::FromRotationMatrix(m.topLeftCorner<3, 3>()),
                     m.topRightCorner<3, 1>());
}

}  // namespace

CameraChain ReadCamchain(const std::string& path, const std::string& basis) {
  const YAML::Node root = YAML::LoadFile(path);
  CameraChain chain;
  for (int c = 0; root["cam" + std::to_string(c)]; ++c) {
    const YAML::Node cam = root["cam" + std::to_string(c)];
    if (cam["timestamp_basis"].as<std::string>("unknown") != basis)
      throw std::runtime_error("Camera chain and IMU recording clocks differ. Re-run stereo calibration.");
    const std::vector<double> resolution = Doubles(cam["resolution"]);
    if (resolution.size() != 2) throw std::runtime_error(path + ": cam" + std::to_string(c) +
                                                         " has no resolution");
    chain.lenses.push_back(Lens::FromKalibr(
        cam["camera_model"].as<std::string>(),
        cam["distortion_model"] ? cam["distortion_model"].as<std::string>() : "none",
        Doubles(cam["intrinsics"]), Doubles(cam["distortion_coeffs"]),
        static_cast<int>(resolution[0]), static_cast<int>(resolution[1])));
    chain.topics.push_back(cam["rostopic"] ? cam["rostopic"].as<std::string>()
                                           : "cam" + std::to_string(c));
    chain.T_cam_cam0.push_back(
        c == 0 ? sym::Pose3d()
               : PoseFromMatrix(cam["T_cn_cnm1"], path + ": cam" + std::to_string(c) +
                                                      " T_cn_cnm1") *
                     chain.T_cam_cam0.back());
  }
  if (chain.lenses.empty()) throw std::runtime_error(path + " holds no cam0");
  return chain;
}

ImuConfig ReadImuConfig(const std::string& path) {
  const YAML::Node root = YAML::LoadFile(path);
  const auto get = [&](const char* key) {
    if (!root[key]) throw std::runtime_error(path + " has no " + key);
    return root[key].as<double>();
  };
  ImuConfig config;
  config.noise.accel_noise_density = get("accelerometer_noise_density");
  config.noise.accel_random_walk = get("accelerometer_random_walk");
  config.noise.gyro_noise_density = get("gyroscope_noise_density");
  config.noise.gyro_random_walk = get("gyroscope_random_walk");
  config.noise.update_rate = get("update_rate");
  if (root["rostopic"]) config.topic = root["rostopic"].as<std::string>();
  return config;
}

std::vector<CameraFrames> ReadDetections(const std::string& path, const std::string& clock,
                                         VerifiedImuWindow* window) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path);
  std::vector<CameraFrames> cameras;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    std::vector<std::string> fields;
    std::stringstream stream(line);
    for (std::string field; std::getline(stream, field, ',');) fields.push_back(field);
    if (fields[0] == "#imu_window") {
      if (!window || window->count || fields.size() != 4)
        throw std::runtime_error("Unexpected or repeated IMU window");
      *window = {std::stoll(fields[1]), std::stoll(fields[2]), std::stoull(fields[3])};
      if (window->first <= 0 || window->last <= window->first || window->count < 200)
        throw std::runtime_error("Invalid IMU window bounds");
      continue;
    }
    if (fields[0] == "#camera") {
      if ((fields.size() > 5 ? fields[5] : "unknown") != clock)
        throw std::runtime_error("Detection cache belongs to a different capture or clock. Disable Reuse detections.");
      const std::size_t index = std::stoul(fields.at(1));
      if (cameras.size() <= index) cameras.resize(index + 1);
      cameras[index].topic = fields.at(2);
      cameras[index].width = std::stoi(fields.at(3));
      cameras[index].height = std::stoi(fields.at(4));
      if (fields.size() > 6) cameras[index].recording_start = std::stoll(fields[6]);
      continue;
    }
    if (fields[0] == "camera") continue;  // column header
    const std::size_t camera = std::stoul(fields.at(0));
    if (camera >= cameras.size()) throw std::runtime_error(path + ": undeclared camera");
    const Timestamp stamp = std::stoll(fields.at(1));
    GridObservation& observation = cameras[camera].frames[stamp];
    observation.ids.push_back(std::stoi(fields.at(2)));
    observation.pixels.emplace_back(std::stod(fields.at(3)), std::stod(fields.at(4)));
    observation.capture = fields.size() > 5 ? std::stoll(fields[5]) : stamp;
  }
  if (window && !window->count) throw std::runtime_error("Missing IMU window verification");
  for (const auto& cam : cameras)
    if (cam.recording_start != cameras.front().recording_start)
      throw std::runtime_error("Mixed recording origins in detections");
  return cameras;
}

void WriteCamchain(const std::string& path, const std::vector<CameraFrames>& cameras,
                   const CalibrationResult& result, const std::string& basis, bool stereo_only) {
  std::ofstream out = Open(path);
  const std::size_t n = result.cameras.size();
  for (std::size_t c = 0; c < n; ++c) {
    out << "cam" << c << ":\n  timestamp_basis: " << basis << "\n";
    if (stereo_only) out << "  capture_verification: stereo_only\n";
    if (c > 0) {
      WriteMatrix(out, "T_cn_cnm1", result.T_cam_cam0[c] * result.T_cam_cam0[c - 1].Inverse());
    }
    WriteLens(out, c, n, result.cameras[c].lens, cameras[c].topic);
  }
}

void WriteImuCamchain(const std::string& path, const CameraChain& chain,
                      const ImuCameraResult& result, const std::string& basis,
                      const VerifiedImuWindow* window) {
  std::ofstream out = Open(path);
  const std::size_t n = chain.lenses.size();
  for (std::size_t c = 0; c < n; ++c) {
    out << "cam" << c << ":\n  timestamp_basis: " << basis << "\n";
    if (window) {
      out << "  capture_verification: imu_window\n"
          << "  verified_imu_ns: [" << window->first << ", " << window->last << "]\n";
    }
    WriteMatrix(out, "T_cam_imu", result.T_cam_imu[c]);
    if (c > 0) {
      WriteMatrix(out, "T_cn_cnm1", result.T_cam_imu[c] * result.T_cam_imu[c - 1].Inverse());
    }
    WriteLens(out, c, n, chain.lenses[c], chain.topics[c]);
    out << "  timeshift_cam_imu: " << std::setprecision(17) << result.time_shift[c] << "\n";
  }
}

void WriteImuResults(const std::string& path, const CameraChain& chain, const ImuConfig& imu,
                     const ImuCameraOptions& options, const ImuCameraResult& result) {
  std::ofstream out = Open(path);
  out << std::setprecision(6) << std::fixed;
  const auto matrix = [&](const sym::Pose3d& T) {
    const Eigen::Matrix4d m = T.ToHomogenousMatrix();
    for (int r = 0; r < 4; ++r) {
      out << "  [" << std::setw(10) << m(r, 0) << " " << std::setw(10) << m(r, 1) << " "
          << std::setw(10) << m(r, 2) << " " << std::setw(10) << m(r, 3) << "]\n";
    }
  };
  out << "Calibration results\n===================\nDiagnostics format 1\n";
  out << "Residuals\n----------------------------\n";
  for (std::size_t c = 0; c < result.reprojection.size(); ++c) {
    const auto& e = result.reprojection[c];
    out << "Reprojection error (cam" << c << ") [px]:   mean [" << e.mean.x() << ", "
        << e.mean.y() << "]  std [" << e.std.x() << ", " << e.std.y() << "]  (" << e.corners
        << " corners)\n";
  }
  out << "Gyroscope error (imu0) [rad/s]:      mean " << result.gyro_error(0) << ", std "
      << result.gyro_error(1) << "\n";
  out << "Accelerometer error (imu0) [m/s^2]:  mean " << result.accel_error(0) << ", std "
      << result.accel_error(1) << "\n\n";

  for (std::size_t c = 0; c < result.T_cam_imu.size(); ++c) {
    out << "Transformation (cam" << c << "):\n-----------------------\n";
    out << "T_ci:  (imu0 to cam" << c << "): \n";
    matrix(result.T_cam_imu[c]);
    out << "\nT_ic:  (cam" << c << " to imu0): \n";
    matrix(result.T_cam_imu[c].Inverse());
    out << "\ntimeshift cam" << c << " to imu0: [s] (t_imu = t_cam + shift)\n  "
        << std::setprecision(9) << result.time_shift[c] << std::setprecision(6);
    if (options.estimate_time_shift) {
      out << " +- " << result.time_shift_std[c];
      out << "   (initial estimate " << result.time_shift_prior[c] << ")";
    }
    out << "\n\n";
  }
  const auto& s = result.T_cam0_imu_std;
  out << "1-sigma of T_cam0_imu: rotation [" << s(0) << ", " << s(1) << ", " << s(2)
      << "] rad, translation [" << s(3) << ", " << s(4) << ", " << s(5) << "] m\n\n";

  out << "Gravity vector in target coords: [m/s^2]\n  [" << result.gravity_target.x() << ", "
      << result.gravity_target.y() << ", " << result.gravity_target.z() << "]\n\n";

  out << "Initialization\n--------------\n";
  for (std::size_t c = 0; c < result.time_shift_correlations.size(); ++c)
    out << "  time-shift correlation (cam" << c << "): " << result.time_shift_correlations[c] << "\n";
  out << "  gyro bias prior [rad/s]: [" << result.gyro_bias_prior.x() << ", "
      << result.gyro_bias_prior.y() << ", " << result.gyro_bias_prior.z() << "]\n\n";

  out << "Solver: cost " << result.summary.initial_cost << " -> " << result.summary.final_cost
      << " in " << result.summary.iterations << " iterations"
      << (result.summary.converged ? " (converged)" : " (NOT converged)") << "\n\n";

  out << "Calibration configuration\n=========================\n";
  for (std::size_t c = 0; c < chain.lenses.size(); ++c) {
    const Lens& lens = chain.lenses[c];
    out << "cam" << c << " (" << chain.topics[c] << "): " << Lens::KalibrModel(lens.type)
        << " " << List(lens.KalibrIntrinsics(), 8) << " " << List(lens.KalibrDistortion(), 8)
        << "\n";
  }
  out << "\nIMU configuration\n=================\n";
  out << "  rostopic: " << imu.topic << "\n  update_rate: " << imu.noise.update_rate << "\n";
  out << "  accelerometer_noise_density: " << imu.noise.accel_noise_density << "\n";
  out << "  accelerometer_random_walk: " << imu.noise.accel_random_walk << "\n";
  out << "  gyroscope_noise_density: " << imu.noise.gyro_noise_density << "\n";
  out << "  gyroscope_random_walk: " << imu.noise.gyro_random_walk << "\n";
  out << "\nSpline: pose order " << options.pose_spline_order << " at "
      << options.pose_knots_per_second << " knots/s, bias order " << options.bias_spline_order
      << " at " << options.bias_knots_per_second << " knots/s\n";
}

void WriteImuReportData(const std::string& prefix, const ImuCameraResult& result) {
  {
    std::ofstream out = Open(prefix + "-corners-imucam.csv");
    out << "camera,time,error_u,error_v,stamp_ns,point,u,v\n" << std::setprecision(10);
    for (const auto& c : result.corners) {
      out << c.camera << "," << c.time << "," << c.error.x() << "," << c.error.y()
          << "," << c.stamp << "," << c.point << "," << c.pixel.x() << "," << c.pixel.y() << "\n";
    }
  }
  {
    std::ofstream out = Open(prefix + "-imu-imucam.csv");
    out << "time,gyro_x,gyro_y,gyro_z,gyro_pred_x,gyro_pred_y,gyro_pred_z,"
           "accel_x,accel_y,accel_z,accel_pred_x,accel_pred_y,accel_pred_z,"
           "bg_x,bg_y,bg_z,ba_x,ba_y,ba_z\n"
        << std::setprecision(10);
    for (const auto& s : result.imu) {
      out << s.time;
      for (const Eigen::Vector3d* v : {&s.gyro_measured, &s.gyro_predicted, &s.accel_measured,
                                        &s.accel_predicted, &s.gyro_bias, &s.accel_bias}) {
        out << "," << v->x() << "," << v->y() << "," << v->z();
      }
      out << "\n";
    }
  }
}

void WriteResults(const std::string& path, const std::vector<CameraFrames>& cameras,
                  const CalibrationResult& result, const AprilGrid& grid) {
  std::ofstream out = Open(path);
  out << std::setprecision(6) << std::fixed;
  out << "Calibration results\n===================\nDiagnostics format 1\n";
  out << "Camera-system parameters:\n";
  for (std::size_t c = 0; c < result.cameras.size(); ++c) {
    const CameraResult& camera = result.cameras[c];
    const Lens& lens = camera.lens;
    out << "cam" << c << " (" << cameras[c].topic << "):\n";
    out << "    type: " << Lens::KalibrModel(lens.type) << "\n";
    out << "    distortion: " << List(lens.KalibrDistortion(), 8) << " +- "
        << List(camera.distortion_std, 8) << "\n";
    out << "    projection: " << List(lens.KalibrIntrinsics(), 8) << " +- "
        << List(camera.intrinsics_std, 8) << "\n";
    out << "    reprojection error: [" << camera.error_mean.x() << ", " << camera.error_mean.y()
        << "] +- [" << camera.error_std.x() << ", " << camera.error_std.y() << "]\n";
    out << "    views: " << camera.views << "   corners: " << camera.corners
        << "   outliers removed: " << camera.outliers << "\n\n";
  }
  for (std::size_t c = 1; c < result.cameras.size(); ++c) {
    const sym::Pose3d T = result.T_cam_cam0[c] * result.T_cam_cam0[c - 1].Inverse();
    const Eigen::Vector4d q = T.Rotation().Data();
    const Eigen::Vector3d t = T.Position();
    const auto& s = result.baseline_std[c];
    out << "baseline T_" << c << "_" << c - 1 << ":\n";
    out << "    q: [" << q(0) << ", " << q(1) << ", " << q(2) << ", " << q(3) << "] +- ["
        << s(0) << ", " << s(1) << ", " << s(2) << "]\n";
    out << "    t: [" << t(0) << ", " << t(1) << ", " << t(2) << "] +- [" << s(3) << ", "
        << s(4) << ", " << s(5) << "]\n";
    out << "    baseline length: " << t.norm() * 1e3 << " mm\n\n";
  }
  out << "Solver: cost " << result.summary.initial_cost << " -> " << result.summary.final_cost
      << " in " << result.summary.iterations << " iterations"
      << (result.summary.converged ? " (converged)" : " (NOT converged)") << "\n\n";
  out << "Target configuration\n====================\n";
  out << "  Type: aprilgrid\n";
  out << "  Tags:\n    Rows: " << grid.Rows() / 2 << "\n    Cols: " << grid.Cols() / 2 << "\n";
  out << "    Size: " << grid.tag_size() << " [m]\n    Spacing " << grid.tag_spacing() * grid.tag_size()
      << " [m]\n";
}

void WriteReportData(const std::string& prefix, const CalibrationResult& result) {
  {
    std::ofstream out = Open(prefix + "-corners-cam.csv");
    out << "camera,stamp_ns,point,u,v,error_u,error_v,outlier\n" << std::setprecision(10);
    for (const CornerRecord& c : result.corners) {
      out << c.camera << "," << c.stamp << "," << c.point << "," << c.pixel.x() << ","
          << c.pixel.y() << "," << c.error.x() << "," << c.error.y() << ","
          << (c.outlier ? 1 : 0) << "\n";
    }
  }
  {
    std::ofstream out = Open(prefix + "-poses-cam0.csv");
    out << "stamp_ns,x,y,z,qx,qy,qz,qw\n" << std::setprecision(12);
    for (const auto& [stamp, T_cam0_target] : result.T_cam0_target) {
      // The camera's pose in the target frame: the trajectory the report draws.
      const sym::Pose3d T = T_cam0_target.Inverse();
      const Eigen::Vector4d q = T.Rotation().Data();
      const Eigen::Vector3d t = T.Position();
      out << stamp << "," << t(0) << "," << t(1) << "," << t(2) << "," << q(0) << "," << q(1)
          << "," << q(2) << "," << q(3) << "\n";
    }
  }
  {
    std::ofstream out = Open(prefix + "-rig-cam.csv");
    out << "camera,x,y,z,qx,qy,qz,qw\n" << std::setprecision(12);
    for (std::size_t c = 0; c < result.T_cam_cam0.size(); ++c) {
      const sym::Pose3d T = result.T_cam_cam0[c].Inverse();  // camera c in the cam0 frame
      const Eigen::Vector4d q = T.Rotation().Data();
      const Eigen::Vector3d t = T.Position();
      out << c << "," << t(0) << "," << t(1) << "," << t(2) << "," << q(0) << "," << q(1) << ","
          << q(2) << "," << q(3) << "\n";
    }
  }
}

namespace {
void PoseParameters(YAML::Node node, const std::string& name, const sym::Pose3d& pose) {
  for (const auto axis : {"rx", "ry", "rz", "tx", "ty", "tz"})
    node["labels"].push_back(name + "." + axis);
  const Eigen::Matrix4d m = pose.ToHomogenousMatrix();
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 4; ++j) node["poses"][name].push_back(m(i, j));
}

void Parameters(YAML::Node node, const CalibrationResult& fit) {
  for (std::size_t c = 0; c < fit.cameras.size(); ++c) {
    const auto& lens = fit.cameras[c].lens;
    std::vector<std::string> names = {"fx", "fy", "cx", "cy"};
    if (lens.type == CameraModelType::kDoubleSphere) {
      names.insert(names.end(), {"xi", "alpha"});
    } else {
      for (std::size_t k = 0; k < lens.KalibrDistortion().size(); ++k)
        names.push_back("k" + std::to_string(k + 1));
    }
    const auto free = lens.FreeParameters();
    std::size_t j = 0;
    for (std::size_t i = 0; i < free.size(); ++i) {
      if (!free[i]) continue;
      const auto key = "cam" + std::to_string(c) + "." + names.at(j++);
      node["labels"].push_back(key);
      node["values"][key] = lens.params(i);
    }
  }
  for (std::size_t c = 1; c < fit.cameras.size(); ++c)
    PoseParameters(node, "T_" + std::to_string(c) + "_0", fit.T_cam_cam0[c]);
}

void Parameters(YAML::Node node, const ImuCameraResult& fit) {
  PoseParameters(node, "T_0_imu", fit.T_cam_imu.front());
  for (int c : fit.shift_leaders) {
    const auto key = "cam" + std::to_string(c) + ".dt";
    node["labels"].push_back(key);
    node["values"][key] = fit.time_shift[c];
  }
  if (fit.covariance.rows() > static_cast<int>(6 + fit.shift_leaders.size()))
    for (std::size_t c = 1; c < fit.T_cam_imu.size(); ++c)
      PoseParameters(node, "T_" + std::to_string(c) + "_0",
                     fit.T_cam_imu[c] * fit.T_cam_imu.front().Inverse());
}

template <class Fit>
void RecordFit(YAML::Node node, const Fit& fit) {
  node["converged"] = fit.summary.converged;
  Parameters(node, fit);
  const auto& cov = fit.covariance;
  if (static_cast<int>(node["labels"].size()) != cov.rows())
    throw std::runtime_error("Covariance parameter count mismatch");
  for (int i = 0; i < cov.rows(); ++i)
    for (int j = 0; j < cov.cols(); ++j) node["covariance"][i].push_back(cov(i,j));
}

template <class Fit, class Solve>
void Diagnostics(const std::string& filename, const Fit& fit,
                 const std::vector<CameraFrames>& cameras, Solve solve) {
  YAML::Node data;
  RecordFit(data["full"], fit);
  const auto& ref = cameras.front().frames;
  const Timestamp mid = ref.begin()->first + (ref.rbegin()->first - ref.begin()->first) / 2;
  data["midpoint_ns"] = mid;
  for (bool early : {true, false}) {
    const std::string name = early ? "early" : "late";
    std::printf("Checking repeatability on the %s half...\n", name.c_str());
    std::fflush(stdout);
    auto subset = cameras;
    try {
      for (auto& camera : subset) {
        auto& f = camera.frames;
        auto cut = f.lower_bound(mid);
        if (early) f.erase(cut, f.end());
        else f.erase(f.begin(), cut);
        data[name]["views"].push_back(f.size());
        if (f.size() < 3) throw std::runtime_error("Insufficient views");
      }
      RecordFit(data[name], solve(subset, mid, early));
    } catch (const std::exception& e) {
      data[name]["error"] = e.what();
      std::fprintf(stderr, "Repeatability unavailable (%s): %s\n", name.c_str(), e.what());
    }
  }
  YAML::Emitter out;
  out.SetDoublePrecision(17);
  out << data;
  Open(filename) << out.c_str() << "\n";
}
}  // namespace

void WriteDiagnostics(const std::string& prefix, const CalibrationResult& result,
                      const CameraCalibrator& solver, const std::vector<CameraFrames>& cameras) {
  Diagnostics(prefix + "-fits-cam.yaml", result, cameras,
              [&](const auto& subset, Timestamp, bool) { return solver.Calibrate(subset); });
}

void WriteDiagnostics(const std::string& prefix, const ImuCameraResult& result,
                      const ImuCameraCalibrator& solver, const std::vector<CameraFrames>& cameras,
                      const std::vector<ImuMeasurement>& imu) {
  Diagnostics(prefix + "-fits-imucam.yaml", result, cameras,
              [&](const auto& subset, Timestamp mid, bool early) {
                std::vector<ImuMeasurement> samples;
                for (const auto& s : imu)
                  if ((s.stamp < mid) == early) samples.push_back(s);
                return solver.Calibrate(subset, samples);
              });
}

}  // namespace vio::calib
