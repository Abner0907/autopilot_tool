#include "native.h"
#include <vio/calibration/camera_calibrator.hpp>
#include <vio/calibration/imu_camera_calibrator.hpp>
namespace native
{
void CheckSynchronised(const std::vector<CameraFrames>& cameras, bool allow)
{
  constexpr double kMaxSkewMs = 2.0;
  for (std::size_t a = 0; a < cameras.size(); ++a)
  {
    for (std::size_t b = a + 1; b < cameras.size(); ++b)
    {
      std::vector<double> skews_ms;
      for (const auto& [stamp, observation] : cameras[a].frames)
      {
        const auto it = cameras[b].frames.find(stamp);
        if (it == cameras[b].frames.end())
          continue;
        if (observation.capture == 0 || it->second.capture == 0)
          continue;
        skews_ms.push_back(std::abs(static_cast<double>(it->second.capture - observation.capture)) * 1e-6);
      }
      if (skews_ms.empty())
        continue;
      std::nth_element(skews_ms.begin(), skews_ms.begin() + skews_ms.size() / 2, skews_ms.end());
      const double median_ms = skews_ms[skews_ms.size() / 2];
      if (median_ms <= kMaxSkewMs)
        continue;

      std::ostringstream message;
      message << "camera " << b << " was exposed a median " << median_ms << " ms apart from camera " << a
              << " over " << skews_ms.size()
              << " shared frames: they do not appear hardware-synchronised";
      if (!allow)
      {
        throw std::runtime_error(message.str() +
                                 " (use the stationary override only for a static target and rig)");
      }
      std::fprintf(stderr, "warning: %s -- continuing because of --allow-unsynchronised\n",
                   message.str().c_str());
    }
  }
}
J solve(J q, const Recording& r, bool joint)
{
  string key = joint ? "joint" : "stereo", stage = joint ? "imucam" : "cam", output = str(q, "prefix");
  auto range = q.value(key, J::array());
  auto timing = r.timing(range, joint);
  save(output + "-timing-" + stage + ".json", timing.dump(2));
  if (!timing["issues"].empty())
  {
    string issue = timing["issues"].front();
    require(!joint, issue);
    std::cerr << "Camera-IMU only: " << issue << std::endl;
  }
  const auto basis = r.clock.substr(0, r.clock.find('/'));
  const auto clock = joint && r.restricted ? basis + "/imu-window" : r.clock;
  auto grid = AprilGrid::FromYaml(str(q, "target"));
  auto csv = detections(q, r, joint, timing);
  VerifiedImuWindow window{};
  auto verified = r.restricted && joint ? &window : nullptr;
  auto cameras = ReadDetections(csv, clock, verified);
  require(cameras.size() == r.ids.size() && !cameras.empty(), "Invalid camera selection");
  for (int i = 0; i < cameras.size(); i++)
    require(cameras[i].topic == topic(r.ids[i]) && cameras[i].recording_start == r.start,
            "Stale detection origin or topic");
  double sigma = q.value("sigma", 1.);
  require(sigma > 0, "Pixel uncertainty must be positive");
  std::cerr << "@phase Solving" << std::endl;
  if (!joint)
  {
    CheckSynchronised(cameras, q.value("unsynced", false));
    CalibratorOptions options;
    options.pixel_sigma = sigma;
    options.verbose = q.value("verbose", false);
    auto models = q.value("models", vector<string>(cameras.size(), "pinhole-equi"));
    require(models.size() == cameras.size(), "Model count differs from camera count");
    for (auto& m : models)
    {
      auto type = Lens::TypeFromKalibrModel(m);
      require(bool(type), "Unknown lens " + m);
      options.models.push_back(*type);
    }
    const bool check_pairs = r.restricted;
    const vio::calib::CameraCalibrator calibrator(grid, options);
    const vio::calib::CalibrationResult result = calibrator.Calibrate(cameras);

    const std::string camchain = output + "-camchain.yaml";
    const std::string results = output + "-results-cam.txt";
    vio::calib::WriteCamchain(camchain, cameras, result, basis, check_pairs);
    vio::calib::WriteResults(results, cameras, result, grid);
    vio::calib::WriteReportData(output, result);
    vio::calib::WriteDiagnostics(output, result, calibrator, cameras);
  }
  else
  {
    auto chain = ReadCamchain(str(q, "cameraChain"), basis);
    auto imu_config = ReadImuConfig(str(q, "imu"));
    imu_config.topic = r.imuTopic;
    require(chain.topics.size() == cameras.size(), "Camera count differs from chain");
    for (int i = 0; i < cameras.size(); ++i)
      require(chain.topics[i] == cameras[i].topic, "Camera order differs from chain");
    ImuCameraOptions options;
    options.pixel_sigma = sigma;
    options.verbose = q.value("verbose", false);
    options.max_iterations = q.value("iterations", 30);
    options.estimate_time_shift = q.value("time", true);
    options.estimate_chain_extrinsics = q.value("recompute", false);
    require(options.max_iterations > 0, "Invalid iteration count");
    if (timing.contains("bounds"))
    {
      auto w = timing.at("bounds");
      if (verified)
        require(window.first == w[0] && window.last == w[1] && window.count == w[2],
                "Inconsistent verified window");
      window = {w[0].get<vio::Timestamp>(), w[1].get<vio::Timestamp>(), w[2].get<size_t>()};
      verified = &window;
    }
    vector<ImuMeasurement> imu;
    for (auto& s : r.samples)
      imu.push_back(s.m);
    if (!verified)
      std::stable_sort(imu.begin(), imu.end(), [](auto& a, auto& b) { return a.stamp < b.stamp; });
    if (verified)
    {
      // The raw timing audit checked every raw sequence and FSYNC edge. Use exactly
      // those samples. Padding or a second relative trim can cross a gap.
      imu.erase(std::remove_if(imu.begin(), imu.end(), [&](const auto& s)
                               { return s.stamp < window.first || s.stamp > window.last; }),
                imu.end());
      if (imu.size() != window.count || imu.front().stamp != window.first || imu.back().stamp != window.last)
        throw std::runtime_error("IMU samples differ from the checked interval");
      for (std::size_t i = 1; i < imu.size(); ++i)
      {
        const auto dt = imu[i].stamp - imu[i - 1].stamp;
        if (dt < 1000000 || dt > 3000000)
          throw std::runtime_error("Discontinuous IMU sample timestamps in selected window");
      }
      for (const auto& camera : cameras)
      {
        for (const auto& entry : camera.frames)
        {
          const auto capture = entry.second.capture;
          if (capture < window.first || capture > window.last)
            throw std::runtime_error("Camera observation outside verified IMU window");
        }
      }
      std::printf("  using %zu samples in verified camera-IMU window only\n", imu.size());
    }
    else if (!range.empty())
    {
      auto lo = r.start + ns(range[0]) - 500000000, hi = r.start + ns(range[1]) + 500000000;
      imu.erase(
          std::remove_if(imu.begin(), imu.end(), [=](const auto& s) { return s.stamp < lo || s.stamp > hi; }),
          imu.end());
    }
    require(imu.size() >= 200, "Too few IMU samples");
    bool verify_window = r.restricted;
    const vio::calib::ImuCameraCalibrator calibrator(grid, chain, imu_config.noise, options);
    const vio::calib::ImuCameraResult result = calibrator.Calibrate(cameras, imu);

    const std::string camchain = output + "-camchain-imucam.yaml";
    const std::string results = output + "-results-imucam.txt";
    vio::calib::WriteImuCamchain(camchain, chain, result, options.estimate_time_shift ? basis : "unknown",
                                 verify_window ? verified : nullptr);
    vio::calib::WriteImuResults(results, chain, imu_config, options, result);
    vio::calib::WriteImuReportData(output, result);
    vio::calib::WriteDiagnostics(output, result, calibrator, cameras, imu);
  }
  return timing;
}
} // namespace native
