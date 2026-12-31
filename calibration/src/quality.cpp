#include "geometry.h"
#include <QFileInfo>
namespace native
{
Paths::Paths(const string& path) : chain(path)
{
  bool joint = qt(path).endsWith("-camchain-imucam.yaml");
  stage = joint ? "imucam" : "cam";
  string suffix = joint ? "-camchain-imucam.yaml" : "-camchain.yaml";
  prefix = qt(path).endsWith(qt(suffix)) ? path.substr(0, path.size() - suffix.size()) : path;
  results = prefix + "-results-" + stage + ".txt";
  file = prefix + "-quality-" + stage + ".json";
}
J Paths::load() const
{
  auto o = J::parse(read(file));
  require(o.at("version") == 1 && o.at("stage") == stage && o.at("digest") == hash(),
          "Stale or mismatched quality report. Recalibrate.");
  return o;
}
static string fmt(double x)
{
  return QString::number(x, 'g', 5).toStdString();
}
J quality(const string& path, const J& q)
{
  Paths p(path);
  J warnings = J::array(), errors = J::array();
  auto root = YAML::Load(read(path));
  string summary = QFileInfo(qt(path)).fileName().toStdString();
  std::map<string, vector<double>> focals;
  vector<double> shifts;
  std::map<int, vector<double>> pair_shifts;
  string basis;
  require(root.size() > 0 && root.size() <= 4, "Expected 1-4 cameras");
  bool joint = p.stage == "imucam";
  for (int i = 0; i < root.size(); i++)
  {
    auto c = root[cam(i)];
    Camera a(c, Pose::Identity(), true);
    if (a.fx <= 50 || a.fy <= 50 || std::max(a.fx, a.fy) > 1.15 * std::min(a.fx, a.fy))
      errors.push_back(cam(i) + " invalid focal length or aspect");
    if (a.kind == "ds" && (a.k[1] <= 0 || a.k[1] >= 1 || std::abs(a.k[0]) > 2))
      errors.push_back(cam(i) + " invalid double sphere parameters");
    int pair_group = i / 2;
    if (c["rostopic"] && c["rostopic"].IsScalar())
    {
      int slot_id = -1;
      if (sscanf(c["rostopic"].as<string>().c_str(), "/cam%d/image", &slot_id) == 1 && slot_id >= 0)
        pair_group = slot_id / 2;
    }
    focals["p" + std::to_string(pair_group) + "_" + a.kind + fmt(a.w) + "x" + fmt(a.h)].push_back(
        .5 * (a.fx + a.fy));
    if (basis.empty() && c["timestamp_basis"] && c["timestamp_basis"].IsScalar())
      basis = c["timestamp_basis"].as<string>();
    if (c["timeshift_cam_imu"])
    {
      const double sh = c["timeshift_cam_imu"].as<double>();
      shifts.push_back(sh);
      pair_shifts[pair_group].push_back(sh);
    }
  }
  auto spread = [](auto& v)
  { return *std::max_element(v.begin(), v.end()) - *std::min_element(v.begin(), v.end()); };
  const double rig_limit = (basis == "dma-v1-1080p30") ? .008 : .002;
  bool bad_shift = !shifts.empty() && (!std::all_of(shifts.begin(), shifts.end(),
                                                    [](double x) { return std::isfinite(x); }) ||
                                       spread(shifts) > rig_limit + 1e-12);
  for (auto& [pg, v] : pair_shifts)
    if (v.size() >= 2 && spread(v) > .002 + 1e-12)
      bad_shift = true;
  if (bad_shift)
    errors.push_back("Invalid camera timing or spread exceeds limit");
  for (auto& [key, v] : focals)
  {
    double f = 1 + spread(v) / *std::min_element(v.begin(), v.end());
    if (f > 1.25)
      (f > 1.5 ? errors : warnings).push_back("Sibling focal ratio " + fmt(f));
  }
  if (!std::filesystem::exists(p.results))
    errors.push_back("Missing solver residuals " + p.results);
  else
  {
    auto text = read(p.results);
    if (text.find("(converged)") == string::npos)
      (text.find("Solver:") == string::npos ? warnings : errors).push_back("Solver convergence unverified");
    else
      summary += "   |   converged";
    std::istringstream lines(text);
    string line;
    int i = -1;
    std::set<int> checked;
    double g = NAN, a = NAN;
    while (getline(lines, line))
    {
      double mx, my, sx, sy, c;
      int j, n;
      if (sscanf(line.c_str(), "cam%d (", &j) == 1)
        i = j;
      if (sscanf(line.c_str(), " views: %d", &n) == 1 && n < 30)
        warnings.push_back(cam(i) + " fewer than 30 views");
      if (sscanf(line.c_str(), " reprojection error: [%lf, %lf] +- [%lf, %lf]", &mx, &my, &sx, &sy) == 4 ||
          sscanf(line.c_str(), "Reprojection error (cam%d) [px]: mean [%lf, %lf] std [%lf, %lf]", &i, &mx,
                 &my, &sx, &sy) == 5)
      {
        checked.insert(i);
        summary += "   |   " + cam(i) + " std " + fmt(sx) + ", " + fmt(sy) + " px";
        if (!(std::abs(mx) <= .5 && std::abs(my) <= .5 && std::abs(sx) <= 1.5 && std::abs(sy) <= 1.5))
          errors.push_back(cam(i) + " reprojection exceeds mean 0.5 or std 1.5 px");
      }
      if (sscanf(line.c_str(), " time-shift correlation (cam%d): %lf", &j, &c) == 2 && c < .65)
        warnings.push_back(cam(j) + " weak time correlation " + fmt(c));
      sscanf(line.c_str(), "Gyroscope error (imu0) [rad/s]: mean %lf", &g);
      sscanf(line.c_str(), "Accelerometer error (imu0) [m/s^2]: mean %lf", &a);
    }
    if (text.find("Solver: cost") != string::npos)
    {
      for (int k = 0; k < root.size(); k++)
        if (!checked.count(k))
          errors.push_back(cam(k) + " missing reprojection statistics");
      if (joint)
      {
        summary += "   |   gyro " + fmt(g) + " rad/s   accel " + fmt(a) + " m/s²";
        if (!(std::abs(g) <= .05 && std::abs(a) <= .25))
          errors.push_back("Invalid or excessive IMU residuals");
      }
    }
    if (!std::filesystem::exists(p.file))
      (text.find("Diagnostics format 1") != string::npos ? errors : warnings)
          .push_back("Missing fit diagnostics");
    else
    {
      auto o = p.load();
      auto t = o.at("timing");
      if (t.contains("unsupported"))
        warnings.push_back(t["unsupported"]);
      for (auto& w : t.at("issues"))
        (joint ? errors : warnings).push_back("Camera-IMU window: " + w.get<string>());
      for (auto& pair : o.at("pairs"))
      {
        if (pair.at("views") < 30)
          warnings.push_back("Fewer than 30 common target views");
        for (int i = 0; i < 2; i++)
        {
          auto v = pair["sides"][i].at("supported_overlap");
          if (v.is_null() || v < .60)
            warnings.push_back(cam(pair["indices"][i]) + " weak shared grid support at 1 m");
        }
      }
      int j = 0;
      for (auto& cs : o.at("coverage"))
      {
        string id = cam(j++);
        double b = cs.at("border_frac"), grid = cs.at("grid_coverage");
        summary += "   |   " + id + " border " + fmt(100 * b) + "% grid " + fmt(100 * grid) + "%";
        if (b < .08)
          warnings.push_back(id + " full-image border " + fmt(100 * b) + "% < 8%");
        if (grid < .6)
          warnings.push_back(id + " full-image grid " + fmt(100 * grid) + "% < 60%");
        if (!str(cs, "edge_note").empty())
          warnings.push_back(id + " " + str(cs, "edge_note"));
      }
      auto s = o.at("observability").at("strongest");
      if (std::abs(s[2].get<double>()) >= .98)
        warnings.push_back("Strong parameter correlation " + s[0].get<string>() + " / " + s[1].get<string>() +
                           " " + fmt(s[2]));
      auto split = o.at("split");
      if (split.contains("issue"))
        warnings.push_back("Repeatability: " + str(split, "issue"));
      else
        for (auto& [label, z] : split.at("z").items())
          if (z > 3)
            warnings.push_back(label + " split difference " + fmt(z) + " combined sigma");
    }
  }
  return {{"summary", summary}, {"warnings", warnings}, {"errors", errors}};
}
} // namespace native
