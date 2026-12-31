#include "geometry.h"
namespace native
{
J exports(const J&);
J dispatch(const J& q)
{
  auto task = str(q, "action"), chain = str(q, "chain");
  if (task == "rig")
    return rig(q);
  if (task == "inspect")
  {
    Recording r(q, true);
    return {{"models", models(str(q, "config"))},
            {"duration", r.duration()},
            {"topics", r.topics},
            {"clock", r.clock}};
  }
  if (task == "quality")
    return quality(chain, q);
  if (task == "diagnostics")
    return report(chain, q, false);
  if (task == "chain")
  {
    auto root = YAML::Load(read(chain));
    string ids, msg;
    for (int i = 0; i < root.size(); ++i)
    {
      auto c = root[cam(i)];
      Camera lens(c, Pose::Identity(), true);
      string name = c["rostopic"].as<string>();
      int id = -1;
      for (int j = 0; j < 4; j++)
        if (topic(j) == name)
          id = j;
      require(id >= 0, "Invalid camera topic");
      if (i)
        ids += " ";
      ids += std::to_string(id);
      msg += name + "   " + lens.kind + "   f=" + std::to_string(lens.fx) + "   " +
             c["timestamp_basis"].as<string>("unknown") + "\n";
    }
    return {{"ids", ids}, {"summary", msg}};
  }
  if (task == "apply" || task == "diff")
    return config(q);
  if (task == "exports")
    return exports(q);
  if (task == "allan")
  {
    J opts = {{"mcap", str(q, "stationary")}, {"topic", str(q, "allanTopic", "/imu/data")}};
    Recording recording(opts);
    auto& samples = recording.samples;
    bool sequence = std::all_of(samples.begin(), samples.end(), [](auto& s) { return s.seq >= 0; });
    std::stable_sort(samples.begin(), samples.end(),
                     [=](auto& a, auto& b) { return sequence ? a.seq < b.seq : a.m.stamp < b.m.stamp; });
    return allan(q, recording);
  }
  require(!q.at("cameras").empty() && q.at("cameras").size() <= 4, "Select one to four cameras");
  Recording r(q);
  if (task == "scan")
    return scan(q, r, q.at("stereo"));
  if (task == "preview")
    return preview(q, r);
  require(task == "joint" || task == "stereo", "Unsupported task");
  bool joint = task == "joint";
  string prefix = str(q, "prefix");
  solve(q, r, joint);
  std::cerr << "@phase Checking calibration quality" << std::endl;
  audit(prefix, joint);
  if (q.value("pdf", true))
  {
    std::cerr << "@phase Writing PDF report" << std::endl;
    report(prefix + (joint ? "-camchain-imucam.yaml" : "-camchain.yaml"), q, true);
  }
  return J::object();
}
} // namespace native
