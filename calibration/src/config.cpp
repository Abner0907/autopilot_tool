#include "geometry.h"
#include <QDir>
#include <QFileInfo>
#include <QLockFile>
#include <QRegularExpression>
#include <QTemporaryFile>
#include <algorithm>
#include <optional>
namespace native
{
static int slot(YAML::Node c)
{
  auto name = c["rostopic"].as<string>();
  for (int i = 0; i < 4; i++)
    if (name == topic(i))
      return i;
  throw std::runtime_error("Unknown slot: " + name);
}
void validateRig(YAML::Node cameras)
{
  string basis;
  std::map<int, double> dt;
  double lo = 1, hi = -1;
  for (int i = 0; i < 4; i++)
  {
    auto c = cameras[cam(i)];
    if (!c || !c["enabled"].as<bool>(true))
      continue;
    string b = c["timestamp_basis"].as<string>("");
    if (basis.empty())
      basis = b;
    require((b == "dma-v1-1080p30" || b == "fsync-v1-1080p30") && b == basis,
            "Mixed or missing timestamp basis");
    require(c["resolution"].as<vector<int>>() == vector<int>{1920, 1080}, "Expected 1920 x 1080");
    double t = c["time_offset"].as<double>();
    require(std::abs(t) <= .1, "Invalid shift");
    if (i % 2 && dt.count(i - 1))
      require(std::abs(t - dt[i - 1]) <= .002000000001, "Stereo shift spread exceeds 2 ms");
    lo = std::min(lo, t);
    hi = std::max(hi, t);
    dt[i] = t;
  }
  require(dt.empty() || hi - lo <= (basis == "dma-v1-1080p30" ? .008 : .002) + 1e-12,
          "Invalid rig clock spread");
}
// Patch only named fields of a block-style rig. Keep comments and unrelated settings.
string replaceFields(string text, int indent, string section, const std::map<string, string>& fields)
{
  auto lines = qt(text).split('\n');
  QString lead(indent, ' '), child(indent + 2, ' ');
  int a = lines.indexOf(QRegularExpression("^" + lead + qt(section) + ":\\s*(#.*)?$"));
  require(a >= 0, "Missing block " + section);
  int b = a + 1;
  auto code = [](QString s) { return !s.trimmed().isEmpty() && !s.trimmed().startsWith('#'); };
  while (b < lines.size() && (!code(lines[b]) || lines[b].startsWith(child)))
    b++;
  for (auto& [key, val] : fields)
  {
    QString row = child + qt(key) + ": ";
    int i = a + 1;
    for (; i < b; i++)
      if (lines[i].startsWith(child + qt(key) + ":"))
        break;
    if (i < b)
    {
      int j = i + 1;
      while (j < b && lines[j].startsWith(child + " ") && code(lines[j]))
        j++;
      int comment = lines[i].indexOf('#');
      auto tail = comment < 0 ? QString() : "  " + lines[i].mid(comment);
      lines.erase(lines.begin() + i, lines.begin() + j);
      b -= j - i;
      lines.insert(i, row + qt(val) + tail);
    }
    else
      lines.insert(a + 1, row + qt(val));
    b++;
  }
  return lines.join('\n').toStdString();
}
namespace
{
using Node = YAML::Node;
void checkKeys(const Node& n, int depth = 0)
{
  require(depth < 48, "Recursive or excessively nested YAML");
  if (n.IsMap())
  {
    std::set<string> keys;
    for (auto item : n)
    {
      auto k = item.first.as<string>();
      require(k != "<<" && keys.insert(k).second, "Ambiguous or duplicate YAML key: " + k);
      checkKeys(item.second, depth + 1);
    }
  }
  else if (n.IsSequence())
    for (auto v : n)
      checkKeys(v, depth + 1);
}
Node document(const string& text)
{
  require(text.find(char(0)) == string::npos, "Binary YAML input");
  auto docs = YAML::LoadAll(text);
  require(docs.size() <= 1, "Choose a single rig document");
  Node root = docs.empty() ? Node() : docs.front();
  if (root.IsNull())
    return Node(YAML::NodeType::Map);
  require(root.IsMap(), "The destination must contain a YAML mapping. Choose a new rig path.");
  checkKeys(root);
  return root;
}
void setBlock(Node node)
{
  node.SetStyle(YAML::EmitterStyle::Block);
}
void normalize(Node root, J& messages)
{
  auto defaults = YAML::Load(read(":/config/octopus_rig.yaml"));
  setBlock(root);
  for (string k : {"imu", "cameras"})
  {
    if (!root[k] || root[k].IsNull())
      root[k] = Node(YAML::NodeType::Map);
    require(root[k].IsMap(), "Expected a map at " + k + ". Choose a new file or fix the invalid section.");
    auto detached = YAML::Clone(root[k]);
    root.remove(k);
    root[k] = detached;
    setBlock(root[k]);
  }
  auto imu = root["imu"];
  bool filled = false;
  for (auto item : defaults["imu"])
  {
    auto k = item.first.as<string>();
    if (!imu[k] || imu[k].IsNull())
    {
      imu[k] = item.second;
      filled = true;
    }
  }
  if (filled)
    messages.push_back("Missing IMU fields use the bundled ICM-42688 preset. Verify the noise and rate.");
  auto rate = imu["rate"].as<double>(), gravity = imu["gravity"].as<double>();
  require(rate > 10 && rate <= 10000 && gravity >= 9.5 && gravity <= 10.1 &&
              !imu["topic"].as<string>().empty(),
          "Invalid IMU topic, rate or gravity");
  for (string key : {"accel_noise_density", "accel_random_walk", "gyro_noise_density", "gyro_random_walk"})
  {
    auto v = imu[key].as<double>();
    require(std::isfinite(v) && v > 0, "Invalid IMU " + key);
  }

  Node pairs = YAML::Clone(defaults["stereo_pairs"]);
  auto previous = root["stereo_pairs"];
  require(!previous || previous.IsNull() || previous.IsSequence(), "Expected stereo_pairs to be a list");
  std::set<int> unique;
  if (previous.IsSequence())
    for (auto p : previous)
    {
      if (p.IsNull())
        continue;
      require(p.IsMap(), "Invalid stereo pair entry");
      int left = p["left"].as<int>(-1), right = p["right"].as<int>(-1);
      if (left < 0 && right < 0)
        continue;
      if (left < 0)
        left = right - 1;
      require((left == 0 || left == 2) && (right < 0 || right == left + 1) && unique.insert(left).second,
              "Conflicting stereo pair mapping");
      for (auto kv : p)
        if (!kv.second.IsNull())
          pairs[left / 2][kv.first.as<string>()] = kv.second;
    }
  root.remove("stereo_pairs");
  root["stereo_pairs"] = pairs;
}
void matrix(Node n, const Pose& T)
{
  Node rows(YAML::NodeType::Sequence);
  for (int j = 0; j < 4; j++)
  {
    Node row(YAML::NodeType::Sequence);
    for (int k = 0; k < 4; k++)
      row.push_back(T(j, k));
    row.SetStyle(YAML::EmitterStyle::Flow);
    rows.push_back(row);
  }
  n["T_B_C"] = rows;
}
bool missing(Node c, const string& k)
{
  return !c[k] || c[k].IsNull();
}
bool calibrated(Node c)
{
  for (string k : {"T_B_C", "intrinsics", "resolution", "distortion_model", "distortion_coeffs",
                   "timestamp_basis", "time_offset"})
    if (missing(c, k))
      return false;
  return true;
}
void checkCamera(Node c, int i)
{
  Camera lens(c, pose(c["T_B_C"]), false);
  double offset = c["time_offset"].as<double>();
  auto b = c["timestamp_basis"].as<string>();
  require((b == "dma-v1-1080p30" || b == "fsync-v1-1080p30") && std::abs(offset) <= .1,
          cam(i) + " invalid clock or offset");
  require(lens.fx > 10 && lens.fy > 10 && lens.cx >= 0 && lens.cx < lens.w && lens.cy >= 0 &&
              lens.cy < lens.h && c["distortion_coeffs"].size() >= (lens.kind == "ds" ? 2u : 4u),
          cam(i) + " invalid camera parameters");
}
string backup(const string& file, const string& original)
{
  QTemporaryFile copy(qt(file + ".XXXXXX.bak"));
  require(copy.open() && copy.write(original.data(), original.size()) == qint64(original.size()) &&
              copy.flush(),
          "Cannot back up destination");
  copy.setAutoRemove(false);
  return copy.fileName().toStdString();
}

// A stereo solve and its Camera-IMU refinement share a slot list. Only collapse
// matching exports from one prefix. Never infer a pairing from filenames alone.
struct Source
{
  string path;
  Node chain;
  vector<int> ids;
  bool joint;
  explicit Source(const string& file) : path(file), chain(document(read(file))), joint(false)
  {
    require(chain.size() > 0 && chain.size() <= 4, "Expected a camchain containing one to four cameras");
    require(chain.IsMap() && chain["cam0"].IsMap(),
            "Choose a calibrated camchain YAML as the primary or other pair result.");
    joint = bool(chain["cam0"]["T_cam_imu"]);
    std::set<int> seen;
    for (int i = 0; i < chain.size(); ++i)
    {
      auto c = chain[cam(i)];
      require(c.IsMap() && c["rostopic"].IsScalar(), "Missing camera topic in " + file);
      int id = slot(c);
      require(seen.insert(id).second, "Duplicate camera topic in " + file);
      require(bool(c["T_cam_imu"]) == joint && bool(c["timeshift_cam_imu"]) == joint,
              "Incomplete Camera-IMU result: " + file);
      ids.push_back(id);
    }
  }
  string label() const
  {
    string label = "CSI";
    for (int id : ids)
      label += " " + std::to_string(id);
    return label;
  }
};
bool sameLens(const Node& a, const Node& b)
{
  if (a["camera_model"].as<string>() != b["camera_model"].as<string>() ||
      a["distortion_model"].as<string>() != b["distortion_model"].as<string>() ||
      a["resolution"].as<vector<int>>() != b["resolution"].as<vector<int>>())
    return false;
  for (string k : {"intrinsics", "distortion_coeffs"})
  {
    auto x = a[k].as<vector<double>>(), y = b[k].as<vector<double>>();
    if (x.size() != y.size() || !std::equal(x.begin(), x.end(), y.begin(),
                                            [](double l, double r) {
                                              return std::isfinite(l) && std::isfinite(r) &&
                                                     std::abs(l - r) <= 1.e-10 * std::max(1., std::abs(l));
                                            }))
      return false;
  }
  return true;
}

// Compare values by YAML path so reformatting and reordering do not obscure calibration changes.
void changes(const Node& before, const Node& after, const string& path, J& rows)
{
  if ((before.IsMap() && (after.IsMap() || after.IsNull())) ||
      (after.IsMap() && (before.IsMap() || before.IsNull())))
  {
    std::set<string> keys;
    for (auto node : {before, after})
      if (node.IsMap())
        for (auto kv : node)
          keys.insert(kv.first.as<string>());
    for (const auto& k : keys)
    {
      Node left = before.IsMap() && before[k] ? before[k] : Node();
      Node right = after.IsMap() && after[k] ? after[k] : Node();
      changes(left, right, path.empty() ? k : path + "." + k, rows);
    }
    return;
  }
  if (before.IsSequence() && after.IsSequence() && before.size() == after.size())
  {
    for (size_t i = 0; i < before.size(); i++)
      changes(before[i], after[i], path + "[" + std::to_string(i) + "]", rows);
    return;
  }
  auto oldText = before.IsNull() ? string() : YAML::Dump(before);
  auto newText = after.IsNull() ? string() : YAML::Dump(after);
  if (oldText != newText)
    rows.push_back({path, oldText, newText});
}
} // namespace
J config(const J& q)
{
  const string file = str(q, "config"), primary = str(q, "applyChain"), other = str(q, "companion");
  const bool preview = str(q, "action") == "diff";
  QFileInfo target(qt(file));
  require(target.isAbsolute() && QRegularExpression("\\.ya?ml$", QRegularExpression::CaseInsensitiveOption)
                                     .match(target.fileName())
                                     .hasMatch(),
          "Choose a .yaml or .yml destination");
  require(!primary.empty(), "Select a camchain");
  for (auto path : {primary, other, str(q, "target"), str(q, "imu")})
    if (!path.empty())
      require(target != QFileInfo(qt(path)), "Choose a destination distinct from the input YAML files");
  require(!target.isSymLink() && (!target.exists() || target.isFile()), "Choose a regular YAML file");
  QLockFile lock(qt(file + ".lock"));
  if (!preview)
  {
    require(QDir().mkpath(target.absolutePath()), "Cannot create the destination folder");
    require(lock.tryLock(), "The rig is being edited");
  }
  const bool exists = QFileInfo::exists(qt(file));
  const auto original = exists ? read(file) : string();
  auto root = document(original);
  require(!root["cam0"] && !root["target_type"] && !root["rostopic"],
          "This is a calibration input, not a rig. Select another destination.");
  J messages = J::array(), errors = J::array(), warnings = J::array();
  normalize(root, messages);
  auto cameras = root["cameras"];
  for (auto field : cameras)
  {
    auto key = field.first.as<string>();
    require(key == "cam0" || key == "cam1" || key == "cam2" || key == "cam3",
            "Unexpected camera slot: " + key);
  }
  vector<Source> sources;
  sources.emplace_back(primary);
  const auto ids = sources.front().ids;
  if (q.contains("cameras"))
    require(ids == q.at("cameras").get<vector<int>>(),
            "Primary file contains " + sources.front().label() + ". Check the selected CSI slots.");
  std::optional<size_t> skip;
  if (!other.empty())
  {
    sources.emplace_back(other);
    const auto& a = sources[0];
    const auto& b = sources[1];
    require(a.ids.size() == 2 && b.ids.size() == 2, "Use one result per stereo pair, or clear Other pair.");
    for (const auto& src : sources)
      require(src.ids[0] / 2 == src.ids[1] / 2, "Expected a CSI 0 + 1 or CSI 2 + 3 stereo pair.");
    if (a.ids[0] / 2 == b.ids[0] / 2)
    {
      string help = "Both files cover " + a.label() +
                    ". Select one Camera-IMU result and clear Other pair, or choose the other CSI pair.";
      require(a.ids == b.ids && a.joint != b.joint, help);
      Paths pa(primary), pb(other);
      require(pa.prefix == pb.prefix && pa.stage != pb.stage && (pa.stage == "imucam") == a.joint, help);
      for (int i = 0; i < 2; i++)
      {
        auto x = a.chain[cam(i)], y = b.chain[cam(i)];
        require(x["timestamp_basis"].as<string>() == y["timestamp_basis"].as<string>(),
                "Stereo and Camera-IMU timestamp bases differ. Check the selected results.");
        require(sameLens(x, y), "Stereo and Camera-IMU intrinsics differ. Check the selected results.");
      }
      skip = a.joint ? 1 : 0;
      messages.push_back("Both files cover " + a.label() +
                         ". Using only the Camera-IMU solution for this pair. No second pair was supplied.");
    }
    else
    {
      require(a.joint && b.joint, "For two different pairs, select both *-camchain-imucam.yaml files. Clear "
                                  "Other pair to import stereo geometry alone.");
    }
  }
  J selected = J::array();
  std::set<int> used;
  const Pose bodyFromImu = root["imu"]["T_B_I"] ? pose(root["imu"]["T_B_I"]) : Pose::Identity();
  string basis;
  std::array<bool, 4> incomplete{}, wasPending{};
  for (int i = 0; i < 4; i++)
  {
    if (missing(cameras, cam(i)))
      cameras[cam(i)] = Node(YAML::NodeType::Map);
    auto c = cameras[cam(i)];
    require(c.IsMap(), "Invalid block " + cam(i));
    // Detach aliased camera maps before editing any of their members.
    auto copy = YAML::Clone(c);
    cameras.remove(cam(i));
    cameras[cam(i)] = copy;
    setBlock(copy);
    wasPending[i] = copy["calibration_pending"].as<bool>(false);
    if (missing(copy, "topic"))
      copy["topic"] = topic(i);
    require(copy["topic"].as<string>() == topic(i), cam(i) + " has a different camera topic");
  }
  for (size_t index = 0; index < sources.size(); ++index)
  {
    const auto& src = sources[index];
    const auto& path = src.path;
    const auto& chain = src.chain;
    auto result = quality(path, q);
    for (auto& v : result.at("warnings"))
      warnings.push_back(QFileInfo(qt(path)).fileName().toStdString() + " · " + v.get<string>());
    for (auto& v : result.at("errors"))
      errors.push_back(QFileInfo(qt(path)).fileName().toStdString() + " · " + v.get<string>());
    if (index == skip)
      continue;
    selected.push_back(path);
    bool joint = src.joint;
    messages.push_back(src.label() + (joint ? "  ·  Camera-IMU  ·  " : "  ·  Stereo only  ·  ") +
                       QFileInfo(qt(path)).fileName().toStdString());
    Pose T = Pose::Identity();
    bool anchored = false;
    for (int i = 0; i < chain.size(); ++i)
    {
      auto c = chain[cam(i)];
      int id = src.ids[i];
      require(used.insert(id).second, "Duplicate CSI topic across imports");
      auto old = cameras[cam(id)];
      string b = c["timestamp_basis"].as<string>("unknown");
      if (basis.empty())
        basis = b;
      require((b == "dma-v1-1080p30" || b == "fsync-v1-1080p30") && b == basis,
              "Incompatible timestamp basis");

      if (joint)
      {
        T = bodyFromImu * pose(c["T_cam_imu"]).inverse();
        anchored = true;
        old["timestamp_basis"] = basis;
        old["time_offset"] = c["timeshift_cam_imu"].as<double>();
      }
      else
      {
        if (!missing(old, "timestamp_basis"))
          require(old["timestamp_basis"].as<string>() == basis, "Camera-only import cannot change clock");
        else
          require(missing(old, "time_offset"),
                  "Cannot assign an unknown existing offset to a new clock. Import Camera-IMU.");
        old["timestamp_basis"] = basis;
        if (!i)
        {
          anchored = !missing(old, "T_B_C");
          if (anchored)
            T = pose(old["T_B_C"]);
        }
        else
        {
          auto relative = pose(c["T_cn_cnm1"]);
          if (anchored)
            T = T * relative.inverse();
          else
          {
            old["relative_to"] = cam(ids.at(i - 1));
            old["T_cn_cnm1"] = c["T_cn_cnm1"];
          }
        }
      }
      Camera lens(c, T, true);
      require(lens.w == 1920 && lens.h == 1080, "Expected 1920 x 1080");
      auto coeff = lens.k;
      if (lens.kind == "ds")
        coeff.resize(2);
      old["resolution"] = c["resolution"];
      old["intrinsics"] = vector<double>{lens.fx, lens.fy, lens.cx, lens.cy};
      old["distortion_model"] = lens.kind;
      old["distortion_coeffs"] = coeff;
      if (anchored)
      {
        old.remove("relative_to");
        old.remove("T_cn_cnm1");
        matrix(old, T);
      }
    }
  }
  require(!used.empty(), "No camera data");
  for (int i = 0; i < 4; i++)
  {
    auto c = cameras[cam(i)];
    incomplete[i] = !calibrated(c);
    if (!incomplete[i])
    {
      checkCamera(c, i);
      require(c["timestamp_basis"].as<string>() == basis, "Mixed rig timestamp basis");
    }
    for (string key : {"intrinsics", "distortion_coeffs", "resolution"})
      if (c[key].IsSequence())
        c[key].SetStyle(YAML::EmitterStyle::Flow);
  }
  bool draft = false;
  for (int l : {0, 2})
  {
    auto a = cameras[cam(l)], b = cameras[cam(l + 1)];
    bool pending = incomplete[l] || incomplete[l + 1];
    if (pending)
    {
      draft = true;
      messages.push_back("CSI " + std::to_string(l) + " + " + std::to_string(l + 1) +
                         " disabled until both Camera-IMU calibrations are present.");
    }
    else
    {
      double mm = (pose(a["T_B_C"]).translation() - pose(b["T_B_C"]).translation()).norm() * 1000;
      require(mm >= 5 && mm <= 2000, "Invalid stereo baseline");
    }
    for (string k : {"enabled", "use_in_estimator"})
    {
      bool active = true, explicitFlag = false;
      for (int i : {l, l + 1})
      {
        auto c = cameras[cam(i)];
        auto field = wasPending[i] ? "requested_" + k : k;
        if (missing(c, field))
          continue;
        bool v = c[field].as<bool>();
        require(!explicitFlag || active == v, "Inconsistent pair flags for " + k);
        active = v;
        explicitFlag = true;
      }
      for (auto c : {a, b})
      {
        if (pending && explicitFlag)
          c["requested_" + k] = active;
        else
          c.remove("requested_" + k);
        c[k] = !pending && active;
      }
    }
    for (auto c : {a, b})
      if (pending)
        c["calibration_pending"] = true;
      else
        c.remove("calibration_pending");
  }
  validateRig(cameras);
  if (!cameras["cam0"]["enabled"].as<bool>())
  {
    draft = true;
    messages.push_back("VIO requires an enabled CSI 0 + 1 primary pair.");
  }
  string next = (draft ? "# DRAFT - incomplete rig. Do not deploy to VIO.\n" : "") + YAML::Dump(root) + "\n";
  auto checked = document(next);
  validateRig(checked["cameras"]);
  string token = digest(file + char(0) + (exists ? "existing" : "new") + original + char(0) + next + char(0) +
                        errors.dump() + warnings.dump() + messages.dump() + selected.dump());
  J response = {{"create", !exists}, {"draft", draft}, {"messages", messages}, {"warnings", warnings},
                {"errors", errors},  {"token", token}, {"updated", used},      {"basis", basis}};
  response["sources"] = selected;
  if (preview)
  {
    response["changes"] = J::array();
    changes(document(original), checked, "", response["changes"]);
    response["original"] = original;
    response["proposed"] = next;
    return response;
  }
  require(!q.contains("reviewToken") || str(q, "reviewToken") == token,
          "Inputs or destination changed. Review the rig again.");
  require(errors.empty() || q.value("force", false), "Quality errors block applying this chain");
  require(QFileInfo::exists(qt(file)) == exists && (!exists || read(file) == original),
          "Rig changed during apply");
  if (original != next)
  {
    if (exists)
      response["backup"] = backup(file, original);
    save(file, next);
  }
  require(read(file) == next, "Could not verify the saved YAML. Check the destination and its backup.");
  response["bytes"] = next.size();
  response["changed"] = original != next;
  return response;
}
} // namespace native
