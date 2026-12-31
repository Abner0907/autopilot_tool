#include "geometry.h"
#include <Eigen/Eigenvalues>
namespace native
{
using Matrix = Eigen::MatrixXd;
static J observability(YAML::Node fit)
{
  auto labels = fit["labels"].as<vector<string>>();
  int n = labels.size();
  auto rows = fit["covariance"];
  Matrix c(n, n);
  require(n && rows.size() == n && std::set<string>(labels.begin(), labels.end()).size() == n,
          "Invalid marginal");
  for (int i = 0; i < n; i++)
  {
    require(rows[i].size() == n, "Invalid marginal dimensions");
    for (int j = 0; j < n; j++)
      c(i, j) = rows[i][j].as<double>();
  }
  require(c.allFinite() && c.diagonal().minCoeff() > 0, "Invalid marginal variance");
  auto sd = c.diagonal().cwiseSqrt().eval();
  c.array() /= (sd * sd.transpose()).array();
  require(c.isApprox(c.transpose(), 1e-6), "Asymmetric covariance");
  c = ((c + c.transpose()) * .5).eval();
  Eigen::LLT<Matrix> ll(c);
  require(ll.info() == Eigen::Success, "Invalid marginal covariance");
  Matrix h = ll.solve(Matrix::Identity(n, n));
  auto d = h.diagonal().cwiseSqrt().eval();
  h.array() /= (d * d.transpose()).array();
  Eigen::SelfAdjointEigenSolver<Matrix> es(h);
  require(es.info() == Eigen::Success && es.eigenvalues()[0] > 0, "Singular normalized information");
  auto& e = es.eigenvalues();
  J corr = J::array(), weak = J::object();
  int x = 0, y = n > 1 ? 1 : 0;
  vector<int> order(n);
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&](int i, int j)
            { return std::abs(es.eigenvectors()(i, 0)) > std::abs(es.eigenvectors()(j, 0)); });
  for (int i = 0; i < n; i++)
  {
    if (i < 3)
      weak[labels[order[i]]] = es.eigenvectors()(order[i], 0);
    corr.push_back(vector<double>(c.col(i).data(), c.col(i).data() + n));
    for (int j = i + 1; j < n; j++)
      if (std::abs(c(i, j)) > std::abs(c(x, y)))
      {
        x = i;
        y = j;
      }
  }
  return {{"labels", labels},
          {"sigma", vector<double>(sd.data(), sd.data() + n)},
          {"correlation", corr},
          {"condition", e[n - 1] / e[0]},
          {"eigenvalues", vector<double>(e.data(), e.data() + n)},
          {"weak", weak},
          {"strongest", {labels[x], labels[y], c(x, y)}}};
}
static J repeatability(YAML::Node fits)
{
  auto a = fits["early"], b = fits["late"];
  J o = {{"midpoint_ns", fits["midpoint_ns"].as<Ns>()},
         {"views", {a["views"].as<vector<int>>(vector<int>{}), b["views"].as<vector<int>>(vector<int>{})}}};
  try
  {
    auto labels = fits["full"]["labels"].as<vector<string>>();
    for (auto f : {a, b})
      require(f["converged"].as<bool>(false) && f["labels"].as<vector<string>>() == labels,
              f["error"].as<string>("Split fit failed"));
    auto x = observability(a)["sigma"], y = observability(b)["sigma"];
    J delta, poses = J::object();
    for (auto p : a["poses"])
    {
      auto name = p.first.as<string>();
      auto get = [&](YAML::Node fit)
      {
        auto v = fit["poses"][name].as<vector<double>>();
        require(v.size() == 12, "Invalid pose");
        return Eigen::Map<Eigen::Matrix<double, 3, 4, Eigen::RowMajor>>(v.data()).eval();
      };
      auto A = get(a), B = get(b);
      Eigen::AngleAxisd rel(A.leftCols<3>().transpose() * B.leftCols<3>());
      V dt = B.col(3) - A.col(3), dr = rel.axis() * rel.angle();
      poses[name] = {{"rotation_deg", rel.angle() * deg}, {"translation_mm", 1000 * dt.norm()}};
      for (int i = 0; i < 3; i++)
      {
        delta[name + ".r" + "xyz"[i]] = dr[i];
        delta[name + ".t" + "xyz"[i]] = dt[i];
      }
    }
    for (auto p : a["values"])
    {
      auto name = p.first.as<string>();
      delta[name] = b["values"][name].as<double>() - p.second.as<double>();
    }
    o["delta"] = delta;
    o["poses"] = poses;
    for (int i = 0; i < labels.size(); i++)
      o["z"][labels[i]] = std::abs(delta.at(labels[i]).get<double>()) /
                          std::hypot(x.at(i).get<double>(), y.at(i).get<double>());
  }
  catch (std::exception& e)
  {
    o["issue"] = e.what();
  }
  return o;
}
struct Support
{
  std::array<int, 12> hits{};
  std::array<std::set<Ns>, 12> views;
  std::set<Ns> times;
  void add(int cell, Ns t)
  {
    hits.at(cell)++;
    views.at(cell).insert(t);
    times.insert(t);
  }
  J json() const
  {
    int min = std::max(3, int(ceil(.01 * times.size()))), good = 0;
    vector<bool> mask;
    vector<int> counts;
    for (int i = 0; i < 12; ++i)
    {
      counts.push_back(views[i].size());
      mask.push_back(counts.back() >= min && hits[i] >= 12);
      good += mask.back();
    }
    return {{"hits", hits},
            {"views", counts},
            {"minimum", min},
            {"supported", mask},
            {"grid_coverage", good / 12.}};
  }
};
static J overlap(const Camera& a, const Camera& b, const Support& s)
{
  J out = s.json();
  std::array<double, 12> area{};
  double sum = 0, total = 0;
  for (int y = 0; y < 48; y++)
    for (int x = 0; x < 64; x++)
    {
      double u = (x + .5) * a.w / 64 - .5, v = (y + .5) * a.h / 48 - .5;
      double rd = hypot((u - a.cx) / a.fx, (v - a.cy) / a.fy);
      if (a.limit && rd >= a.radius(a.limit))
        continue;
      if (a.kind == "ds")
      {
        double k = a.k[1], rr = rd * rd;
        if ((2 * k - 1) * rr > 1)
          continue;
        double z = (1 - k * k * rr) / (k * sqrt(1 - (2 * k - 1) * rr) + 1 - k);
        if (z * z + (1 - a.k[0] * a.k[0]) * rr < 0)
          continue;
      }
      V ray = a.T.linear() * a.ray(u, v);
      if (a.sees(ray) && b.sees((ray + a.T.translation() - b.T.translation()).normalized()))
      {
        int cell = x / 16 + y / 16 * 4;
        area[cell] += 1. / 256;
        total++;
        if (out["supported"][cell].get<bool>())
          sum++;
      }
    }
  out.update({{"area", area},
              {"fraction", total / 3072},
              {"range_m", 1.},
              {"supported_overlap", total ? J(sum / total) : J(nullptr)}});
  return out;
}
J audit(const string& prefix, bool joint)
{
  Paths p(prefix + (joint ? "-camchain-imucam.yaml" : "-camchain.yaml"));
  auto root = YAML::Load(read(p.chain)), fits = YAML::Load(read(prefix + "-fits-" + p.stage + ".yaml"));
  auto timing = J::parse(read(prefix + "-timing-" + p.stage + ".json"));
  timing["shifts"] = J::object();
  timing["motion_corr"] = J::object();
  std::istringstream results(read(p.results));
  string line;
  while (getline(results, line))
  {
    int i;
    double c;
    if (sscanf(line.c_str(), " time-shift correlation (cam%d): %lf", &i, &c) == 2)
      timing["motion_corr"][cam(i)] = c;
  }
  Pose T = Pose::Identity();
  vector<Camera> cameras;
  for (int i = 0; i < root.size(); ++i)
  {
    auto c = root[cam(i)];
    if (i)
      T = T * pose(c["T_cn_cnm1"]).inverse();
    cameras.emplace_back(c, T, true);
    if (c["timeshift_cam_imu"])
      timing["shifts"][c["rostopic"].as<string>()] = c["timeshift_cam_imu"].as<double>();
  }
  int n = cameras.size();
  vector<Support> full(n);
  vector<int> border(n);
  using Key = std::pair<Ns, int>;
  vector<std::map<Key, int>> index(n);
  std::ifstream rows(prefix + "-corners-" + p.stage + ".csv");
  getline(rows, line);
  while (getline(rows, line))
  {
    int i, id, bad = 0;
    long long t;
    double u, v;
    int num = joint ? sscanf(line.c_str(), "%d,%*[^,],%*[^,],%*[^,],%lld,%d,%lf,%lf", &i, &t, &id, &u, &v)
                    : sscanf(line.c_str(), "%d,%lld,%d,%lf,%lf,%*[^,],%*[^,],%d", &i, &t, &id, &u, &v, &bad);
    require(num == (joint ? 5 : 6) && i >= 0 && i < n, "Malformed corner table");
    if (bad)
      continue;
    u /= cameras[i].w;
    v /= cameras[i].h;
    require(u >= 0 && u < 1 && v >= 0 && v < 1, "Invalid corner");
    int cell = int(u * 4) + 4 * int(v * 3);
    full[i].add(cell, t);
    border[i] += u < .15 || v < .15 || u > .85 || v > .85;
    index[i].emplace(Key(t, id), cell);
  }
  J coverage = J::array(), pairs = J::array();
  for (int i = 0; i < n; i++)
  {
    auto stats = full[i].json();
    int count = std::accumulate(full[i].hits.begin(), full[i].hits.end(), 0);
    require(count, "No corners");
    stats.update({{"topic", root[cam(i)]["rostopic"].as<string>()},
                  {"corners", count},
                  {"border_frac", double(border[i]) / count},
                  {"edge_note", cameras[i].notes()}});
    coverage.push_back(stats);
  }
  for (int u = 0; u < n; ++u)
    for (int v = u + 1; v < n; ++v)
    {
      Support a, b;
      int points = 0;
      for (auto& [key, cell] : index[u])
      {
        auto it = index[v].find(key);
        if (it == index[v].end())
          continue;
        a.add(cell, key.first);
        b.add(it->second, key.first);
        points++;
      }
      auto& A = cameras[u];
      auto& B = cameras[v];
      const double deg_uv = angle(A, B);
      if (n > 2 && deg_uv >= 105.0)
        continue;
      pairs.push_back({{"indices", {u, v}},
                       {"points", points},
                       {"views", a.times.size()},
                       {"baseline_mm", 1000 * (A.T.translation() - B.T.translation()).norm()},
                       {"axes_deg", deg_uv},
                       {"sides", {overlap(A, B, a), overlap(B, A, b)}}});
    }
  J o = {{"version", 1},
         {"stage", p.stage},
         {"digest", p.hash()},
         {"coverage", coverage},
         {"pairs", pairs},
         {"observability", observability(fits["full"])},
         {"split", repeatability(fits)},
         {"timing", timing}};
  save(p.file, o.dump(2));
  return o;
}
} // namespace native
