#include "native.h"
#include <Eigen/Eigenvalues>
#include <atomic>
namespace native
{
namespace
{
using Eigen::Vector3d;
double ratio(const Recording& r, double lo, double hi)
{
  Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
  Vector3d sum = Vector3d::Zero();
  int n = 0;
  for (auto& s : r.samples)
  {
    auto t = (s.m.stamp - r.start) * 1e-9;
    if (t < lo || t >= hi)
      continue;
    Vector3d g = s.m.gyro;
    sum += g;
    M += g * g.transpose();
    ++n;
  }
  if (n < 20)
    return -1;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(M - sum * sum.transpose() / n);
  auto e = eig.eigenvalues();
  return e[2] > 0 ? std::max(0., e[0]) / e[2] : 0;
}
double round1(double x)
{
  return std::nearbyint(10 * x) / 10;
}
} // namespace
J scan(const J& q, const Recording& r, bool stereo)
{
  int n = std::ceil(r.duration()), nc = r.ids.size();
  require(n > 0 && n <= 86400 && nc, "Invalid recording length or slots");
  auto grid = AprilGrid::FromYaml(str(q, "target"));
  int minimum = std::max(grid.Rows(), grid.Cols()) / 2 + 1;
  double end = std::floor(1000 * r.duration()) / 1000;
  vector<double> gyro(n);
  vector<int> times(n), cnt(n), seen(n);
  vector<bool> usable(n, true);
  J excluded = J::array(), tags;
  auto bin = [&](Ns t) { return std::clamp(int((t - r.start) / 1000000000), 0, n - 1); };
  for (auto& s : r.samples)
  {
    int i = bin(s.m.stamp);
    gyro[i] += s.m.gyro.squaredNorm();
    cnt[i]++;
  }
  bool verified = r.dma && nc >= 2 && r.issue.empty() && r.imuTopic == "/imu/data";
  if (!stereo && r.dma && nc >= 2)
    require(verified, r.issue.empty() ? "Select /imu/data" : r.issue);
  for (int i = 0; i < n; i++)
  {
    times[i] = i;
    gyro[i] = cnt[i] ? std::sqrt(gyro[i] / cnt[i]) : -1;
    if (verified)
      try
      {
        r.bounds(i, std::min(i + 1., end), 1);
      }
      catch (std::exception&)
      {
        usable[i] = false;
        excluded.push_back({i, std::min(i + 1., end)});
      }
  }
  vector<vector<int>> hits(nc, vector<int>(n));
  for (int c = 0; c < nc; c++)
  {
    vector<const Image*> picks(n);
    for (auto& f : r.frames[c])
      if (!picks[bin(f.stamp)])
        picks[bin(f.stamp)] = &f;
    std::atomic<bool> failed(false);
#pragma omp parallel for schedule(dynamic)
    for (int i = 0; i < n; i++)
      if (picks[i])
        try
        {
          hits[c][i] = detect(r.gray(*picks[i]), grid).tags;
        }
        catch (...)
        {
          failed = true;
        }
    require(!failed, "Failed to decode scan frames");
    tags[std::to_string(r.ids[c])] = hits[c];
    for (int i = 0; i < n; i++)
      seen[i] += hits[c][i] >= minimum;
    std::cerr << "Scanned CSI" << r.ids[c] << " (" << n << " samples)" << std::endl;
  }
  auto score = [&](int a, int b, bool joint) -> J
  {
    double m = b - a, until = std::min(end, double(b)), dur = until - a;
    int shared = n, all = 0, paired = 0, any = 0, gap = 0, longest = 0, ng = 0;
    double g = 0, total = 0;
    for (int c = 0; c < nc; ++c)
    {
      int count = 0;
      for (int i = a; i < b; i++)
      {
        total += hits[c][i];
        if (hits[c][i] >= minimum)
          count++;
      }
      if (!count)
        return nullptr;
    }
    if (nc > 1)
    {
      // Maximum-overlap spanning tree bottleneck across all camera pairs so 4-cam rigs
      // (where cam0 and cam3 have 0% overlap) are validated by connected chain overlap.
      vector<vector<int>> adj(nc, vector<int>(nc, 0));
      for (int u = 0; u < nc; ++u)
        for (int v = u + 1; v < nc; ++v)
        {
          int common = 0;
          for (int i = a; i < b; ++i)
            common += (hits[u][i] >= minimum && hits[v][i] >= minimum);
          adj[u][v] = adj[v][u] = common;
        }
      vector<bool> vis(nc, false);
      vis[0] = true;
      int tree_min = n;
      int reached = 1;
      for (int step = 1; step < nc; ++step)
      {
        int best_v = -1, best_w = -1;
        for (int u = 0; u < nc; ++u)
          if (vis[u])
            for (int v = 0; v < nc; ++v)
              if (!vis[v] && adj[u][v] > best_w)
              {
                best_w = adj[u][v];
                best_v = v;
              }
        if (best_v < 0)
          break;
        vis[best_v] = true;
        tree_min = std::min(tree_min, best_w);
        ++reached;
      }
      shared = (reached == nc) ? tree_min : 0;
      if (!joint && shared < 3)
        return nullptr;
    }
    for (int i = a; i < b; ++i)
    {
      all += seen[i] == nc;
      paired += seen[i] >= std::min(nc, 2);
      any += seen[i] > 0;
      gap = seen[i] ? 0 : gap + 1;
      longest = std::max(longest, gap);
      if (gyro[i] >= 0)
      {
        ++ng;
        g += gyro[i] * gyro[i];
      }
    }
    double x = 100 * (nc > 2 ? paired : all) / m, y = 100 * any / m, avg = total / (m * nc),
           rms = ng ? std::sqrt(g / ng) : 0;
    double f = std::min(1., dur / 30) * std::clamp(1 - (dur - 65) / 200, .75, 1.);
    double val =
        .48 * x + .14 * y + 16 * std::max(0., 1 - longest / 6.) + 12 * f +
        10 * (ng ? std::clamp(rms / .35, .2, 1.) : 1) * std::min(1., avg / std::max(12, 2 * minimum));
    string rating = x >= 75 && longest <= 2 && dur >= 20              ? "EXCELLENT"
                    : x >= 50 && y >= 85 && longest <= 2 && dur >= 15 ? "GOOD"
                    : y >= 70 && longest <= 3 && dur >= 12            ? "FAIR"
                                                                      : "POOR";
    return {
        {"start_s", a},         {"end_s", until},           {"duration_s", dur},
        {"shared", shared},     {"all_cam_pct", round1(x)}, {"any_cam_pct", round1(y)},
        {"max_gap_s", longest}, {"avg_tags", round1(avg)},  {"imu_gyro_rms", std::round(1000 * rms) / 1000},
        {"rating", rating},     {"score", round1(val)}};
  };
  auto candidates = [&](bool joint)
  {
    vector<J> wins, result;
    std::set<std::pair<int, double>> included;
    auto add = [&](J w)
    {
      if (!w.is_null() && w["duration_s"] >= 10 &&
          included.emplace(w["start_s"].get<int>(), w["end_s"].get<double>()).second)
        wins.push_back(w);
    };
    for (int k : {std::min(nc, 2), 1})
    {
      for (int i = 0; i < n;)
      {
        if ((joint && !usable[i]) || seen[i] < k)
        {
          i++;
          continue;
        }
        int a = i, b = ++i;
        while (i < n && (!joint || usable[i]) && i - b <= 2)
        {
          if (seen[i] >= k)
            b = i + 1;
          ++i;
        }
        if (b - a < 10)
          continue;
        auto w = score(a, b, joint);
        if (w.is_null())
          continue;
        add(w);
        if (b - a > 65)
        {
          J best = nullptr;
          for (int s = a; s + 45 <= b; s += 2)
          {
            auto v = score(s, s + 45, joint);
            if (!v.is_null() && (best.is_null() || v["score"] > best["score"]))
              best = v;
          }
          add(best);
        }
      }
    }
    std::stable_sort(wins.begin(), wins.end(),
                     [](const J& a, const J& b) { return a["score"] > b["score"]; });
    if (wins.size() > 8)
      wins.resize(8);
    for (auto& w : wins)
    {
      double a = w["start_s"], b = w["end_s"], mid = (a + b) / 2;
      if (joint && verified)
        try
        {
          r.bounds(a, b);
        }
        catch (...)
        {
          continue;
        }
      double z = std::min(ratio(r, a, mid), ratio(r, mid, b));
      if (z >= 0)
        w["axis_ratio"] = z;
      result.push_back(w);
    }
    auto rank = [](const J& w)
    { return w["score"].get<double>() - 10 * std::max(0., 1 - w.value("axis_ratio", .02) / .02); };
    std::stable_sort(result.begin(), result.end(), [&](auto& a, auto& b) { return rank(a) > rank(b); });
    return result;
  };
  auto windows = candidates(!stereo);
  string issue = r.issue;
  if (windows.empty() && issue.empty())
    issue = "No continuous 10 s window with sufficient target overlap";
  return {{"times", times},
          {"tags", tags},
          {"gyro", gyro},
          {"minimum", minimum},
          {"excluded", excluded},
          {"restricted", r.restricted},
          {"issue", issue},
          {"windows", windows},
          {"joint", stereo && verified ? J(candidates(true)) : J::array()}};
}
} // namespace native
