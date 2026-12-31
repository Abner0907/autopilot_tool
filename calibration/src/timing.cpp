#include "native.h"
namespace native
{
void Recording::align()
{
  std::map<Ns, Ns> sync;
  std::multimap<int, Ns> pulses;
  Ns last = 0, seq = -1;
  for (auto& s : samples)
  {
    auto t = s.m.stamp;
    bool jump = last && s.seq != uint32_t(seq + 1);
    if (jump)
      seqGaps.push_back(t);
    if (last && (jump || t - last < 1000000 || t - last > 3000000))
      gaps.push_back({last, t, "IMU gap or skipped sequence"});
    last = t;
    seq = s.seq;
    if (s.fsync >= 0 && !sync.emplace(s.fsync, t).second)
    {
      issue = "Repeated IMU FSYNC";
      return;
    }
    if (s.paired)
      pulses.emplace(s.pulse, t);
  }
  const size_t nc = frames.size();
  std::map<Ns, vector<const Image*>> edges;
  for (size_t c = 0; c < nc; ++c)
    for (auto& i : frames[c])
    {
      auto& slot = edges[i.edge];
      if (slot.empty())
        slot.assign(nc, nullptr);
      slot[c] = &i;
    }
  Ns prev = -1;
  for (auto& [e, lr] : edges)
  {
    const Image* first = nullptr;
    Ns min_s = INT64_MAX, max_s = 0;
    bool complete = (lr.size() == nc);
    for (size_t c = 0; c < nc && complete; ++c)
    {
      if (!lr[c])
      {
        complete = false;
        break;
      }
      if (!first)
        first = lr[c];
      else if (lr[c]->seq != first->seq)
        complete = false;
      min_s = std::min(min_s, lr[c]->stamp);
      max_s = std::max(max_s, lr[c]->stamp);
    }
    if (!first)
      for (auto* p : lr)
        if (p)
        {
          first = p;
          max_s = std::max(max_s, p->stamp);
        }
    auto id = first->seq;
    Ns t = sync.count(id) ? sync[id] : 0;
    if (trigger)
    {
      t = 0;
      auto range = pulses.equal_range(id & 65535);
      for (auto it = range.first; it != range.second; it++)
        if (it->second >= e && it->second - e <= 2500000)
        {
          t = it->second;
          break;
        }
    }
    if (!complete || max_s - min_s > tolerance || t < e || t - e > 2500000)
    {
      gaps.push_back({e, max_s, "Unmatched FSYNC " + std::to_string(id)});
      continue;
    }
    auto a = lr[0];
    if (prev >= 0 &&
        (id != uint32_t(prev + 1) || e - pairs.back().edge <= 16666667 || e - pairs.back().edge >= 50000000))
      gaps.push_back({pairs.back().a, a->stamp, "Skipped camera bundle"});
    pairs.push_back({a->stamp, max_s, e, t});
    prev = id;
  }
  if (samples.empty() || pairs.empty())
    issue = "No shared IMU and camera edges";
}
J Recording::bounds(double from, double to, int minimum) const
{
  require(issue.empty(), issue);
  Ns lo = start + ns(from), hi = start + ns(to);
  auto l = std::lower_bound(pairs.begin(), pairs.end(), lo, [](auto& p, Ns t) { return p.a < t; });
  auto h = std::upper_bound(l, pairs.end(), hi, [](Ns t, auto& p) { return t < p.a; });
  require(h - l >= 3 && l->a - lo <= 50000000 && hi - (h - 1)->a <= 50000000, "Incomplete stereo coverage");
  lo = std::min(lo, l->edge);
  hi = std::max(hi, (h - 1)->b);
  for (auto& g : gaps)
    if (g.start <= hi && g.end >= lo)
      throw std::runtime_error(g.why + " at " + std::to_string((g.start - start) * 1e-9) + " s");
  auto a = std::upper_bound(samples.begin(), samples.end(), lo, [](Ns t, auto& s) { return t < s.m.stamp; });
  auto b = std::lower_bound(samples.begin(), samples.end(), hi, [](auto& s, Ns t) { return s.m.stamp < t; });
  require(a != samples.begin() && b != samples.end(), "IMU does not cover the requested Camera-IMU window");
  --a;
  require(b - a + 1 >= minimum, "Too few IMU samples");
  return J::array({a->m.stamp, b->m.stamp, b - a + 1, h - l});
}
static J distribution(vector<double> v)
{
  if (v.empty())
    return nullptr;
  double med = quantile(v, .5);
  J result = {{"median", med}, {"p95", quantile(v, .95)}, {"min", quantile(v, 0)}, {"max", quantile(v, 1)}};
  for (auto& x : v)
    x = std::abs(x - med);
  result["jitter_p95"] = quantile(v, .95);
  return result;
}
J Recording::timing(J range, bool joint) const
{
  require(range.empty() ||
              (range.size() == 2 && range[0] >= 0 && range[1] > range[0] && range[0] < duration()),
          "Invalid time window");
  if (range.empty() && restricted && joint)
    throw std::runtime_error("Select a continuous verified interval");
  J out = {{"origin_ns", start},
           {"duration", duration()},
           {"clock", clock.substr(0, clock.find('/'))},
           {"window", range.empty() ? J::array({0, duration()}) : range},
           {"issues", J::array()}};
  auto& issues = out["issues"];
  if ((!dma && !trigger) || ids.size() < 2 || imuTopic != "/imu/data")
  {
    out["unsupported"] = "Raw sync checks require multi-camera capture with /imu/data";
    require(!restricted || !joint, "Cannot verify raw timing");
    return out;
  }
  if (!issue.empty())
  {
    issues.push_back(issue);
    return out;
  }
  auto stats = [&](Ns a, Ns b)
  {
    vector<double> dt;
    Ns last = 0;
    int bad = 0, count = 0, jumps = 0;
    for (auto& s : samples)
    {
      auto t = s.m.stamp;
      if (t < a || t > b)
        continue;
      if (last)
      {
        dt.push_back((t - last) * 1e-6);
        bad += dt.back() < 1 || dt.back() > 3;
      }
      last = t;
      ++count;
    }
    for (auto t : seqGaps)
      jumps += a <= t && t <= b;
    return J{{"samples", count}, {"dt_ms", distribution(dt)}, {"bad_dt", bad}, {"sequence_breaks", jumps}};
  };
  auto& full = out["full"];
  full = stats(0, INT64_MAX);
  full["pairs"] = pairs.size();
  full["breaks"] = J::array();
  int early = 0;
  for (auto& g : gaps)
  {
    early += g.start < start;
    full["breaks"].push_back({(g.start - start) * 1e-9, (g.end - start) * 1e-9, g.why});
  }
  full["before_start"] = early;
  full["after_imu_ms"] =
      std::max<Ns>(0, std::max(pairs.back().a, pairs.back().b) - samples.back().m.stamp) * 1e-6;
  Ns lo = start + ns(out["window"][0]), hi = start + ns(out["window"][1]), begin = lo, finish = hi;
  if (!range.empty())
  {
    try
    {
      auto w = bounds(range[0], range[1]);
      out["bounds"] = w;
      begin = w[0];
      finish = w[1];
    }
    catch (std::exception& e)
    {
      issues.push_back(e.what());
    }
  }
  else
  {
    if (pairs.size() < 3 || pairs.front().a - lo > 100000000 || hi - pairs.back().a > 50000000)
      issues.push_back("Incomplete stereo coverage");
    for (auto& g : gaps)
      if (g.start >= samples.front().m.stamp || g.why.find("Unmatched FSYNC") != 0)
        issues.push_back(g.why);
  }
  auto selected = stats(begin, finish);
  vector<double> skew, fs, dt;
  Ns prev = 0;
  for (auto& p : pairs)
    if (lo <= p.a && p.a <= hi)
    {
      skew.push_back(std::abs(p.a - p.b) * 1e-6);
      fs.push_back((p.imu - p.edge) * 1e-6);
      if (prev)
        dt.push_back((p.edge - prev) * 1e-6);
      prev = p.edge;
    }
  selected.update({{"pairs", skew.size()},
                   {"skew_ms", distribution(skew)},
                   {"fsync_ms", distribution(fs)},
                   {"frame_dt_ms", distribution(dt)}});
  if (selected["bad_dt"] != 0 || selected["sequence_breaks"] != 0)
    issues.push_back("IMU discontinuity");
  out["selected"] = selected;
  return out;
}
} // namespace native
