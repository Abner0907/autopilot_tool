#include "native.h"
#include <QDateTime>
#include <QFileInfo>
#include <iomanip>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sstream>
namespace markers
{
void detect(const cv::Mat&, std::vector<std::vector<cv::Point2f>>&, std::vector<int>&);
}
namespace native
{
namespace
{
cv::Mat recovery()
{
  cv::Mat g = cv::getGaussianKernel(31, 3.75), a = g * g.t(), psf = cv::Mat::zeros(128, 128, CV_64F),
          spectrum;
  for (int i = 0; i < 31; i++)
    for (int j = 0; j < 31; j++)
      psf.at<double>((113 + i) % 128, (113 + j) % 128) = a.at<double>(i, j);
  cv::dft(psf, spectrum, cv::DFT_COMPLEX_OUTPUT);
  cv::extractChannel(spectrum, a, 0);
  a = a / (a.mul(a) + .003);
  vector<cv::Mat> planes{a, cv::Mat::zeros(128, 128, CV_64F)};
  cv::merge(planes, spectrum);
  cv::idft(spectrum, a, cv::DFT_SCALE | cv::DFT_REAL_OUTPUT);
  cv::Mat out(65, 65, CV_32F);
  for (int i = 0; i < 65; i++)
    for (int j = 0; j < 65; j++)
      out.at<float>(i, j) = a.at<double>((i + 96) % 128, (j + 96) % 128);
  return out;
}
} // namespace
Detection detect(const cv::Mat& gray, const AprilGrid& grid)
{
  if (gray.empty())
    return {};
  int minTags = std::max(grid.Rows(), grid.Cols()) / 2 + 1, best = -1;
  vector<vector<cv::Point2f>> quads;
  vector<int> ids;
  auto attempt = [&](const cv::Mat& image, int stage)
  {
    vector<vector<cv::Point2f>> v;
    vector<int> tags;
    markers::detect(image, v, tags);
    int count = std::count_if(tags.begin(), tags.end(), [&](int k) { return k >= 0 && k < grid.NumTags(); });
    if (count > best && (stage != 2 || count >= minTags))
    {
      if (stage == 3)
        for (auto& quad : v)
          for (auto& p : quad)
            p = (p - cv::Point2f(.5, .5)) * .5;
      quads = std::move(v);
      ids = std::move(tags);
      best = count;
      return true;
    }
    return false;
  };
  attempt(gray, 0);
  if (best < std::max(minTags, 16))
  {
    cv::Mat soft, wide, sharp;
    cv::GaussianBlur(gray, soft, {3, 3}, 1);
    cv::GaussianBlur(gray, wide, {}, 3);
    cv::addWeighted(soft, 3, wide, -2, 0, sharp);
    attempt(sharp, 1);
    if (best < std::max(minTags, 16))
    {
      static const cv::Mat kernel = recovery();
      cv::filter2D(gray, sharp, -1, kernel);
      if (!attempt(sharp, 2))
      {
        cv::resize(gray, sharp, {}, 2, 2, cv::INTER_CUBIC);
        attempt(sharp, 3);
      }
    }
  }
  std::map<int, vector<cv::Point2f>> valid;
  for (int i = 0; i < int(ids.size()); i++)
  {
    if (ids[i] < 0 || ids[i] >= grid.NumTags() ||
        std::any_of(quads[i].begin(), quads[i].end(), [&](auto p)
                    { return p.x < 4 || p.y < 4 || p.x >= gray.cols - 4 || p.y >= gray.rows - 4; }))
      continue;
    if (!valid.emplace(ids[i], quads[i]).second)
      return {};
  }
  if (int(valid.size()) < minTags)
    return {};
  Detection d;
  for (auto& entry : valid)
  {
    auto& v = entry.second;
    double shortest = 1e8;
    for (int k = 0; k < 4; k++)
      shortest = std::min(shortest, cv::norm(v[k] - v[(k + 1) % 4]));
    int r = std::clamp(cvRound(shortest * std::min(.19, grid.tag_spacing() * .66)), 3, 12),
        small = std::max(2, r - 2);
    auto a = v;
    cv::TermCriteria stop(3, 40, .01);
    cv::cornerSubPix(gray, a, {r, r}, {-1, -1}, stop);
    auto b = a;
    cv::cornerSubPix(gray, b, {small, small}, {-1, -1}, stop);
    int cols = grid.Cols(), base = (entry.first / (cols / 2)) * cols * 2 + (entry.first % (cols / 2)) * 2;
    int index[] = {base + 1, base, base + cols, base + cols + 1};
    bool used = false;
    for (int k : {1, 0, 3, 2})
    {
      auto x = a[k] - b[k], y = a[k] - v[k];
      if (x.dot(x) > 1.5 || y.dot(y) > r * r * 4. / 9 || a[k].x < r || a[k].y < r ||
          a[k].x >= gray.cols - r || a[k].y >= gray.rows - r)
        continue;
      d.ids.push_back(index[k]);
      d.points.push_back(a[k]);
      used = true;
    }
    d.tags += used;
  }
  return d.tags >= minTags ? d : Detection{};
}
J preview(const J& q, const Recording& r)
{
  auto grid = AprilGrid::FromYaml(q.at("target"));
  auto a = r.nearest(0, r.start + ns(q.at("seconds")), 100000000);
  require(a, "No frame within 100 ms");
  J frames = J::array();
  for (int c = 0; c < int(r.ids.size()); c++)
  {
    auto i = r.nearest(c, a->stamp, ns(q.value("tolerance", 10.) * .001));
    J points = J::array();
    string file;
    if (i)
    {
      auto gray = r.gray(*i);
      if (!gray.empty())
      {
        file = str(q, "temp") + "/camera-" + std::to_string(c) + ".png";
        require(cv::imwrite(file, gray), "Preview write failed");
        for (auto p : detect(gray, grid).points)
          points.push_back({p.x, p.y});
      }
    }
    frames.push_back({{"slot", r.ids[c]}, {"points", points}, {"file", file}});
  }
  return {{"frames", frames}, {"seconds", (a->stamp - r.start) * 1e-9}, {"duration", r.duration()}};
}
string detections(const J& q, const Recording& r, bool joint, const J& timing)
{
  string stage = joint ? "imucam" : "cam", key = joint ? "joint" : "stereo",
         out = str(q, "prefix") + "-detections-" + stage + ".csv";
  auto grid = AprilGrid::FromYaml(q.at("target"));
  double hz = q.value(key + "Hz", joint ? 0. : 4.);
  // User tolerance groups frames in ordinary captures. The independent raw
  // FSYNC audit and unverified DMA recovery retain their stricter 4 ms bound.
  const Ns matching = r.restricted ? r.tolerance : Ns(q.value("tolerance", 10.) * 1e6);
  auto range = q.value(key, J::array());
  Ns lo = r.start, hi = r.end, period = hz > 0 ? Ns(1e9 / hz) : 0, last = -1;
  if (!range.empty())
  {
    lo += ns(range[0]);
    hi = r.start + ns(range[1]);
  }
  const string clock = r.restricted && joint ? "dma-v1-1080p30/imu-window" : r.clock;
  auto signature = [&]()
  {
    QFileInfo f(qt(r.path));
    return J{{"detector", "athena-1/" CV_VERSION},
             {"mcap", f.canonicalFilePath().toStdString()},
             {"size", f.size()},
             {"mtime", f.lastModified().toMSecsSinceEpoch()},
             {"target", read(str(q, "target"))},
             {"frequency", hz},
             {"window", range},
             {"cameras", r.ids},
             {"clock", clock},
             {"tolerance_ns", matching}};
  };
  auto sig = signature();
  if (!r.restricted && q.value("reuse", true) && std::filesystem::exists(out + ".json") &&
      std::filesystem::exists(out))
  {
    auto meta = J::parse(read(out + ".json"), nullptr, false);
    if (meta.is_object() && meta["inputs"] == sig && meta["hash"] == digest(read(out)))
    {
      std::cerr << "Reusing verified " << out << std::endl;
      return out;
    }
  }
  struct Work
  {
    int c;
    Ns stamp;
    const Image* image;
    Detection d;
    cv::Size size;
  };
  vector<Work> work;
  auto count = r.frames.size();
  vector<Ns> used(count, -1);
  int total = 0;
  for (auto& a : r.frames.front())
  {
    if (a.stamp < lo || a.stamp > hi || (last >= 0 && a.stamp - last < period))
      continue;
    vector<const Image*> matched(count, nullptr);
    matched[0] = &a;
    if (r.restricted)
    {
      require(count >= 2, "DMA recovery requires at least two cameras");
      bool all_ok = true;
      Ns lo_s = a.stamp, hi_s = a.stamp;
      for (size_t c = 1; c < count; ++c)
      {
        auto& v = r.frames[c];
        auto it = std::lower_bound(v.begin(), v.end(), a.edge, [](auto& i, Ns t) { return i.edge < t; });
        if (it == v.end() || it->edge != a.edge)
        {
          all_ok = false;
          break;
        }
        require(it->seq == a.seq, "Conflicting FSYNC sequence");
        lo_s = std::min(lo_s, it->stamp);
        hi_s = std::max(hi_s, it->stamp);
        matched[c] = &*it;
      }
      if (!all_ok || hi_s - lo_s > r.tolerance)
        continue;
    }
    total++;
    last = a.stamp;
    for (int c = 0; c < int(count); c++)
    {
      auto image = (c == 0 || r.restricted) ? matched[c] : r.nearest(c, last, matching);
      if (!image || used[c] == image->stamp)
        continue;
      used[c] = image->stamp;
      work.push_back({c, last, image, {}, {}});
    }
  }
  if (r.restricted && joint && !period)
    require(total == timing.at("bounds").at(3), "Unverified pairs");
  vector<std::set<Ns>> views(count);
  vector<cv::Size> sizes(count);
  std::ostringstream rows;
  rows << std::fixed << std::setprecision(4);
  if (!work.empty())
    std::cerr << "AprilGrid 0/" << work.size() << std::endl;
  for (int base = 0; base < int(work.size()); base += 128)
  {
    int end = std::min(base + 128, int(work.size()));
    std::exception_ptr problem;
#pragma omp parallel for schedule(dynamic)
    for (int i = base; i < end; i++)
    {
      try
      {
        auto& w = work[i];
        auto image = r.gray(*w.image);
        w.size = image.size();
        w.d = detect(image, grid);
      }
      catch (...)
      {
#pragma omp critical
        problem = std::current_exception();
      }
    }
    if (problem)
      std::rethrow_exception(problem);
    for (int i = base; i < end; ++i)
    {
      auto& w = work[i];
      if (r.restricted)
        require(w.size == cv::Size(1920, 1080), "Invalid recovery frame");
      if (w.size.area())
      {
        require(!sizes[w.c].area() || sizes[w.c] == w.size, "Camera resolution changed during capture");
        sizes[w.c] = w.size;
      }
      if (w.d.tags)
        views[w.c].insert(w.stamp);
      for (int k = 0; k < int(w.d.ids.size()); k++)
        rows << w.c << ',' << w.stamp << ',' << w.d.ids[k] << ',' << double(w.d.points[k].x) << ','
             << double(w.d.points[k].y) << ',' << w.image->stamp << '\n';
      w.d = {};
    }
    std::cerr << "AprilGrid " << end << "/" << work.size() << std::endl;
  }
  std::ostringstream csv;
  if (joint && r.restricted)
  {
    auto w = timing.at("bounds");
    csv << "#imu_window," << w[0] << "," << w[1] << "," << w[2] << "\n";
  }
  for (int c = 0; c < int(count); c++)
  {
    std::cerr << topic(r.ids[c]) << ": " << views[c].size() << " target views / " << total << std::endl;
    require(views[c].size() >= unsigned(joint ? 20 : 3), "Too few target views on " + topic(r.ids[c]));
    if (!joint)
      require(std::count_if(views[c].begin(), views[c].end(), [&](Ns t) { return views[0].count(t); }) >= 3,
              "Too few shared target views");
    csv << "#camera," << c << "," << topic(r.ids[c]) << "," << sizes[c].width << "," << sizes[c].height << ","
        << clock << "," << r.start << "\n";
  }
  csv << "camera,stamp_ns,point,u,v,capture_ns\n" << rows.str();
  require(signature() == sig, "Recording or target changed during detection");
  auto data = csv.str();
  save(out, data);
  save(out + ".json", J{{"inputs", sig}, {"hash", digest(data)}}.dump());
  return out;
}
} // namespace native
