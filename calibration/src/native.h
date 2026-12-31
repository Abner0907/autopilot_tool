#pragma once
#include <QCache>
#include <QCryptographicHash>
#include <QFile>
#include <QSaveFile>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <nlohmann/json.hpp>
#include <numeric>
#include <opencv2/core.hpp>
#include <set>
#include <vio/calibration/bag_source.hpp>
#include <vio/calibration/calib_io.hpp>
#include <yaml-cpp/yaml.h>
namespace native
{
using J = nlohmann::json;
using namespace vio::calib;
using std::string;
using std::vector;
using Ns = int64_t;
inline void require(bool ok, const string& why)
{
  if (!ok)
    throw std::runtime_error(why);
}
inline string str(const J& q, const string& k, string fallback = "")
{
  return q.value(k, fallback);
}
inline QString qt(const string& s)
{
  return QString::fromStdString(s);
}
inline string read(const string& path)
{
  QFile f(qt(path));
  require(f.open(QIODevice::ReadOnly), "Cannot read " + path);
  return f.readAll().toStdString();
}
inline void save(const string& path, const string& data)
{
  QSaveFile f(qt(path));
  require(f.open(QIODevice::WriteOnly) && f.write(data.data(), data.size()) == qint64(data.size()) &&
              f.commit(),
          "Cannot save " + path);
}
inline string digest(const string& s)
{
  return QCryptographicHash::hash(QByteArray::fromRawData(s.data(), int(s.size())),
                                  QCryptographicHash::Sha256)
      .toHex()
      .toStdString();
}
inline string topic(int id)
{
  return "/cam" + std::to_string(id) + "/image";
}
inline Ns ns(double t)
{
  return std::llround(1e9 * t);
}
inline double quantile(vector<double> v, double p)
{
  require(!v.empty(), "Empty sample");
  std::sort(v.begin(), v.end());
  double u = (v.size() - 1) * p;
  int a = int(u);
  return v[a] + (u - a) * (v[std::ceil(u)] - v[a]);
}
struct Image
{
  Ns stamp, edge = 0, seq = -1;
  qint64 offset = 0;
  int size = 0;
  // For compressed frames offset is relative to the decoded chunk.
  qint64 chunkOffset = 0;
  int chunkBytes = 0;
};
struct Sample
{
  ImuMeasurement m;
  Ns seq, fsync;
  bool paired;
  int pulse;
};
struct Pair
{
  Ns a, b, edge, imu;
};
struct Gap
{
  Ns start, end;
  string why;
};
struct Recording
{
  string path, clock, imuTopic, issue;
  Ns start = INT64_MAX, end = 0, tolerance = 0;
  vector<int> ids;
  vector<vector<Image>> frames;
  std::map<string, int> topics;
  vector<Sample> samples;
  vector<Pair> pairs;
  vector<Gap> gaps;
  vector<Ns> seqGaps;
  bool dma = false, trigger = false, restricted = false;
  Recording(const J& q, bool metadata = false);
  double duration() const
  {
    return (end - start) * 1e-9;
  }
  void align();
  J bounds(double from, double to, int minimum = 200) const;
  J timing(J range, bool joint) const;
  cv::Mat gray(const Image&) const;
  const Image* nearest(int c, Ns stamp, Ns limit) const;

private:
  mutable std::mutex chunkMutex;
  mutable QCache<qint64, QByteArray> chunks{64 * 1024 * 1024};
};
struct Detection
{
  vector<int> ids;
  vector<cv::Point2f> points;
  int tags = 0;
};
Detection detect(const cv::Mat& gray, const AprilGrid& grid);
J preview(const J& q, const Recording& r);
string detections(const J& q, const Recording& r, bool joint, const J& timing);
J scan(const J& q, const Recording& r, bool stereo);
J solve(J q, const Recording& r, bool joint);
J audit(const string& prefix, bool joint);
J quality(const string& path, const J& q);
J report(const string& path, const J& q, bool pdf);
J config(const J& q);
J allan(const J& q, const Recording& r);
J rig(const J& q);
J dispatch(const J& q);
} // namespace native
