#include "mcap_parser.h"
#include "native.h"
#include <QLockFile>
#include <QPainter>
#include <QPainterPath>
namespace native
{
string replaceFields(string, int, string, const std::map<string, string>&);
using Trace = vector<QPointF>;
static void plot(QImage& image, int row, QString title, vector<Trace> curves, bool log)
{
  QPainter p(&image);
  p.setRenderHint(QPainter::Antialiasing);
  QRectF box(135, row * 445 + 69, image.width() - 205, 312);
  QColor ink("#19364b");
  p.setPen(ink);
  QFont f("DejaVu Sans");
  f.setPixelSize(21);
  p.setFont(f);
  p.drawText(48, row * 445 + 38, title);
  double left = 1e99, right = -1e99, bottom = 1e99, top = -1e99;
  for (auto& c : curves)
    for (auto& v : c)
    {
      if (log)
        v = {log10(v.x()), log10(std::max(1e-18, v.y()))};
      left = std::min(left, v.x());
      right = std::max(right, v.x());
      bottom = std::min(bottom, v.y());
      top = std::max(top, v.y());
    }
  if (left > right)
    return;
  if (right == left)
    right++;
  if (bottom == top)
    top++;
  f.setPixelSize(16);
  p.setFont(f);
  auto fmt = [&](double x) { return QString::number(log ? pow(10., x) : x, 'g', 4); };
  for (int i = 0; i <= 6; i++)
  {
    double t = i / 6., x = box.left() + t * box.width(), y = box.bottom() - t * box.height();
    p.setPen(QColor("#d4e0e9"));
    p.drawLine(QPointF(x, box.top()), QPointF(x, box.bottom()));
    p.drawLine(QPointF(box.left(), y), QPointF(box.right(), y));
    p.setPen(ink);
    p.drawText(QRectF(3, y - 14, 122, 28), Qt::AlignRight | Qt::AlignVCenter,
               fmt(bottom + t * (top - bottom)));
    p.drawText(QRectF(x - 55, box.bottom() + 9, 110, 26), Qt::AlignCenter, fmt(left + t * (right - left)));
  }
  QColor colors[] = {QColor("#0869b7"), QColor("#008473"), QColor("#c55c29"), ink, QColor("#9b3553")};
  int i = 0;
  for (auto& c : curves)
  {
    QPainterPath path;
    for (auto& v : c)
    {
      QPointF pt(box.left() + box.width() * (v.x() - left) / (right - left),
                 box.bottom() - box.height() * (v.y() - bottom) / (top - bottom));
      if (&v == &c.front())
        path.moveTo(pt);
      else
        path.lineTo(pt);
    }
    p.setPen(QPen(colors[i % 5], i < 3 ? 1.7 : 1.3, i >= 3 ? Qt::DashLine : Qt::SolidLine));
    p.drawPath(path);
    QStringList labels = log ? QStringList{"X", "Y", "Z", "WN", "RW"} : QStringList{"Δt", "Limit"};
    p.drawText(1070 + 70 * i, row * 445 + 38, labels.value(i));
    i++;
  }
}
static double fit(const Trace& v, bool walk)
{
  int n = v.size(), min = 0;
  double low = std::max(.05, 5 * v[0].x());
  if (v.back().x() >= low)
    while (v[min].x() < low)
      min++;
  for (int i = min; i < n; i++)
    if (v[i].y() < v[min].y())
      min = i;
  double slope = walk ? .5 : -.5, t = v[min].x();
  for (int pass = 0; pass < 3; pass++)
  {
    double sum = 0;
    int count = 0;
    for (int i = 0; i < n; i++)
    {
      auto x = [&](int j) { return std::log(v[j].x()); };
      auto y = [&](int j) { return std::log(std::max(v[j].y(), 1e-18)); };
      double d = 0;
      if (i)
      {
        double h = x(i) - x(i - 1);
        d = (y(i) - y(i - 1)) / h;
      }
      if (i + 1 < n)
      {
        double h = x(i + 1) - x(i), k = i ? x(i) - x(i - 1) : 1;
        double z = (y(i + 1) - y(i)) / h;
        d = i ? (d * h + z * k) / (h + k) : z;
      }
      double u = v[i].x();
      bool use = walk ? (pass == 0   ? u >= 1.25 * t && d >= .15
                         : pass == 1 ? u >= std::max(t, std::min(v.back().x() / 10, 100.))
                                     : i >= n - 5)
                      : (pass == 0   ? u >= low && u <= std::min(t, 2.) && d <= -.25
                         : pass == 1 ? u >= low && u <= std::max(t, 1.)
                                     : i < 5);
      if (use)
      {
        sum += y(i) - slope * x(i);
        count++;
      }
    }
    if (count >= 2)
      return exp(sum / count) * (walk ? sqrt(3.) : 1.);
  }
  throw std::runtime_error("Insufficient samples for Allan fit");
}
J allan(const J& q, const Recording& r)
{
  int n = r.samples.size();
  require(n >= 7, "Too few IMU samples");
  double duration = (r.samples.back().m.stamp - r.samples.front().m.stamp) * 1e-9;
  require(duration > 0, "Nonpositive IMU time span");
  double rate = (n - 1) / duration;
  int nonMono = 0;
  double gap = 0;
  for (int i = 1; i < n; i++)
  {
    auto dt = r.samples[i].m.stamp - r.samples[i - 1].m.stamp;
    nonMono += dt <= 0;
    gap = std::max(gap, dt * 1e-6);
  }
  std::cerr << "Max gap " << gap << " ms, non-monotonic samples " << nonMono << std::endl;
  int block = std::clamp(int(std::min<double>(n, std::nearbyint(rate))), 1, n);
  vector<Eigen::Vector3d> means;
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (int i = 0; i + block <= n; i += block)
  {
    Eigen::Vector3d m = Eigen::Vector3d::Zero();
    for (int j = 0; j < block; j++)
      m += r.samples[i + j].m.gyro;
    means.push_back(m / block);
    mean += means.back();
  }
  double motion = 0;
  for (auto& m : means)
    motion = std::max(motion, (m - mean / means.size()).cwiseAbs().maxCoeff());
  std::cerr << n << " IMU samples over " << duration << " s at " << rate << " Hz, motion " << motion
            << " rad/s\n";
  if (duration < 1790)
    std::cerr << "Warning: less than 30 minutes, random walk is approximate.\n";
  if (motion > .02)
    std::cerr << "Warning: sensor moved. Allan analysis assumes a stationary recording.\n";
  std::set<int> sizes;
  for (int i = 0; i < 60; i++)
    sizes.insert(i == 59 ? (n - 1) / 3 : int(exp(log(double((n - 1) / 3)) * i / 59)));
  QImage image(1500, 890, QImage::Format_RGB32);
  image.fill(Qt::white);
  double noise[2], walk[2];
  for (int k = 0; k < 2; ++k)
  {
    vector<Trace> curves(5);
    vector<double> wn, rw;
    for (int a = 0; a < 3; a++)
    {
      vector<double> sum(n + 1);
      for (int i = 0; i < n; ++i)
        sum[i + 1] = sum[i] + (k ? r.samples[i].m.gyro : r.samples[i].m.accel)[a];
      for (int m : sizes)
      {
        double sq = 0;
        for (int i = 0; i + 2 * m <= n; ++i)
        {
          double d = sum[i + 2 * m] - 2 * sum[i + m] + sum[i];
          sq += d * d;
        }
        curves[a].push_back({m / rate, sqrt(sq / (n + 1 - 2 * m) / 2) / m});
      }
      wn.push_back(fit(curves[a], false));
      rw.push_back(fit(curves[a], true));
    }
    noise[k] = *std::max_element(wn.begin(), wn.end());
    walk[k] = quantile(rw, .5);
    std::cerr << (k ? "gyro" : "accel") << " density " << J(wn) << "  random walk " << J(rw) << std::endl;
    for (auto& v : curves[0])
    {
      curves[3].push_back({v.x(), noise[k] / sqrt(v.x())});
      curves[4].push_back({v.x(), walk[k] * sqrt(v.x() / 3)});
    }
    plot(image, k,
         QString("%1 Allan deviation    /    τ (s)     WN %2     RW %3")
             .arg(k ? "Gyro (rad/s)" : "Accel (m/s²)")
             .arg(noise[k], 0, 'g', 4)
             .arg(walk[k], 0, 'g', 4),
         curves, true);
  }
  require(image.save(qt(str(q, "plot"))), "Cannot save Allan PNG");
  bool write = q.value("write", false);
  auto yaml = str(q, "yaml");
  require(!(write || !yaml.empty()) || motion <= .05, "Sensor moved > 0.05 rad/s. IMU calibration blocked.");
  double mult = q.value("inflate", 5.), vio = q.value("vioInflate", 5.);
  require(mult > 0 && vio > 0, "Invalid noise inflation");
  auto val = [](double v) { return J(v).dump(); };
  string hz = val(std::round(rate * 10) / 10);
  if (!yaml.empty())
    save(yaml, "rostopic: " + r.imuTopic + "\nupdate_rate: " + hz + "\naccelerometer_noise_density: " +
                   val(noise[0] * mult) + "\naccelerometer_random_walk: " + val(walk[0] * mult) +
                   "\ngyroscope_noise_density: " + val(noise[1] * mult) +
                   "\ngyroscope_random_walk: " + val(walk[1] * mult) + "\n");
  if (write)
  {
    string path = str(q, "config");
    QLockFile lock(qt(path + ".lock"));
    require(lock.tryLock(), "Rig busy");
    auto result = replaceFields(read(path), 0, "imu",
                                {{"rate", hz},
                                 {"accel_noise_density", val(noise[0] * vio)},
                                 {"accel_random_walk", val(walk[0] * vio)},
                                 {"gyro_noise_density", val(noise[1] * vio)},
                                 {"gyro_random_walk", val(walk[1] * vio)}});
    YAML::Load(result);
    save(path, result);
  }
  return J::object();
}
J exports(const J& q)
{
  McapParser::Options opt;
  opt.continuityOnly = true;
  opt.continuity.imuTopic = qt(str(q, "stream", "/imu/data"));
  auto param = [&](string k)
  {
    auto s = str(q, k);
    if (s.empty())
      return 0.;
    double x = qt(s).toDouble();
    require(x > 0 && std::isfinite(x), "Invalid " + k);
    return x;
  };
  opt.continuity.imuHz = param("hz");
  opt.continuity.cameraHz = param("camera-hz");
  opt.continuity.imuGap = param("gap-ms");
  opt.continuity.cameraGap = param("camera-gap-ms");
  McapParser parser(qt(str(q, "mcap")), opt);
  auto& report = parser.continuityReport();
  require(!report.limited(), "Continuity report too large");
  for (bool imu : {true, false})
  {
    string prefix = imu ? "" : "camera-";
    auto csv = str(q, prefix + "csv"), png = str(q, prefix + "png");
    int count = 0;
    for (auto& [name, s] : report.streams())
      if (s.imu == imu)
        count++;
    if (!count)
      continue;
    require(count <= 32, "Too many timing charts");
    QImage image(1500, 445 * count, QImage::Format_RGB32);
    image.fill(Qt::white);
    int i = 0;
    string data = imu ? "" : "topic,counter,";
    data += "start_s,end_s,kinds,dt_ms,seq_before,seq_after,seq_missing,estimated_slots\n";
    for (auto& [name, s] : report.streams())
      if (s.imu == imu)
      {
        for (auto& e : s.events)
          data += continuity::csvRow(s, e).toStdString();
        QString title =
            name + QString("    /    Δt (ms) vs time (s)     %1 samples     %2 gaps     %3 sequence gaps")
                       .arg(s.samples.size())
                       .arg(s.gaps)
                       .arg(s.seqGaps);
        std::cerr << title.toStdString() << std::endl;
        if (!png.empty())
        {
          vector<Trace> v(2);
          for (auto& a : s.samples)
            if (std::isfinite(a.dt))
            {
              v[0].push_back({a.t, a.dt});
              if (std::isfinite(s.limit))
                v[1].push_back({a.t, s.limit});
            }
          plot(image, i++, title, v, false);
        }
      }
    if (!csv.empty())
      save(csv, data);
    if (!png.empty())
      require(image.save(qt(png)), "Cannot save timing PNG");
  }
  return J::object();
}
} // namespace native
