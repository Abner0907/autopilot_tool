#include "geometry.h"
#include <QFileInfo>
#include <QPageLayout>
#include <QPageSize>
#include <QPainter>
#include <QPdfWriter>
namespace native
{
static QString num(double x)
{
  return QString::number(x, 'g', 5);
}
static QColor ink("#19364b"), blue("#136eb1"), green("#008574"), amber("#ac540b");
static void label(QPainter& p, int x, int y, QString text, int size = 21, QColor color = ink)
{
  QFont font("DejaVu Sans");
  font.setPixelSize(size);
  p.setFont(font);
  p.setPen(color);
  p.drawText(x, y, text);
}
static void heat(QPainter& p, int x, int y, const J& data, bool shared)
{
  for (int i = 0; i < 12; i++)
  {
    QRect r(x + 128 * (i % 4), y + 78 * (i / 4), 125, 75);
    bool good = data.at("supported").at(i);
    double area = shared ? data["area"][i].get<double>() : 1;
    p.fillRect(r, area == 0 ? QColor("#edf2f6") : good ? QColor("#bbe8db") : QColor("#ffe7c1"));
    label(p, r.x() + 8, r.y() + 29, QString::number(data["hits"][i].get<int>()) + " pts", 18);
    label(p, r.x() + 8, r.y() + 56, QString::number(data["views"][i].get<int>()) + " views", 17,
          good ? green : amber);
  }
}
// Render directly from the solver's CSVs. Use the raw per-corner errors, including rejected
// stereo points, so the diagnostics can distinguish spatial bias from a few large residuals.
using Series = vector<QPointF>;
static void chart(QPainter& p, QRectF r, QString title, const vector<Series>& curves, bool scatter = false)
{
  double x0 = 1e99, y0 = 1e99, x1 = -1e99, y1 = -1e99;
  for (auto& c : curves)
    for (auto v : c)
    {
      x0 = std::min(x0, v.x());
      x1 = std::max(x1, v.x());
      y0 = std::min(y0, v.y());
      y1 = std::max(y1, v.y());
    }
  if (x0 > x1)
    return;
  if (x0 == x1)
    x1++;
  if (y0 == y1)
    y1++;
  label(p, r.x(), r.y() - 20, title, 20);
  for (int i = 0; i <= 4; i++)
  {
    double t = i * .25, x = r.left() + t * r.width(), y = r.bottom() - t * r.height();
    p.setPen(QColor("#dde4ec"));
    p.drawLine(QPointF(x, r.top()), QPointF(x, r.bottom()));
    p.drawLine(QPointF(r.left(), y), QPointF(r.right(), y));
    label(p, x - 15, r.bottom() + 21, num(x0 + t * (x1 - x0)), 15);
    label(p, r.left() - 90, y + 4, num(y0 + t * (y1 - y0)), 15);
  }
  QColor colors[] = {blue, amber, green};
  int i = 0;
  p.save();
  p.setRenderHint(QPainter::Antialiasing, !scatter);
  for (auto& c : curves)
  {
    QColor color = colors[i % 3];
    if (scatter)
      color.setAlpha(i ? 230 : 90);
    p.setPen(QPen(color, scatter ? (i ? 4 : 2) : 1.3));
    QPolygonF points;
    for (auto v : c)
      points.append({r.left() + r.width() * (v.x() - x0) / (x1 - x0),
                     r.bottom() - r.height() * (v.y() - y0) / (y1 - y0)});
    if (scatter)
      p.drawPoints(points);
    else
      p.drawPolyline(points);
    ++i;
  }
  p.restore();
}
using Page = std::function<void(QString, std::function<void(QPainter&)>)>;
static void figures(const Paths& paths, const Page& page)
{
  const bool joint = paths.stage == "imucam";
  auto chain = YAML::Load(read(paths.chain));
  string line;
  std::ifstream corners(paths.prefix + "-corners-" + paths.stage + ".csv");
  getline(corners, line);
  struct Errors
  {
    vector<Series> cloud{2};
    Series radius, azimuth, time;
    QImage field;
    double cx, cy;
  };
  vector<Errors> data(chain.size());
  for (int i = 0; i < chain.size(); i++)
  {
    Camera a(chain[cam(i)], Pose::Identity(), true);
    auto& d = data[i];
    d.cx = a.cx;
    d.cy = a.cy;
    require(a.w <= 16384 && a.h <= 16384, "Invalid image dimensions");
    d.field = QImage(a.w, a.h, QImage::Format_RGB32);
    d.field.fill(QColor("#e8eef4"));
  }
  while (getline(corners, line))
  {
    int i, id, bad = 0;
    double stamp, u, v, x, y;
    int n = joint
                ? sscanf(line.c_str(), "%d,%lf,%lf,%lf,%*[^,],%d,%lf,%lf", &i, &stamp, &x, &y, &id, &u, &v)
                : sscanf(line.c_str(), "%d,%lf,%d,%lf,%lf,%lf,%lf,%d", &i, &stamp, &id, &u, &v, &x, &y, &bad);
    require(n == (joint ? 7 : 8), "Invalid corner report");
    auto& d = data.at(i);
    double e = hypot(x, y);
    d.cloud.at(bad).push_back({x, y});
    if (!bad)
    {
      if (joint)
        d.time.push_back({stamp, e});
      else
      {
        d.radius.push_back({hypot(u - d.cx, v - d.cy), e});
        d.azimuth.push_back({atan2(v - d.cy, u - d.cx) * deg, e});
      }
    }
    QColor color = bad ? QColor("#d02e34") : QColor::fromHsv(210 - int(175 * std::min(e, 1.)), 220, 180);
    for (int a = int(u) - 2; a <= int(u) + 2; a++)
      for (int b = int(v) - 2; b <= int(v) + 2; b++)
        if (d.field.valid(a, b))
          d.field.setPixelColor(a, b, color);
  }
  for (int i = 0; i < data.size(); i++)
  {
    auto& d = data[i];
    page("Reprojection   /   " + qt(chain[cam(i)]["rostopic"].as<string>()),
         [&](QPainter& p)
         {
           chart(p, {130, 170, 520, 360}, "Horizontal vs vertical error (px)", d.cloud, true);
           p.drawImage(QRect(770, 170, 670, 377), d.field);
           label(p, 770, 149, "Image error   /   blue 0 to gold ≥ 1 px, rejected in red", 19);
           if (joint)
             chart(p, {130, 665, 1280, 275}, "Error (px) vs time (s)", {d.time}, true);
           else
           {
             chart(p, {130, 665, 520, 275}, "Error (px) vs radius (px)", {d.radius}, true);
             chart(p, {870, 665, 520, 275}, "Error (px) vs azimuth (degrees)", {d.azimuth}, true);
           }
         });
  }
  if (joint)
  {
    std::ifstream f(paths.prefix + "-imu-imucam.csv");
    getline(f, line);
    vector<Series> v(18), diff(6);
    while (getline(f, line))
    {
      const char* at = line.c_str();
      double row[19];
      for (auto& x : row)
      {
        char* next = nullptr;
        x = strtod(at, &next);
        require(next != at, "Invalid IMU report");
        at = *next == ',' ? next + 1 : next;
      }
      for (int i = 0; i < 18; i++)
        v[i].push_back({row[0], row[i + 1]});
      for (int i = 0; i < 6; i++)
      {
        int j = i + i / 3 * 3 + 1;
        diff[i].push_back({row[0], row[j + 3] - row[j]});
      }
    }
    for (int k : {0, 1})
      page(k ? "Accelerometer   /   m/s²" : "Gyroscope   /   rad/s",
           [&](QPainter& p)
           {
             for (int i = 0; i < 3; i++)
               chart(p, {140., 148. + i * 214, 1250, 138},
                     QString("XYZ").mid(i, 1) + "     measured (blue) and fitted (orange)",
                     {v[k * 6 + i], v[k * 6 + i + 3]});
             chart(p, {140, 790, 1250, 155},
                   "Prediction − measurement vs seconds    /    X blue, Y orange, Z green",
                   {diff[k * 3], diff[k * 3 + 1], diff[k * 3 + 2]});
           });
    page("Estimated IMU bias   /   X blue, Y orange, Z green",
         [&](QPainter& p)
         {
           chart(p, {140, 180, 1250, 310}, "Gyroscope (rad/s) vs seconds", {v[12], v[13], v[14]});
           chart(p, {140, 620, 1250, 310}, "Accelerometer (m/s²) vs seconds", {v[15], v[16], v[17]});
         });
  }
  else
  {
    for (bool rig : {true, false})
    {
      std::ifstream f(paths.prefix + (rig ? "-rig-cam.csv" : "-poses-cam0.csv"));
      getline(f, line);
      vector<V> pos;
      vector<R> rot;
      while (getline(f, line))
      {
        double x, y, z, a, b, c, w;
        require(sscanf(line.c_str(), "%*[^,],%lf,%lf,%lf,%lf,%lf,%lf,%lf", &x, &y, &z, &a, &b, &c, &w) == 7,
                "Invalid pose report");
        pos.emplace_back(x, y, z);
        rot.push_back(Eigen::Quaterniond(w, a, b, c).toRotationMatrix());
      }
      page(rig ? "Stereo geometry   /   camera 0 frame" : "Camera 0 trajectory   /   target frame",
           [&](QPainter& p)
           {
             label(p, 70, 154, "Orthographic views in metres    /    local X red, Y green, Z blue", 22);
             double span = .02;
             for (auto& v : pos)
               span = std::max(span, v.cwiseAbs().maxCoeff());
             for (int view : {0, 1})
             {
               auto project = [&](V z)
               { return QPointF(385 + view * 725 + z.x() * 274 / span, 550 - z[view + 1] * 274 / span); };
               p.setPen(QColor("#ccd9e2"));
               p.drawLine(project(V(-span, 0, 0)), project(V(span, 0, 0)));
               p.drawLine(project(V(0, -span, -span)), project(V(0, span, span)));
               label(p, 120 + view * 725, 914,
                     QString(view ? "X / Z" : "X / Y") + "      ±" + num(span) + " m");
               for (int i = 0; i < pos.size(); i++)
               {
                 auto u = project(pos[i]);
                 p.setPen(QColor("#a1b5c2"));
                 if (i)
                   p.drawLine(project(pos[i - 1]), u);
                 if (i % std::max<int>(1, pos.size() / 40) == 0)
                   for (int j = 0; j < 3; j++)
                   {
                     p.setPen(QPen(j == 0 ? QColor("#b54431") : j == 1 ? green : blue, 2));
                     p.drawLine(u, project(pos[i] + rot[i].col(j) * span * (rig ? .25 : .08)));
                   }
                 if (rig)
                   label(p, u.x(), u.y() - 13, qt(cam(i)));
               }
             }
           });
    }
  }
}
J report(const string& path, const J& q, bool pdf)
{
  Paths paths(path);
  auto audit = paths.load();
  auto timing = audit.at("timing");
  QImage img(1500, 1060, QImage::Format_RGB32);
  J pages = J::array();
  std::unique_ptr<QSaveFile> file;
  std::unique_ptr<QPdfWriter> writer;
  std::unique_ptr<QPainter> dest;
  if (pdf)
  {
    file = std::make_unique<QSaveFile>(qt(paths.prefix + "-report-" + paths.stage + ".pdf"));
    require(file->open(QIODevice::WriteOnly), "Cannot open PDF");
    writer = std::make_unique<QPdfWriter>(file.get());
    writer->setPageSize(QPageSize(QPageSize::A4));
    writer->setPageOrientation(QPageLayout::Landscape);
    dest = std::make_unique<QPainter>(writer.get());
    require(dest->isActive(), "PDF painter unavailable");
  }
  auto page = [&](QString title, auto draw)
  {
    img.fill(Qt::white);
    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(0, 0, 1500, 88, ink);
    label(p, 44, 57, title, 34, Qt::white);
    label(p, 1100, 54, "ATHENA    /    " + qt(paths.stage).toUpper(), 22, QColor("#91e0ce"));
    draw(p);
    label(p, 42, 1030,
          QFileInfo(qt(path)).fileName() + "    /    " + qt(str(timing, "clock")) + "     " +
              qt(timing["window"].dump()) + " s",
          18, blue);
    label(p, 1410, 1030, QString::number(pages.size() + 1), 18);
    p.end();
    string name = str(q, "temp") + "/page-" + std::to_string(pages.size()) + ".png";
    if (pdf)
    {
      if (!pages.empty())
        require(writer->newPage(), "Cannot add PDF page");
      dest->drawImage(QRect(0, 0, writer->width(), writer->height()), img);
    }
    else
      require(img.save(qt(name)), "Cannot render diagnostics");
    pages.push_back({{"title", title.toStdString()}, {"file", name}});
  };
  auto& coverage = audit["coverage"];
  const auto& pairs = audit["pairs"];
  const int pair_pages = pairs.empty() ? 1 : static_cast<int>(pairs.size());
  for (int pi = 0; pi < pair_pages; ++pi)
    page("Target support   /   4 × 3 grid",
         [&](QPainter& p)
         {
           J pair = pairs.empty() ? J() : pairs[pi];
           for (int col = 0; col < (pair.is_null() ? 1 : 2); col++)
           {
             int x = 80 + col * 700;
             const int cam_idx = pair.is_null() ? 0 : pair["indices"][col].get<int>();
             auto& c = coverage[cam_idx];
             label(p, x, 151, qt(str(c, "topic")) + "    /    " + num(c["corners"]) + " corners", 26, blue);
             label(p, x, 204,
                   "Full image     " + num(100 * c["grid_coverage"].get<double>()) + "% supported     " +
                       num(100 * c["border_frac"].get<double>()) + "% border");
             heat(p, x, 230, c, false);
             label(p, x, 495, qt(str(c, "edge_note")), 18, amber);
             if (!pair.is_null())
             {
               auto& s = pair["sides"][col];
               auto& v = s["supported_overlap"];
               label(p, x, 562,
                     "Shared IDs    /    supported overlap at 1 m    " +
                         (v.is_null() ? QString("n/a") : num(100 * v.get<double>()) + "%"));
               heat(p, x, 584, s, true);
             }
           }
           if (!pair.is_null())
             label(p, 80, 888,
                   "Baseline   " + num(pair["baseline_mm"]) + " mm       Optical axes   " +
                       num(pair["axes_deg"]) + "°       Common views   " + num(pair["views"]) +
                       "       Matched corners   " + num(pair["points"]));
           label(p, 80, 959,
                 "Green   ≥ 12 corners in ≥ max(3, 1% of views)     /     Amber   weak support     /     "
                 "Grey   outside modeled overlap",
                 20, green);
         });
  auto& obs = audit.at("observability");
  auto& split = audit.at("split");
  int n = obs.at("labels").size();
  page("Observability   /   parameter correlation",
       [&](QPainter& p)
       {
         int cell = std::min(74, 710 / n);
         for (int i = 0; i < n; ++i)
         {
           label(p, 60, 160 + i * cell + cell * .8, qt(obs["labels"][i]), std::min(19, cell - 1));
           for (int j = 0; j < n; j++)
           {
             double x = obs["correlation"][i][j];
             QColor c = x > 0 ? blue : amber;
             c.setAlphaF(std::min(1., std::abs(x)));
             p.fillRect(212 + j * cell, 160 + i * cell, cell - 1, cell - 1, c);
           }
         }
         auto& s = obs["strongest"];
         label(p, 960, 210, "Normalized condition", 21, blue);
         label(p, 960, 255, num(obs["condition"]), 30);
         label(p, 960, 350, "Strongest correlation", 21, blue);
         label(p, 960, 394, qt(s[0]) + "   /   " + qt(s[1]) + "   " + num(s[2]));
         label(p, 960, 475, "Weakest mode", 21, blue);
         int y = 482;
         for (auto& [name, k] : obs["weak"].items())
           label(p, 960, y += 40, qt(name) + "    " + num(k));
         label(p, 960, 730, "Blue   positive", 21, blue);
         label(p, 960, 767, "Orange   negative", 21, amber);
         label(p, 60, 956,
               "Rows and columns use the same order. Color strength indicates absolute correlation.");
       });
  for (int first = 0; first < n; first += 21)
    page("Repeatability   /   independent time halves",
         [&](QPainter& p)
         {
           int y = 150;
           label(p, 65, y, "Parameter");
           label(p, 350, y, "Fit σ");
           label(p, 690, y, "Late − early");
           label(p, 1040, y, "Combined σ units");
           for (int i = first; i < std::min(n, first + 21); i++)
           {
             y += 37;
             string k = obs["labels"][i];
             label(p, 65, y, qt(k));
             label(p, 350, y, num(obs["sigma"][i]));
             if (split.contains("z"))
             {
               double z = split["z"][k];
               label(p, 690, y, num(split["delta"][k]));
               label(p, 1040, y, num(z), 21, z > 3 ? amber : green);
               p.fillRect(1170, y - 16, int(std::min(z, 6.) * 40), 15, z > 3 ? amber : green);
             }
           }
           label(p, 65, 972,
                 qt(str(split, "issue",
                        "Translation in m    /    rotation in rad    /    time in s    /    image "
                        "coordinates in px")),
                 19, blue);
         });
  page("Sensor timing   /   selected interval",
       [&](QPainter& p)
       {
         int y = 154;
         if (timing.contains("selected"))
         {
           auto& s = timing["selected"];
           label(p, 64, y,
                 "IMU samples   " + num(s["samples"]) + "        FSYNC pairs   " + num(s["pairs"]) +
                     "        Sequence breaks   " + num(s["sequence_breaks"]) + "        Invalid Δt   " +
                     num(s["bad_dt"]));
           int x = 390;
           for (auto k : {"min", "median", "p95", "max", "jitter_p95"})
           {
             label(p, x, 240, k, 20, blue);
             x += 195;
           }
           y = 248;
           for (auto k : {"dt_ms", "frame_dt_ms", "skew_ms", "fsync_ms"})
           {
             y += 59;
             label(p, 64, y, k);
             x = 390;
             if (!s[k].is_null())
               for (auto key : {"min", "median", "p95", "max", "jitter_p95"})
               {
                 label(p, x, y, num(s[k][key]));
                 x += 195;
               }
           }
         }
         for (auto& [k, v] : timing["shifts"].items())
           label(p, 64, y += 45, qt(k) + "     camera to IMU    " + num(1000 * v.get<double>()) + " ms");
         for (auto& [k, v] : timing["motion_corr"].items())
           label(p, 64, y += 45, qt(k) + "     motion correlation    " + num(v));
         label(p, 64, y += 62, qt(str(timing, "unsupported")), 20, amber);
         for (auto& v : timing["issues"])
           if (y < 920)
             label(p, 64, y += 40, qt(v), 20, amber);
       });
  if (pdf)
  {
    figures(paths, page);
    QStringList lines;
    for (auto line : qt(read(paths.results)).split('\n'))
    {
      while (line.size() > 119)
      {
        lines << line.left(119);
        line.remove(0, 119);
      }
      lines << line;
    }
    for (int first = 0; first < lines.size(); first += 33)
      page("Calibration results   /   residuals and parameters",
           [&](QPainter& p)
           {
             for (int i = first; i < std::min<int>(first + 33, lines.size()); i++)
               label(p, 48, 132 + 26 * (i - first), lines[i], 17);
           });
    require(dest->end(), "PDF write failed");
    dest.reset();
    writer.reset();
    require(file->commit(), "PDF commit failed");
  }
  return {{"pages", pages}};
}
} // namespace native
