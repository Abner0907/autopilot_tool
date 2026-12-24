#include "views.h"
#include <QtWidgets>
#include <cmath>
namespace calibration
{
namespace
{
QString fmt(double x)
{
  return QString::number(x, 'f', 2);
}
QColor tint(int i)
{
  static const QColor palette[] = {"#18b6b0", "#66a8ff", "#ffa648", "#df88ee", "#8ad25f", "#f57380"};
  return palette[qAbs(i) % 6];
}
QDialog* popup(QWidget* parent, QString title)
{
  auto* dialog = new QDialog(parent);
  dialog->setAttribute(Qt::WA_DeleteOnClose);
  dialog->setWindowModality(Qt::WindowModal);
  dialog->setWindowTitle(title);
  dialog->resize(parent->size() * .91);
  return dialog;
}
QTableWidget* grid(QStringList headers)
{
  auto* t = new QTableWidget(0, headers.size());
  t->setHorizontalHeaderLabels(headers);
  t->setEditTriggers(QAbstractItemView::NoEditTriggers);
  t->setSelectionBehavior(QAbstractItemView::SelectRows);
  t->setSelectionMode(QAbstractItemView::SingleSelection);
  t->verticalHeader()->hide();
  t->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  return t;
}
void row(QTableWidget* t, QStringList values)
{
  int r = t->rowCount();
  t->insertRow(r);
  for (int i = 0; i < values.size(); ++i)
    t->setItem(r, i, new QTableWidgetItem(values.at(i)));
}
class Image : public QGraphicsView
{
  QGraphicsItemGroup* group;
  bool fit = true;

public:
  explicit Image(QString file, QJsonArray dots)
  {
    auto* s = new QGraphicsScene(this);
    setScene(s);
    QPixmap pix(file);
    s->addPixmap(pix);
    s->setSceneRect(pix.rect());
    group = new QGraphicsItemGroup;
    s->addItem(group);
    for (auto p : dots)
    {
      auto xy = p.toArray();
      auto* dot = new QGraphicsEllipseItem(-6, -6, 12, 12, group);
      dot->setPen(QPen(QColor("#21ff65"), 2));
      dot->setPos(xy.at(0).toDouble(), xy.at(1).toDouble());
    }
    setDragMode(ScrollHandDrag);
    setRenderHint(QPainter::SmoothPixmapTransform);
    setTransformationAnchor(AnchorUnderMouse);
    setBackgroundBrush(QColor("#122332"));
  }
  void corners(bool b)
  {
    group->setVisible(b);
  }
  void zoom(bool full)
  {
    fit = !full;
    resetTransform();
    if (fit)
      fitInView(sceneRect(), Qt::KeepAspectRatio);
  }
  void resizeEvent(QResizeEvent* e) override
  {
    QGraphicsView::resizeEvent(e);
    if (fit)
      zoom(false);
  }
  void wheelEvent(QWheelEvent* e) override
  {
    fit = false;
    double z = e->angleDelta().y() > 0 ? 1.2 : 1 / 1.2;
    if (transform().m11() * z > .03 && transform().m11() * z < 10)
      scale(z, z);
  }
};
} // namespace
double Timeline::seconds(int x) const
{
  return qBound(0., (x - 78.) / qMax(1, width() - 98), 1.) * scan["duration"].toDouble();
}
void Timeline::mousePressEvent(QMouseEvent* event)
{
  if (!change || event->button() != Qt::LeftButton || selected.size() != 2)
    return;
  const auto t = seconds(event->pos().x());
  dragging = t < (selected[0].toDouble() + selected[1].toDouble()) * .5 ? 0 : 1;
  mouseMoveEvent(event);
}
void Timeline::mouseReleaseEvent(QMouseEvent* e)
{
  if (e->button() == Qt::LeftButton)
    dragging = -1;
}
void Timeline::mouseMoveEvent(QMouseEvent* event)
{
  if (dragging < 0 || selected.size() != 2)
    return;
  double t = std::floor(seconds(event->pos().x()) * 1000) / 1000;
  double a = dragging ? selected[0].toDouble() : t;
  double b = dragging ? t : selected[1].toDouble();
  if (b - a >= .001)
    change(a, b);
}
void Timeline::paintEvent(QPaintEvent*)
{
  QPainter p(this);
  p.fillRect(rect(), QColor("#132739"));
  auto times = scan["times"].toArray();
  if (times.isEmpty())
    return;
  double duration = scan["duration"].toDouble();
  if (duration <= 0)
    return;
  auto x = [&](double t) { return 78 + (width() - 98) * t / duration; };
  auto shade = [&](QJsonArray a, QColor c)
  {
    if (a.size() == 2)
      p.fillRect(QRectF(x(a[0].toDouble()), 0, x(a[1].toDouble()) - x(a[0].toDouble()), height()), c);
  };
  shade(selected, QColor(36, 180, 168, 45));
  for (auto e : scan["excluded"].toArray())
    shade(e.toArray(), QColor(230, 70, 45, 95));
  auto tags = scan["tags"].toObject();
  int h = (height() - 22) / (tags.size() + 1), i = 0;
  auto plot = [&](QString name, QJsonArray data)
  {
    double peak = .001;
    for (auto v : data)
      peak = qMax(peak, v.toDouble());
    double bottom = (i + 1) * h - 4;
    p.setPen(QColor("#405568"));
    p.drawLine(78, int(bottom), width() - 20, int(bottom));
    if (i < tags.size())
    {
      p.setPen(QPen(QColor("#efad54"), 1, Qt::DashLine));
      int y = bottom - (h - 10) * scan["minimum"].toDouble() / peak;
      if (y >= i * h)
        p.drawLine(78, y, width() - 20, y);
    }
    p.setPen(QPen(tint(i), 1.8));
    p.drawText(7, i * h + h / 2, name);
    QPolygonF path;
    for (int j = 0; j < data.size(); ++j)
      path << QPointF(x(times.at(j).toDouble()), bottom - (h - 10) * data.at(j).toDouble() / peak);
    p.drawPolyline(path);
    ++i;
  };
  for (auto key : tags.keys())
    plot("CSI " + key, tags[key].toArray());
  plot("Gyro RMS", scan["gyro"].toArray());
  p.setPen(Qt::white);
  for (int j = 0; j < 8; ++j)
    p.drawText(int(x(duration * j / 8)), height() - 6, QString::number(duration * j / 8, 'f', 1) + " s");
  for (auto v : selected)
  {
    int pos = qRound(x(v.toDouble()));
    p.setPen(QPen(QColor("#82eee2"), 2));
    p.drawLine(pos, 0, pos, height() - 22);
    if (change)
      p.fillRect(pos - 4, height() / 2 - 12, 9, 24, QColor("#82eee2"));
  }
}
void showImages(QWidget* parent, const QJsonObject& result, std::function<void(double)> seek)
{
  const bool preview = result.contains("frames");
  auto* d = popup(parent, preview ? "AprilGrid   •   " + fmt(result["seconds"].toDouble()) + " s"
                                  : "Calibration diagnostics");
  auto* v = new QVBoxLayout(d);
  auto* bar = new QHBoxLayout;
  auto* dots = new QCheckBox("Corners");
  dots->setChecked(true);
  dots->setVisible(preview);
  bar->addWidget(dots);
  if (preview && seek)
  {
    auto* slider = new QSlider(Qt::Horizontal);
    slider->setRange(0, qMin(double(INT_MAX), result["duration"].toDouble() * 1000));
    slider->setValue(qRound(result["seconds"].toDouble() * 1000));
    auto* seconds = new QDoubleSpinBox;
    seconds->setDecimals(3);
    seconds->setRange(0, result["duration"].toDouble());
    seconds->setSuffix(" s");
    seconds->setValue(result["seconds"].toDouble());
    auto* go = new QPushButton("Show");
    bar->addWidget(slider, 2);
    bar->addWidget(seconds);
    bar->addWidget(go);
    QObject::connect(slider, &QSlider::valueChanged, d, [=](int n) { seconds->setValue(n * .001); });
    QObject::connect(seconds, qOverload<double>(&QDoubleSpinBox::valueChanged), d,
                     [=](double s) { slider->setValue(qRound(s * 1000)); });
    auto load = [=]
    {
      double s = seconds->value();
      d->accept();
      seek(s);
    };
    QObject::connect(go, &QPushButton::clicked, d, load);
    QObject::connect(slider, &QSlider::sliderReleased, d, load);
  }
  bar->addStretch();
  bar->addWidget(new QLabel("Wheel to zoom   •   Drag to pan"));
  auto *fit = new QPushButton("Fit"), *native = new QPushButton("1 : 1");
  bar->addWidget(fit);
  bar->addWidget(native);
  v->addLayout(bar);
  QTabWidget* tabs = nullptr;
  QGridLayout* pair = nullptr;
  if (preview)
  {
    pair = new QGridLayout;
    v->addLayout(pair, 1);
  }
  else
  {
    tabs = new QTabWidget;
    v->addWidget(tabs);
  }
  int i = 0;
  for (auto e : result[preview ? "frames" : "pages"].toArray())
  {
    auto f = e.toObject();
    auto points = f["points"].toArray();
    auto* view = new Image(f["file"].toString(), points);
    if (preview)
    {
      auto title = QString("CSI %1    •    %2")
                       .arg(f["slot"].toInt())
                       .arg(f["file"].toString().isEmpty() ? "Missing frame"
                                                           : QString::number(points.size()) + " corners");
      pair->addWidget(new QLabel(title), 2 * (i / 2), i % 2);
      pair->addWidget(view, 2 * (i / 2) + 1, i % 2);
      ++i;
    }
    else
      tabs->addTab(view, f["title"].toString());
    QObject::connect(dots, &QCheckBox::toggled, view, &Image::corners);
    QObject::connect(fit, &QPushButton::clicked, view, [=] { view->zoom(false); });
    QObject::connect(native, &QPushButton::clicked, view, [=] { view->zoom(true); });
  }
  d->open();
}
void showScan(QWidget* parent, const QJsonObject& scan, bool joint,
              std::function<void(bool, double, double)> select)
{
  auto* d = popup(parent, "Quality windows");
  auto* v = new QVBoxLayout(d);
  auto* chart = new Timeline;
  chart->scan = scan;
  chart->setMinimumHeight(145);
  v->addWidget(chart, 2);
  auto* hint = new QLabel;
  hint->setWordWrap(true);
  v->addWidget(hint);
  auto* t = grid({"Stage", "From (s)", "To (s)", "Shared", "All (%)", "Tags", "Gap (s)", "Gyro RMS",
                  "Axis ratio", "Score", "Rating"});
  v->addWidget(t, 3);
  t->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
  t->setAlternatingRowColors(true);
  hint->setText("Select a row to change just that stage.   •   Dashed line: minimum tags   •   Red: excluded "
                "for IMU   " +
                scan["issue"].toString());
  auto populate = [&](QJsonArray entries, bool imu)
  {
    for (auto e : entries)
    {
      auto w = e.toObject();
      QStringList cells{imu ? "Camera-IMU" : "Stereo"};
      for (QString key : {"start_s", "end_s", "shared", "all_cam_pct", "avg_tags", "max_gap_s",
                          "imu_gyro_rms", "axis_ratio", "score", "rating"})
      {
        auto val = w.value(key);
        cells << (val.isNull()     ? "—"
                  : val.isString() ? val.toString()
                                   : QString::number(val.toDouble(), 'g', 6));
      }
      row(t, cells);
      t->item(t->rowCount() - 1, 0)
          ->setData(Qt::UserRole, QVariantList{imu, w["start_s"].toDouble(), w["end_s"].toDouble()});
    }
  };
  populate(scan["windows"].toArray(), joint);
  int split = t->rowCount();
  if (!joint)
    populate(scan["joint"].toArray(), true);
  auto entry = [=](int r) { return t->item(r, 0)->data(Qt::UserRole).toList(); };
  auto* choices = new QHBoxLayout;
  v->addLayout(choices);
  QList<QComboBox*> boxes;
  for (bool imu : {false, true})
  {
    if (joint && !imu)
      continue;
    auto* box = new QComboBox;
    box->setObjectName(imu ? "jointChoice" : "stereoChoice");
    boxes << box;
    choices->addWidget(new QLabel(imu ? "Camera-IMU" : "Stereo"));
    choices->addWidget(box, 1);
    int first = imu && !joint ? split : 0, last = imu ? t->rowCount() : split;
    for (int i = first; i < last; i++)
    {
      auto a = entry(i);
      box->addItem(QString("%1 – %2 s   ·   %3")
                       .arg(a[1].toDouble(), 0, 'f', 3)
                       .arg(a[2].toDouble(), 0, 'f', 3)
                       .arg(i == first ? "Recommended" : t->item(i, 10)->text()),
                   i);
    }
    box->addItem(first == last ? "No candidate · keep current" : "Keep current", -1);
    box->addItem("Clear range · use stage default", -2);
    auto current = scan[imu ? "currentJoint" : "currentStereo"].toArray();
    if (!current.isEmpty())
    {
      box->setCurrentIndex(box->findData(-1));
      for (int i = first; i < last; i++)
      {
        auto a = entry(i);
        if (current.size() == 2 && current.at(0).toDouble() == a[1].toDouble() &&
            current.at(1).toDouble() == a[2].toDouble())
          box->setCurrentIndex(box->findData(i));
      }
    }
    QObject::connect(box, qOverload<int>(&QComboBox::currentIndexChanged), d,
                     [=]
                     {
                       int i = box->currentData().toInt();
                       if (i >= 0)
                         t->setCurrentCell(i, 0);
                       else
                       {
                         t->clearSelection();
                         chart->selected = {};
                         chart->update();
                       }
                     });
  }
  auto choose = [=](int r)
  {
    if (r < 0)
      return;
    auto a = entry(r);
    auto* box = a[0].toBool() ? boxes.last() : boxes.first();
    QSignalBlocker block(box);
    box->setCurrentIndex(box->findData(r));
    chart->selected = {a[1].toDouble(), a[2].toDouble()};
    chart->update();
  };
  QObject::connect(t, &QTableWidget::currentCellChanged, d, choose);
  QObject::connect(t, &QTableWidget::cellClicked, d, choose);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel);
  auto* apply = buttons->addButton("Apply windows", QDialogButtonBox::AcceptRole);
  apply->setProperty("primary", true);
  apply->setDefault(true);
  v->addWidget(buttons);
  QObject::connect(buttons, &QDialogButtonBox::rejected, d, &QDialog::reject);
  QObject::connect(buttons, &QDialogButtonBox::accepted, d,
                   [=]
                   {
                     for (auto* box : boxes)
                     {
                       int i = box->currentData().toInt();
                       if (i == -1)
                         continue;
                       if (i == -2)
                         select(box == boxes.last(), 0, 0);
                       else
                       {
                         auto a = entry(i);
                         select(a[0].toBool(), a[1].toDouble(), a[2].toDouble());
                       }
                     }
                     d->accept();
                   });
  for (auto* box : boxes)
    if (box->currentData().toInt() >= 0)
    {
      t->setCurrentCell(box->currentData().toInt(), 0);
      break;
    }
  d->open();
}

namespace
{
QVector3D vec(QJsonValue v)
{
  auto a = v.toArray();
  return QVector3D(a.at(0).toDouble(), a.at(1).toDouble(), a.at(2).toDouble());
}
QVector3D axis(QJsonObject c, int n)
{
  auto a = c["R"].toArray();
  return QVector3D(a.at(0).toArray().at(n).toDouble(), a.at(1).toArray().at(n).toDouble(),
                   a.at(2).toArray().at(n).toDouble());
}
QString values(QJsonValue v, double scale = 1, int digits = 2)
{
  QStringList out;
  for (auto x : v.toArray())
    out << (x.isNull() ? "—" : QString::number(scale * x.toDouble(), 'f', digits));
  return out.join("   ");
}
} // namespace
class Scene : public QWidget
{
  QPoint last, pan;
  double zoom = 1;
  QVector3D right, up, normal;
  QMap<int, QByteArray> masks;
  QMap<int, QPointF> markers;
  QRectF mapRect;
  QImage map;
  double extent = 1;
  void basis()
  {
    double a = qDegreesToRadians(yaw), b = qDegreesToRadians(pitch);
    right = {float(cos(a)), float(-sin(a)), 0};
    normal = {float(-sin(a) * cos(b)), float(-cos(a) * cos(b)), float(sin(b))};
    up = QVector3D::crossProduct(normal, right);
  }
  QPointF project(QVector3D point)
  {
    double s = qMin(width(), height()) * .37 * zoom / extent;
    return QPointF(rect().center() + pan) +
           QPointF(s * QVector3D::dotProduct(point, right), -s * QVector3D::dotProduct(point, up));
  }
  static int index(QVector3D ray)
  {
    double a = std::atan2(ray.x(), ray.y()), e = std::asin(qBound(-1.f, ray.z(), 1.f));
    return qBound(0, int(180 - qRadiansToDegrees(e) * 2), 359) * 720 +
           qBound(0, int(360 + qRadiansToDegrees(a) * 2), 719);
  }
  int lookup(QPointF p)
  {
    if (mode == 1)
    {
      if (!mapRect.contains(p))
        return -1;
      auto q = p - mapRect.topLeft();
      return qMin(359, int(q.y() * 360 / mapRect.height())) * 720 +
             qMin(719, int(q.x() * 720 / mapRect.width()));
    }
    QPointF v = (p - QPointF(rect().center() + pan)) / (.43 * zoom * qMin(width(), height()));
    double z = 1 - v.x() * v.x() - v.y() * v.y();
    return z < 0 ? -1 : index(right * v.x() - up * v.y() + normal * sqrt(z));
  }
  void coverage(QPainter& p)
  {
    if (map.isNull())
      return;
    if (mode == 1)
    {
      double w = qMin(width() - 48, 2 * height() - 80) * zoom;
      mapRect = QRectF(-w / 2, -w / 4, w, w / 2).translated(rect().center() + pan);
      p.drawImage(mapRect, map);
      p.setPen(QColor(240, 250, 255, 70));
      for (int i = 0; i <= 12; ++i)
      {
        double x = mapRect.left() + w * i / 12;
        p.drawLine(QPointF(x, mapRect.top()), QPointF(x, mapRect.bottom()));
        if (!(i % 2))
          p.drawText(QPointF(x - 12, mapRect.bottom() + 18), QString::number(i * 30 - 180) + "°");
      }
      for (int i = 0; i <= 6; ++i)
      {
        double y = mapRect.top() + w * i / 12;
        p.drawLine(QPointF(mapRect.left(), y), QPointF(mapRect.right(), y));
      }
    }
    else
    {
      double r = .43 * zoom * qMin(width(), height());
      int n = qBound(80, int(2 * r), underMouse() && QApplication::mouseButtons() ? 200 : 560);
      QImage img(n, n, QImage::Format_ARGB32);
      img.fill(Qt::transparent);
      QRectF dst(-r, -r, 2 * r, 2 * r);
      dst.translate(rect().center() + pan);
      for (int y = 0; y < n; y++)
        for (int x = 0; x < n; x++)
        {
          auto i = lookup(dst.topLeft() + QPointF((x + .5) * 2 * r / n, (y + .5) * 2 * r / n));
          if (i >= 0)
            img.setPixel(x, y, map.pixel(i % 720, i / 720));
        }
      p.drawImage(dst, img);
    }
  }
  void body(QPainter& p, QVector3D pos, QVector3D x, QVector3D y, QVector3D z, QColor color)
  {
    for (auto v : {x, y, z})
    {
      auto a = v == x ? y : x, b = v == z ? y : z;
      if (QVector3D::dotProduct(v, normal) < 0)
        v = -v;
      QPolygonF face;
      for (auto pt : {a + b, -a + b, -a - b, a - b})
        face << project(pos + v + pt);
      p.setPen(color.lighter(145));
      p.setBrush(color.darker(100 + int(70 * (1 - std::abs(QVector3D::dotProduct(v.normalized(), normal))))));
      p.drawPolygon(face);
    }
  }
  void paintEvent(QPaintEvent*) override
  {
    QPainter p(this);
    p.fillRect(rect(), QColor("#101f2e"));
    p.setRenderHint(QPainter::Antialiasing);
    markers.clear();
    basis();
    if (mode)
      coverage(p);
    else if (!data.isEmpty())
    {
      using V = QVector3D;
      double w = 32, h = 25;
      extent = 50;
      QMap<int, V> centers;
      QList<QJsonObject> ordered;
      for (auto a : data["cameras"].toArray())
      {
        auto c = a.toObject();
        ordered << c;
        V t = vec(c["t"]) * 1000;
        centers[c["slot"].toInt()] = t;
        w = qMax(w, double(abs(t.x())));
        h = qMax(h, double(abs(t.y())));
        extent = qMax(extent, double(t.length()) + 30);
      }
      p.setPen(QColor("#233b4d"));
      for (int i = -10; i <= 10; ++i)
      {
        p.drawLine(project({i * 20.f, -200, -19}), project({i * 20.f, 200, -19}));
        p.drawLine(project({-200, i * 20.f, -19}), project({200, i * 20.f, -19}));
      }
      if (platform)
      {
        body(p, {0, 0, -15}, {float(w * .78), 0, 0}, {0, float(h * .72), 0}, {0, 0, 2}, QColor("#41566e"));
        for (auto t : centers)
        {
          p.setPen(QPen(QColor("#607c97"), 6, Qt::SolidLine, Qt::RoundCap));
          p.drawLine(project({0, 0, -13}), project({t.x(), t.y(), -13}));
          p.drawLine(project({t.x(), t.y(), -13}), project(t));
        }
      }
      if (baselines)
        for (auto a : data["pairs"].toArray())
        {
          auto pair = a.toArray();
          auto l = centers[pair.at(0).toInt()], r = centers[pair.at(1).toInt()];
          p.setPen(QPen(QColor("#cce4ec"), 1.5, Qt::DashLine));
          p.drawLine(project(l), project(r));
        }
      std::sort(ordered.begin(), ordered.end(),
                [&](auto a, auto b) { return QVector3D::dotProduct(vec(a["t"]) - vec(b["t"]), normal) < 0; });
      for (auto c : ordered)
      {
        int id = c["slot"].toInt();
        auto t = centers[id];
        auto color = c["enabled"].toBool() ? tint(id) : QColor("#77818c");
        auto x = axis(c, 0), y = axis(c, 1), z = axis(c, 2);
        float range = sight > 0 ? sight : extent * .8;
        if (fov && (selected < 0 || selected == id))
          for (auto edge : c["border"].toArray())
          {
            QPolygonF poly;
            poly << project(t);
            for (auto d : edge.toArray())
              poly << project(t + vec(d) * range);
            QColor fill = color;
            fill.setAlpha(fillCone ? 30 : 0);
            p.setBrush(fill);
            p.setPen(color);
            p.drawPolygon(poly);
          }
        body(p, t - z * 10, x * 10, y * 8, z * 4, color.darker(130));
        for (int j = -6; j <= 2; j += 2)
        {
          QPolygonF ring;
          for (int k = 0; k < 32; ++k)
            ring << project(t + j * z + 6 * (cos(k * .19635) * x + sin(k * .19635) * y));
          p.setPen(color);
          p.setBrush(QColor("#132b42"));
          p.drawPolygon(ring);
        }
        p.setPen(QPen(color, 2));
        p.drawLine(project(t), project(t + z * (fov ? range : float(extent * .32))));
        p.setPen(QPen(Qt::white, 2));
        p.drawLine(project(t), project(t - 12 * y));
        if (axes)
        {
          p.drawLine(project(t), project(t - 15 * y));
          p.drawText(project(t - 15 * y), "↑");
        }
        markers[id] = project(t);
        p.setPen(selected == id ? Qt::white : color);
        if (labels)
        {
          auto q = project(t);
          auto delta = q - QPointF(rect().center() + pan);
          QPointF anchor = q + QPointF(delta.x() > 0 ? 30 : -88, delta.y() > 0 ? 10 : -36);
          p.setPen(QPen(color, 1));
          p.drawLine(q, anchor + QPointF(28, 12));
          p.setBrush(QColor("#102032"));
          p.drawRoundedRect(QRectF(anchor, QSizeF(58, 24)), 4, 4);
          p.drawText(QRectF(anchor, QSizeF(58, 24)), Qt::AlignCenter, "CSI " + QString::number(id));
        }
      }
      auto imu = data["imu"].toObject();
      auto t = vec(imu["t"]) * 1000;
      body(p, t, axis(imu, 0) * 6, axis(imu, 1) * 6, axis(imu, 2) * 2, QColor("#90b070"));
      p.setPen(Qt::white);
      if (labels)
        p.drawText(project(t) + QPointF(-12, 17), "IMU");
      if (axes)
        for (int n = 0; n < 3; ++n)
        {
          V v;
          v[n] = extent * .65;
          p.setPen(QPen(QColor(QStringList{"#f28072", "#7fd29b", "#83baff"}[n]), 2));
          p.drawLine(project({}), project(v));
          p.drawText(project(v), QStringList{"X", "Y", "Z"}[n]);
        }
    }
    p.setPen(QColor("#c3d7e8"));
    p.drawText(12, 20,
               mode ? "Hover for azimuth, elevation and visibility"
                    : "RFU   •   Grid 20 mm   •   Housings and platform schematic");
  }
  void mousePressEvent(QMouseEvent* e) override
  {
    last = e->pos();
    if (!mode)
      for (auto id : markers.keys())
        if (QLineF(last, markers[id]).length() < 13)
          pick(id);
  }
  void mouseMoveEvent(QMouseEvent* e) override
  {
    auto delta = e->pos() - last;
    last = e->pos();
    if (e->buttons())
    {
      if (e->buttons() & Qt::RightButton || mode == 1)
        pan += delta;
      else
      {
        yaw += delta.x() * .5;
        pitch = qBound(-90., pitch + delta.y() * .5, 90.);
      }
      update();
    }
    else if (mode)
    {
      auto i = lookup(last);
      if (i < 0)
      {
        QToolTip::hideText();
        return;
      }
      QStringList visible;
      for (auto it = masks.begin(); it != masks.end(); ++it)
        if (it.value().at(i))
          visible << "CSI" + QString::number(it.key());
      QToolTip::showText(mapToGlobal(last),
                         fmt((i % 720) * .5 - 179.75) + "°  /  " + fmt(89.75 - (i / 720) * .5) + "°   " +
                             visible.join(" "),
                         this);
    }
  }
  void mouseReleaseEvent(QMouseEvent*) override
  {
    update();
  }
  void wheelEvent(QWheelEvent* e) override
  {
    zoom = qBound(.25, zoom * (e->angleDelta().y() > 0 ? 1.12 : 1 / 1.12), 8.);
    update();
  }

public:
  int selected = -1, mode = 0;
  double yaw = 18, pitch = 60, sight = 0;
  bool axes = false, platform = true, fov = false, fillCone = false, labels = true, baselines = true;
  QJsonObject data;
  std::function<void(int)> pick;
  void reset(double a = 18, double b = 60)
  {
    yaw = a;
    pitch = b;
    pan = {};
    zoom = 1;
    update();
  }
  QString load(const QJsonObject& rig)
  {
    data = rig;
    masks.clear();
    selected = -1;
    map = QImage(720, 360, QImage::Format_RGB32);
    for (QJsonValue cam : rig["cameras"].toArray())
    {
      if (!cam["enabled"].toBool())
        continue;
      QFile f(cam["mask"].toString());
      if (f.open(QIODevice::ReadOnly) && f.size() == 720 * 360)
        masks.insert(cam["slot"].toInt(), f.readAll());
    }
    double weight = 0, seen[3] = {};
    for (int i = 0; i < 720 * 360; i++)
    {
      double w = cos(qDegreesToRadians(89.75 - (i / 720) * .5));
      weight += w;
      int n = 0, r = 0, g = 0, b = 0;
      for (auto it = masks.cbegin(); it != masks.cend(); ++it)
        if (it.value().at(i))
        {
          n++;
          auto c = tint(it.key());
          r += c.red();
          g += c.green();
          b += c.blue();
        }
      for (int j = 0; j < 3 && j < n; j++)
        seen[j] += w;
      map.setPixel(i % 720, i / 720, n ? qRgb(r / n, g / n, b / n) : qRgb(29, 50, 68));
    }
    QString summary =
        QString("Sky coverage   ≥1  %1%    ≥2  %2%    ≥3  %3%")
            .arg(fmt(100 * seen[0] / weight), fmt(100 * seen[1] / weight), fmt(100 * seen[2] / weight));
    for (auto entry : rig["pairs"].toArray())
    {
      auto pair = entry.toArray();
      int a = pair.at(0).toInt(), b = pair.at(1).toInt();
      if (!masks.contains(a) || !masks.contains(b))
        continue;
      double both = 0, either = 0;
      for (int i = 0; i < 720 * 360; i++)
      {
        double w = cos(qDegreesToRadians(89.75 - (i / 720) * .5));
        if (masks[a].at(i) || masks[b].at(i))
          either += w;
        if (masks[a].at(i) && masks[b].at(i))
          both += w;
      }
      summary += QString("\nCSI %1–%2   %3 mm    %4°    overlap %5%")
                     .arg(a)
                     .arg(b)
                     .arg(fmt(pair.at(2).toDouble()), fmt(pair.at(3).toDouble()),
                          fmt(100 * both / qMax(1.e-9, either)));
    }
    reset();
    return summary;
  }
};
RigView::RigView(QWidget* parent) : QWidget(parent)
{
  auto* layout = new QVBoxLayout(this);
  auto* bar = new QHBoxLayout;
  layout->addLayout(bar);
  scene = new Scene;
  scene->setMouseTracking(true);
  scene->setMinimumSize(310, 245);
  auto* mode = new QComboBox;
  mode->addItems({"3D rig", "Coverage map", "Globe"});
  bar->addWidget(mode);
  connect(mode, qOverload<int>(&QComboBox::currentIndexChanged), this,
          [=](int m)
          {
            scene->mode = m;
            scene->reset();
          });
  auto* fit = new QPushButton("Fit");
  connect(fit, &QPushButton::clicked, this, [=] { scene->reset(); });
  bar->addWidget(fit);
  auto* viewButton = new QPushButton("Viewpoint");
  auto* viewpoints = new QMenu(viewButton);
  viewButton->setMenu(viewpoints);
  viewButton->setProperty("hasMenu", true);
  bar->addWidget(viewButton);
  for (auto name : QStringList{"Top", "Front", "Back", "Left", "Right", "Lens"})
  {
    connect(viewpoints->addAction(name), &QAction::triggered, this,
            [=]
            {
              if (name == "Lens")
              {
                for (QJsonValue c : scene->data["cameras"].toArray())
                  if (c["slot"].toInt() == scene->selected)
                  {
                    auto z = axis(c.toObject(), 2);
                    scene->reset(qRadiansToDegrees(atan2(-z.x(), -z.y())),
                                 qRadiansToDegrees(asin(qBound(-1.f, z.z(), 1.f))));
                  }
              }
              else
                scene->reset(name == "Right"   ? -90
                             : name == "Left"  ? 90
                             : name == "Front" ? 180
                                               : 0,
                             name == "Top" ? 90 : 0);
            });
  }
  auto* layerButton = new QPushButton("Layers");
  auto* layers = new QMenu(layerButton);
  layerButton->setMenu(layers);
  layerButton->setProperty("hasMenu", true);
  bar->addWidget(layerButton);
  bar->addSpacing(18);
  QAction* fieldOfView = nullptr;
  for (auto pair : QList<QPair<QString, bool*>>{{"Mount", &scene->platform},
                                                {"Labels", &scene->labels},
                                                {"Baselines", &scene->baselines},
                                                {"Fill", &scene->fillCone},
                                                {"Axes", &scene->axes},
                                                {"FOV", &scene->fov}})
  {
    auto* box = layers->addAction(pair.first);
    box->setCheckable(true);
    if (pair.second == &scene->fov)
      fieldOfView = box;
    box->setChecked(*pair.second);
    connect(box, &QAction::toggled, this,
            [=](bool b)
            {
              *pair.second = b;
              scene->update();
            });
  }
  auto* length = new QSlider(Qt::Horizontal);
  length->setRange(0, 100);
  auto* distance = new QLabel("Auto");
  bar->addWidget(new QLabel("Range"));
  bar->addWidget(length);
  bar->addWidget(distance);
  connect(length, &QSlider::valueChanged, this,
          [=](int i)
          {
            scene->sight = i ? 20 * std::pow(250., (i - 1) / 99.) : 0;
            distance->setText(i ? fmt(scene->sight / 1000) + " m" : "Auto");
            fieldOfView->setChecked(true);
            scene->update();
          });
  auto* split = new QSplitter;
  layout->addWidget(split, 1);
  split->addWidget(scene);
  auto* side = new QWidget;
  auto* v = new QVBoxLayout(side);
  split->addWidget(side);
  stats = new QLabel;
  stats->setWordWrap(true);
  v->addWidget(stats);
  table = grid({"CSI", "Heading °", "Elev. °", "Roll °"});
  v->addWidget(table);
  details = new QTextBrowser;
  v->addWidget(details, 2);
  split->setSizes({710, 365});
  connect(table, &QTableWidget::currentCellChanged, this,
          [=](int i)
          {
            auto cam = scene->data["cameras"].toArray().at(i).toObject();
            scene->selected = cam.value("slot").toInt(-1);
            scene->update();
            if (cam.isEmpty())
            {
              details->clear();
              return;
            }
            QString text = QString("CSI %1   %2    %3\n%4   %5\n")
                               .arg(scene->selected)
                               .arg(cam["model"].toString(), values(cam["size"], 1, 0),
                                    cam["enabled"].toBool() ? "Enabled" : "Disabled",
                                    cam["estimator"].toBool() ? "In estimator" : "Excluded");
            text += "FOV H / V / D (°)   " + values(cam["fov"]) + "\n" + cam["notes"].toString() + "\n";
            for (auto v : {axis(cam, 2), -axis(cam, 1)})
            {
              text += (v == axis(cam, 2) ? "Optical axis   " : "Image top    ") +
                      values(QJsonArray{v.x(), v.y(), v.z()}, 1, 4) + "\n";
            }
            for (auto p : scene->data["pairs"].toArray())
            {
              auto a = p.toArray();
              int l = a.at(0).toInt(), r = a.at(1).toInt();
              if (scene->selected == l || scene->selected == r)
              {
                text += QString("\nCSI %1 in CSI %2   %3 mm   %4°\n")
                            .arg(r)
                            .arg(l)
                            .arg(fmt(a.at(2).toDouble()), fmt(a.at(3).toDouble()));
                text += "Centre (mm)   " + values(a.at(4), 1000, 3) + "\nXYZ (°)   " + values(a.at(5)) + "\n";
              }
            }
            for (bool imu : {false, true})
            {
              auto obj = imu ? scene->data["imu"].toObject() : cam;
              text += imu ? "\nIMU   T_B_I\n" : "\nCamera   T_B_C\n";
              for (auto r : obj["R"].toArray())
                text += values(r, 1, 7) + "\n";
              text +=
                  "Centre (mm)   " + values(obj["t"], 1000, 3) + "\nXYZ (°)   " + values(obj["euler"]) + "\n";
              if (abs(axis(obj, 0).z()) > .99999999)
                text += "Check Euler singularity\n";
              if (obj["body"].toBool())
                text += "IMU frame coincides with B\n";
            }
            text += "\nEuler convention   Rz · Ry · Rx\nIntrinsics   " + values(cam["intrinsics"], 1, 4) +
                    "\nDistortion   " + values(cam["coeffs"], 1, 7);
            details->setPlainText(text);
          });
  scene->pick = [this](int id)
  {
    for (int i = 0; i < table->rowCount(); ++i)
      if (table->item(i, 0)->text().toInt() == id)
        table->setCurrentCell(i, 0);
  };
  layout->addWidget(new QLabel(
      "Drag to orbit   •   Right drag to pan   •   Wheel to zoom   •   Select a camera for its FOV"));
}
void RigView::display(const QJsonObject& data)
{
  table->setRowCount(0);
  details->clear();
  stats->setText(scene->load(data));
  for (QJsonValue e : data["cameras"].toArray())
  {
    QStringList line{QString::number(e["slot"].toInt())};
    for (auto x : e["angles"].toArray())
      line << (x.isNull() ? "—" : fmt(x.toDouble()));
    row(table, line);
    table->item(table->rowCount() - 1, 0)->setForeground(tint(e["slot"].toInt()));
  }
  if (table->rowCount())
    table->setCurrentCell(0, 0);
}
} // namespace calibration
