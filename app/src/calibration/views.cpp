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
const QColor axisColors[] = {QColor("#f28072"), QColor("#7fd29b"), QColor("#83baff")};

QStringList opticalAxisAngles(const QJsonObject& camera, int digits)
{
  const auto ray = axis(camera["T_I_C"].toObject(), 2);
  QStringList result;
  for (int n = 0; n < 3; ++n)
  {
    const double perpendicular = std::hypot(ray[(n + 1) % 3], ray[(n + 2) % 3]);
    const double angle = qRadiansToDegrees(std::atan2(perpendicular, double(ray[n])));
    result << QString("+%1 %2°").arg(QString("XYZ").at(n)).arg(angle, 0, 'f', digits);
  }
  return result;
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
  QMap<int, QRectF> tags;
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
  double viewShift = 0;
  QPointF project(QVector3D point)
  {
    double s = qMin(width(), height()) * .37 * zoom / extent;
    return QPointF(rect().center() + pan) +
           QPointF(s * QVector3D::dotProduct(point, right), viewShift - s * QVector3D::dotProduct(point, up));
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
  // The scene is in B. Express the IMU reference directions in B before projection.
  QPolygonF drawAxisArcs(QPainter& p, const QJsonObject& camera, QList<QRectF>& occupied)
  {
    const auto center = vec(camera["t"]) * 1000;
    const auto ray = axis(camera, 2).normalized();
    const auto imu = data["imu"].toObject();
    const auto origin = project(center);
    const double scale = qMin(width(), height()) * .37 * zoom / extent;
    const float length = qBound(65., extent * .34 * scale, 165.) / scale;
    QPolygonF anchors;
    p.save();
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(tint(camera["slot"].toInt()), 2.5));
    p.drawLine(origin, project(center + length * ray));
    auto draw = [&](int n, QVector3D start, QVector3D tangent, double radians) {
      const auto color = axisColors[n];
      const float radius = length * (.94f - n * .17f);
      QPolygonF arc;
      for (int k = 0; k <= 48; ++k)
      {
        const double a = radians * k / 48;
        arc << project(center + radius * (std::cos(a) * start + std::sin(a) * tangent));
      }
      p.setPen(QPen(color, 1, Qt::DashLine));
      p.drawLine(origin, arc.first());
      p.drawLine(origin, arc.last());
      p.setPen(QPen(QColor("#101f2e"), 4));
      p.drawPolyline(arc);
      p.setPen(QPen(color, 1.8, Qt::SolidLine, Qt::RoundCap));
      p.drawPolyline(arc);
      anchors << arc[24];
      occupied << arc.boundingRect().adjusted(-4, -4, 4, 4);
    };
    if (directionAngles)
    {
      for (int n = 0; n < 3; ++n)
      {
        const auto unit = axis(imu, n);
        const double dot = QVector3D::dotProduct(ray, unit);
        auto tangent = ray - dot * unit;
        const double angle = std::atan2(tangent.length(), dot);
        if (tangent.lengthSquared() < 1e-12f)
          tangent = axis(imu, (n + 1) % 3);
        draw(n, unit, tangent.normalized(), angle);
      }
    }
    else
    {
      const auto a = camera["angles"].toArray();
      const auto x = axis(imu, 0), y = axis(imu, 1), z = axis(imu, 2);
      const double heading = qDegreesToRadians(a.at(0).toDouble());
      const auto horizontal = std::cos(heading) * y + std::sin(heading) * x;
      const auto lateral = std::cos(heading) * x - std::sin(heading) * y;
      if (a.at(0).isDouble())
        draw(0, y, x, heading);
      else
        anchors << origin; // Vertical view has no unique heading or roll.
      draw(1, horizontal, z, qDegreesToRadians(a.at(1).toDouble()));
      if (a.at(2).isDouble())
        draw(2, QVector3D::crossProduct(lateral, ray), lateral, qDegreesToRadians(a.at(2).toDouble()));
    }
    p.restore();
    return anchors;
  }
  // Keep measurements at a fixed screen position while the rig rotates.
  int readoutHeight() const
  {
    return labels && selected >= 0 && (angles || offsets) && height() >= 370 && width() >= 450 ? 64 : 0;
  }
  void drawReadout(QPainter& p, int h)
  {
    if (!h)
      return;
    QJsonObject camera;
    for (QJsonValue entry : data["cameras"].toArray())
      if (entry["slot"].toInt() == selected)
        camera = entry.toObject();
    if (camera.isEmpty())
      return;
    QList<QPair<QString, QString>> fields;
    const auto t = camera.value("T_I_C")["t"];
    fields.append(QPair<QString, QString>{"CAMERA", QString("CSI %1").arg(selected)});
    if (angles)
    {
      const auto a = camera["angles"].toArray();
      for (int i = 0; i < 3; ++i)
        fields.append(QPair<QString, QString>{QStringList{"HEADING", "ELEVATION", "ROLL"}[i],
                       a.at(i).isDouble() ? QString::number(a.at(i).toDouble(), 'f', 1) + "°" : "—"});
    }
    const bool showXYZ = offsets && t.isArray() && width() >= 790;
    if (offsets && t.isArray())
    {
      fields.append(QPair<QString, QString>{"IMU DISTANCE", fmt(1000 * vec(t).length()) + " mm"});
      if (showXYZ)
        fields.append(QPair<QString, QString>{"IMU XYZ  /  mm", values(t, 1000, 1)});
    }
    if (fields.size() == 1)
      return;
    p.save();
    const int y = height() - h;
    p.fillRect(QRect(0, y, width(), h), QColor("#102131"));
    p.fillRect(QRect(0, y, width(), 1), QColor("#294052"));
    QFont f = p.font();
    const int extra = showXYZ ? 120 : 0;
    const int step = qMin(155, (width() - extra) / int(fields.size()));
    const int margin = (width() - step * fields.size() - extra) / 2;
    for (int i = 0; i < fields.size(); ++i)
    {
      int x = margin + step * i;
      if (i)
        p.fillRect(QRect(x, y + 16, 1, 32), QColor("#2b4051"));
      const int w = step + (i == fields.size() - 1 ? extra : 0);
      f.setPixelSize(step < 108 ? 10 : 11);
      f.setWeight(QFont::Medium);
      p.setFont(f);
      p.setPen(QColor("#91a9bb"));
      p.drawText(QRect(x, y + 9, w, 18), Qt::AlignCenter, fields[i].first);
      f.setPixelSize(step < 108 ? 13 : 15);
      f.setWeight(QFont::DemiBold);
      p.setFont(f);
      p.setPen(i ? QColor("#edf5fc") : tint(selected).lighter(120));
      p.drawText(QRect(x, y + 27, w, 26), Qt::AlignCenter, fields[i].second);
    }
    p.restore();
  }
  void annotate(QPainter& p, QPointF imu)
  {
    p.save();
    QFont font = p.font();
    font.setPixelSize(13);
    font.setWeight(QFont::DemiBold);
    p.setFont(font);
    const auto fm = p.fontMetrics();
    const int line = fm.height() + 2;
    const int footer = readoutHeight();
    const QRectF area = rect().adjusted(10, 36, -10, -10 - footer);
    QList<QRectF> occupied;
    const double pad = qBound(20., 14 * qMin(width(), height()) * .37 * zoom / extent, 80.);
    auto reserve = [&](QPointF q) { occupied << QRectF(q.x() - pad, q.y() - pad, 2 * pad, 2 * pad); };
    reserve(imu);
    for (auto q : markers)
      reserve(q);

    // Try the nearest free location on either side of the projected point.
    auto tag = [&](QPointF q, QColor color, const QString& text, int id)
    {
      if (!area.contains(q))
        return false;
      const int w = fm.horizontalAdvance(text) + (id >= 0 ? 26 : 14);
      const int h = line + (id >= 0 ? 8 : 4);
      if (w > area.width() || h > area.height())
        return false;
      QRectF box;
      double best = 1e12;
      int side = q.x() < imu.x() ? -1 : 1;
      int vertical = q.y() < imu.y() ? -1 : 1;
      for (int i = 0; i * 12 < area.height() + h; ++i)
      {
        if (i * 12 > best + h)
          break;
        for (int dx : {side, -side})
          for (int dy : {vertical, -vertical})
          {
            const double gap = id >= 0 ? pad + 12 : 14;
            double x = q.x() + (dx > 0 ? gap : -gap - w);
            double y = q.y() - h * .5 + dy * i * 12;
            QRectF candidate(qBound(area.left(), x, area.right() - w),
                             qBound(area.top(), y, area.bottom() - h), w, h);
            double cost = QLineF(q, candidate.center()).length() + (dx == side ? 0 : 24);
            if (cost >= best)
              continue;
            bool free = true;
            for (auto r : occupied)
              if (candidate.intersects(r))
              {
                free = false;
                break;
              }
            if (free)
            {
              best = cost;
              box = candidate;
            }
          }
      }
      if (box.isEmpty())
        return false;
      occupied << box.adjusted(-5, -5, 5, 5);
      if (id >= 0)
        tags[id] = box;
      const bool camera = id >= 0;
      const bool active = camera && selected == id;
      const QPointF edge(qBound(box.left(), q.x(), box.right()), qBound(box.top(), q.y(), box.bottom()));
      p.setPen(QPen(color, camera ? 1 : .85));
      p.drawLine(q, edge);
      p.setPen(Qt::NoPen);
      p.setBrush(active ? color : QColor(12, 26, 39, 242));
      p.drawRoundedRect(box, 5, 5);
      if (camera && !active)
        p.fillRect(QRectF(box.left() + 5, box.top() + 6, 3, box.height() - 12), color);
      p.setPen(active ? QColor("#091927") : camera ? QColor("#e4f0f8") : color);
      p.drawText(box.translated(camera && !active ? 3 : 0, 0), Qt::AlignCenter, text);
      return true;
    };
    if (baselines)
      for (auto entry : data["pairs"].toArray())
      {
        const auto pair = entry.toArray();
        const auto mid = (markers[pair.at(0).toInt()] + markers[pair.at(1).toInt()]) * .5;
        occupied << QRectF(mid.x() - 5, mid.y() - 5, 10, 10);
      }
    if (arcMode != ArcsOff)
    {
      struct ArcLabels
      {
        QPolygonF anchors;
        QStringList degrees;
      };
      QList<ArcLabels> annotations;
      for (QJsonValue entry : data["cameras"].toArray())
      {
        const auto camera = entry.toObject();
        const int id = camera["slot"].toInt();
        if ((arcMode == SelectedCamera && selected != id) || !rect().contains(markers[id].toPoint()))
          continue;
        QStringList degrees;
        if (directionAngles)
          degrees = opticalAxisAngles(camera, 1);
        else
        {
          auto a = camera["angles"].toArray();
          for (int n = 0; n < 3; ++n)
            degrees << (a.at(n).isDouble() ? QStringList{"Hdg ", "Elev ", "Roll "}[n] +
                                                QString::number(a.at(n).toDouble(), 'f', 1) + "°"
                                          : QString());
        }
        annotations.append(ArcLabels{drawAxisArcs(p, camera, occupied), degrees});
      }
      // Place labels only after reserving the space used by every arc.
      if (axisAngles)
        for (const auto& item : annotations)
          for (int n = 0; n < item.anchors.size(); ++n)
            if (!item.degrees[n].isEmpty())
              tag(item.anchors[n], axisColors[n], item.degrees[n], -1);
    }
    if (baselines)
      for (auto entry : data["pairs"].toArray())
      {
        auto pair = entry.toArray();
        int a = pair.at(0).toInt(), b = pair.at(1).toInt();
        auto mid = (markers[a] + markers[b]) * .5;
        tag(mid, QColor("#c4d6e6"), fmt(pair.at(2).toDouble()) + " mm", -1);
      }
    if (labels)
      for (QJsonValue c : data["cameras"].toArray())
      {
        int id = c["slot"].toInt();
        auto color = c["enabled"].toBool() ? tint(id) : QColor("#a0aab7");
        tag(markers[id], color, QString("CSI %1").arg(id), id);
      }
    p.restore();
    drawReadout(p, footer);
  }
  void paintEvent(QPaintEvent*) override
  {
    QPainter p(this);
    QRadialGradient background(rect().center(), .7 * qMax(width(), height()));
    background.setColorAt(0, QColor("#192e40"));
    background.setColorAt(1, QColor("#0a1521"));
    p.fillRect(rect(), background);
    p.setRenderHint(QPainter::Antialiasing);
    markers.clear();
    tags.clear();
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
      viewShift = -readoutHeight() * .5 - qMin(width(), height()) * .04;
      p.setPen(QColor(117, 158, 189, 26));
      for (int i = -10; i <= 10; ++i)
      {
        p.drawLine(project({i * 20.f, -200, -19}), project({i * 20.f, 200, -19}));
        p.drawLine(project({-200, i * 20.f, -19}), project({200, i * 20.f, -19}));
      }
      if (platform)
      {
        body(p, {0, 0, -15}, {float(w * .78), 0, 0}, {0, float(h * .72), 0}, {0, 0, 2}, QColor("#30475b"));
        for (auto t : centers)
        {
          p.setPen(QPen(QColor("#486176"), 4, Qt::SolidLine, Qt::RoundCap));
          p.drawLine(project({0, 0, -13}), project({t.x(), t.y(), -13}));
          p.drawLine(project({t.x(), t.y(), -13}), project(t));
        }
      }
      if (baselines)
        for (auto a : data["pairs"].toArray())
        {
          auto pair = a.toArray();
          auto l = centers[pair.at(0).toInt()], r = centers[pair.at(1).toInt()];
          p.setPen(QPen(QColor("#a4b9ca"), 1.2, Qt::DashLine));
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
        p.drawLine(project(t), project(t + z * (fov ? range : float(extent * (id == selected ? .32 : .18)))));
        p.setPen(QPen(Qt::white, 2));
        p.drawLine(project(t), project(t - 12 * y));
        if (axes)
        {
          p.drawLine(project(t), project(t - 15 * y));
          p.drawText(project(t - 15 * y), "↑");
        }
        markers[id] = project(t);
      }
      auto imu = data["imu"].toObject();
      auto t = vec(imu["t"]) * 1000;
      body(p, t, axis(imu, 0) * 6, axis(imu, 1) * 6, axis(imu, 2) * 2, QColor("#90b070"));
      if (labels)
      {
        p.save();
        QFont font = p.font();
        font.setPixelSize(12);
        font.setWeight(QFont::DemiBold);
        p.setFont(font);
        p.setPen(QColor("#eff7e9"));
        p.drawText(project(t) + QPointF(-12, 22), "IMU");
        p.restore();
      }
      if (axes)
        for (int n = 0; n < 3; ++n)
        {
          const auto v = t + axis(imu, n) * (extent * .65);
          p.setPen(QPen(axisColors[n], 2));
          p.drawLine(project(t), project(v));
          p.drawText(project(v), QStringList{"X", "Y", "Z"}[n]);
        }
      annotate(p, project(t));
    }
    QFont caption = p.font();
    caption.setPixelSize(12);
    p.setFont(caption);
    p.setPen(QColor("#a5bbcc"));
    if (mode)
      p.drawText(16, 23, "Hover for azimuth, elevation and visibility");
    else
    {
      p.drawText(16, 23, data["imu"].toObject()["assumedBody"].toBool()
                            ? "IMU = body (assumed)   /   20 mm grid"
                            : "IMU RFU   /   20 mm grid");
      if (width() >= 555)
        for (int i = 0; i < 3; ++i)
        {
          p.setPen(axisColors[i]);
          const QStringList legend = directionAngles || arcMode == ArcsOff
                                         ? QStringList{"+X  Right", "+Y  Forward", "+Z  Up"}
                                         : QStringList{"Heading", "Elevation", "Roll"};
          p.drawText(width() - 265 + i * 90, 23, legend[i]);
        }
    }
  }
  void mousePressEvent(QMouseEvent* e) override
  {
    last = e->pos();
    if (!mode && last.y() < height() - readoutHeight())
      for (auto id : markers.keys())
        if (tags.value(id).contains(last) || QLineF(last, markers[id]).length() < 13)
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
  enum ArcMode { ArcsOff, SelectedCamera, AllCameras };
  ArcMode arcMode = SelectedCamera;
  bool directionAngles = false;
  bool offsets = true, angles = true, axisAngles = true;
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
    QString summary = "<b>Sky coverage</b><table width='100%' cellspacing='0' cellpadding='3'><tr>";
    for (int i = 0; i < 3; ++i)
      summary += QString("<td>≥%1 &nbsp; <b>%2%</b></td>").arg(i + 1).arg(fmt(100 * seen[i] / weight));
    summary += "</tr></table><table width='100%' cellspacing='0' cellpadding='3'>";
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
      summary += QString("<tr><td>CSI %1–%2</td><td>%3 mm</td><td>%4°</td>"
                         "<td align='right'>%5% overlap</td></tr>")
                     .arg(a)
                     .arg(b)
                     .arg(fmt(pair.at(2).toDouble()), fmt(pair.at(3).toDouble()),
                          fmt(100 * both / qMax(1.e-9, either)));
    }
    reset();
    return summary + "</table>";
  }
};
RigView::RigView(QWidget* parent) : QWidget(parent)
{
  setObjectName("rigView");
  setStyleSheet(R"(
    #rigView { background:#ffffff; }
    #rigView QLabel, #rigView QComboBox, #rigView QPushButton { color:#27465c; font-size:13px; }
    #rigView QPushButton, #rigView QComboBox { background:white; border:1px solid #cedbe3; border-radius:5px; padding:6px 12px; }
    #rigView QPushButton[hasMenu="true"] { padding-right:19px; }
    #rigView QPushButton:hover { background:#edf7f7; border-color:#7cb8b9; }
    #rigView QSlider::groove:horizontal { background:#dce6ec; height:4px; border-radius:2px; }
    #rigView QSlider::handle:horizontal { background:#087e80; width:12px; margin:-4px 0; border-radius:6px; }
    #rigView QSlider::sub-page:horizontal { background:#087e80; }
    #rigView QSplitter::handle { background:#e1e9ef; }
    #rigInspector { background:#f5f8fa; }
    #rigInspector QLabel { font-size:13px; color:#365167; }
    #rigInspector QTableWidget, #rigInspector QTextBrowser {
      background:white; color:#1b3549; border:1px solid #dde7ed; font-size:13px;
      selection-background-color:#d6f1ef; selection-color:#075e61;
    }
    #rigView QPushButton::menu-indicator { subcontrol-position:right center; right:5px; }
    #rigInspector QHeaderView::section { font-size:12px; background:#e8eff4; color:#50697b; border:none; padding:6px 1px; font-weight:500; }
    #rigInspector QTableWidget::item { border-bottom:1px solid #eef3f6; }
    #rigInspector QTextBrowser { padding:6px; }
    #rigView QLabel#rigHints { color:#5e7889; font-size:12px; padding:3px; }
  )");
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
                                                {"Mount angles", &scene->angles},
                                                {"Angle values", &scene->axisAngles},
                                                {"IMU offsets", &scene->offsets},
                                                {"Fill", &scene->fillCone},
                                                {"IMU axes", &scene->axes},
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
  auto* arcMenu = layers->addMenu("Angle arcs");
  auto* group = new QActionGroup(arcMenu);
  for (auto choice : {Scene::ArcsOff, Scene::SelectedCamera, Scene::AllCameras})
  {
    auto* action = arcMenu->addAction(QStringList{"Off", "Selected camera", "All cameras"}[choice]);
    group->addAction(action);
    action->setCheckable(true);
    action->setChecked(choice == scene->arcMode);
    connect(action, &QAction::triggered, this, [=] {
      scene->arcMode = choice;
      scene->update();
    });
  }
  arcMenu->addSeparator();
  auto* reference = new QActionGroup(arcMenu);
  for (bool direction : {false, true})
  {
    auto* action = arcMenu->addAction(direction ? "Optical axis to IMU X/Y/Z" : "IMU heading / elevation / roll");
    reference->addAction(action);
    action->setCheckable(true);
    action->setChecked(direction == scene->directionAngles);
    connect(action, &QAction::triggered, this, [=] {
      scene->directionAngles = direction;
      scene->update();
    });
  }
  auto* length = new QSlider(Qt::Horizontal);
  length->setRange(0, 100);
  auto* distance = new QLabel("Auto");
  bar->addStretch();
  length->setMaximumWidth(210);
  distance->setMinimumWidth(64);
  bar->addWidget(new QLabel("FOV range"));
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
  side->setObjectName("rigInspector");
  auto* v = new QVBoxLayout(side);
  v->setSpacing(10);
  v->setContentsMargins(12, 12, 12, 12);
  split->addWidget(side);
  stats = new QLabel;
  stats->setWordWrap(true);
  v->addWidget(stats);
  v->addWidget(new QLabel("<b>Mount angles in IMU frame</b>"));
  table = grid({"CSI", "Heading °", "Elev. °", "Roll °"});
  table->horizontalHeaderItem(1)->setToolTip("Optical axis heading from IMU +Y toward +X");
  table->horizontalHeaderItem(2)->setToolTip("Optical axis elevation above IMU XY, positive toward +Z");
  table->horizontalHeaderItem(3)->setToolTip("Image top tilt about the optical axis from projected IMU +Z");
  table->setShowGrid(false);
  table->horizontalHeader()->setHighlightSections(false);
  table->verticalHeader()->setDefaultSectionSize(32);
  v->addWidget(table);
  details = new QTextBrowser;
  v->addWidget(details, 2);
  split->setStretchFactor(0, 1);
  split->setStretchFactor(1, 0);
  split->setSizes({780, 375});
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
            auto field = [](QString name, QString value) {
              return "<tr><td style='color:#607588'>" + name.toHtmlEscaped() +
                     "</td><td align='right'>" + value.toHtmlEscaped() + "</td></tr>";
            };
            auto heading = [](QString title) {
              return "<p style='margin-top:12px; margin-bottom:4px; color:#006f71'><b>" +
                     title.toHtmlEscaped() + "</b></p><table width='100%' cellspacing='0' cellpadding='3'>";
            };
            auto matrix = [](QJsonObject obj) {
              QString html = "</table><table width='100%' bgcolor='#eff4f7' cellpadding='4' cellspacing='0'>";
              for (auto r : obj["R"].toArray())
              {
                html += "<tr>";
                for (auto x : r.toArray())
                  html += "<td align='right'>" + QString::number(x.toDouble(), 'f', 7) + "</td>";
                html += "</tr>";
              }
              return html + "</table>";
            };
            QString text = heading(QString("CSI %1   /   %2").arg(scene->selected).arg(cam["model"].toString()));
            text += field("Resolution", values(cam["size"], 1, 0).replace("   ", " × "));
            text += field(cam["enabled"].toBool() ? "Enabled" : "Disabled",
                          cam["estimator"].toBool() ? "In estimator" : "Excluded");
            text += field("FOV H / V / D (°)", values(cam["fov"]));
            text += "</table>";
            if (!cam["notes"].toString().isEmpty())
              text += "<p>" + cam["notes"].toString().toHtmlEscaped() + "</p>";
            auto relative = cam["T_I_C"].toObject();
            if (!relative.isEmpty())
            {
              text += heading("Camera in IMU   /   T_I_C");
              text += field("Distance", fmt(vec(relative["t"]).length() * 1000) + " mm");
              text += field("XYZ (mm)", values(relative["t"], 1000, 3));
              text += field("Raw Euler XYZ (°)", values(relative["euler"])) + matrix(relative);
            }
            text += heading("Directions in IMU frame");
            text += field("Optical axis", opticalAxisAngles(cam, 2).join("  "));
            for (auto v : {axis(relative, 2), -axis(relative, 1)})
              text += field(v == axis(relative, 2) ? "Forward" : "Image top",
                            values(QJsonArray{v.x(), v.y(), v.z()}, 1, 4));
            text += "</table>";
            for (auto p : scene->data["pairs"].toArray())
            {
              auto a = p.toArray();
              int l = a.at(0).toInt(), r = a.at(1).toInt();
              if (scene->selected == l || scene->selected == r)
              {
                text += heading(QString("CSI %1 in CSI %2").arg(r).arg(l));
                text += field("Baseline", fmt(a.at(2).toDouble()) + " mm");
                text += field("Axis separation", fmt(a.at(3).toDouble()) + "°");
                text += field("Centre (mm)", values(a.at(4), 1000, 3));
                text += field("Rotation XYZ (°)", values(a.at(5))) + "</table>";
              }
            }
            for (bool imu : {false, true})
            {
              auto obj = imu ? scene->data["imu"].toObject() : cam;
              text += heading(imu ? "IMU in body   /   T_B_I" : "Camera in body   /   T_B_C");
              text += field("Centre (mm)", values(obj["t"], 1000, 3));
              text += field("Rotation XYZ (°)", values(obj["euler"])) + matrix(obj);
              if (abs(axis(obj, 0).z()) > .99999999)
                text += "<p>Check Euler singularity</p>";
              if (obj["body"].toBool())
                text += "<p>IMU frame coincides with B</p>";
            }
            text += heading("Calibration parameters");
            text += field("Euler order", "Rz · Ry · Rx") + "</table>";
            text += "<p>Intrinsics<br>" + values(cam["intrinsics"], 1, 4) + "</p>";
            text += "<p>Distortion<br>" + values(cam["coeffs"], 1, 7) + "</p>";
            details->setHtml(text);
            details->verticalScrollBar()->setValue(0);
          });
  scene->pick = [this](int id)
  {
    for (int i = 0; i < table->rowCount(); ++i)
      if (table->item(i, 0)->text().toInt() == id)
        table->setCurrentCell(i, 0);
  };
  auto* hint = new QLabel("Drag to orbit     ·     Right drag to pan     ·     Scroll to zoom     ·     Click a camera to inspect");
  hint->setObjectName("rigHints");
  hint->setWordWrap(true);
  layout->addWidget(hint);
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
    for (int col = 0; col < line.size(); ++col)
      table->item(table->rowCount() - 1, col)->setTextAlignment(Qt::AlignCenter);
    table->item(table->rowCount() - 1, 0)->setForeground(tint(e["slot"].toInt()).darker(165));
  }
  table->setMaximumHeight(table->horizontalHeader()->sizeHint().height() +
                          table->rowCount() * table->verticalHeader()->defaultSectionSize() + 4);
  if (table->rowCount())
    table->setCurrentCell(0, 0);
}
} // namespace calibration
