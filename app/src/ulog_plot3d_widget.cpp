#include "ulog_plot3d_widget.h"
#include "screen_scaling.h"

#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
constexpr double kPi = 3.14159265358979323846;
// Above this the perspective divide blows up; the camera sits at 3.0 in
// unit-cube coordinates, so a point almost never gets near it.
constexpr double kMinDepth = 0.05;
// Beyond this the view costs more than it shows. A flight log holds
// hundreds of thousands of samples and the shape they trace is the same
// at a fraction of them.
constexpr int kMaxDrawnPoints = 30000;
// Quantising the time ramp lets consecutive samples share a pen.
constexpr int kColourBands = 24;

QColor timeColour(double fraction)
{
  fraction = std::max(0.0, std::min(1.0, fraction));
  // 210 deg (blue) at the start of the log to 0 deg (red) at the end.
  return QColor::fromHsvF((210.0 - 210.0 * fraction) / 360.0, 0.80, 1.0);
}

// Just the field, for the labels drawn out at the arrow tips: a full
// "topic/field" is wider than the plot and the legend carries it anyway.
QString shortLabel(const QString& name)
{
  const int slash = name.lastIndexOf('/');
  return slash >= 0 ? name.mid(slash + 1) : name;
}
}  // namespace

ULog3DPlotWidget::ULog3DPlotWidget(QWidget* parent) : QWidget(parent)
{
  setMinimumSize(ScreenScaling::scaled(320), ScreenScaling::scaled(260));
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  setAttribute(Qt::WA_OpaquePaintEvent, true);
  setFocusPolicy(Qt::StrongFocus);
}

void ULog3DPlotWidget::setSeries(const QVector<ULog3DPoint>& points, const QString& xLabel, const QString& yLabel,
                                 const QString& zLabel)
{
  _points = points;
  _placeholder = QStringLiteral("No data.");
  _xLabel = xLabel;
  _yLabel = yLabel;
  _zLabel = zLabel;
  recomputeBounds();
  update();
}

void ULog3DPlotWidget::clear()
{
  _points.clear();
  recomputeBounds();
  update();
}

void ULog3DPlotWidget::setPlaceholder(const QString& text)
{
  _placeholder = text.isEmpty() ? QStringLiteral("No data.") : text;
  update();
}

void ULog3DPlotWidget::setStyle(Style style)
{
  _style = style;
  update();
}

void ULog3DPlotWidget::setEqualAxes(bool equal)
{
  _equalAxes = equal;
  update();
}

void ULog3DPlotWidget::setColorByTime(bool byTime)
{
  _colorByTime = byTime;
  update();
}

namespace
{
// The camera angles for each StandardView, in the order of the enum. Yaw
// turns the data about Z; pitch lifts the camera above the horizon, so
// +90 is straight down.
struct StandardViewSpec
{
  double yaw;
  double pitch;
  ULog3DPlotWidget::Projection projection;
};

// The true isometric elevation: atan(1/sqrt(2)). At this angle, and only
// at this angle, the three axes project 120 degrees apart and are all
// foreshortened by the same factor - which is what lets a length be
// measured off an isometric drawing whichever axis it runs along.
const double kIsometricPitch = std::atan(1.0 / std::sqrt(2.0)) * 180.0 / kPi;  // 35.264...

const StandardViewSpec kStandardViews[] = {
  { 0.0, 0.0, ULog3DPlotWidget::Projection::Orthographic },        // Front  - from -Y
  { 180.0, 0.0, ULog3DPlotWidget::Projection::Orthographic },      // Rear   - from +Y
  { 270.0, 0.0, ULog3DPlotWidget::Projection::Orthographic },      // Left   - from -X
  { 90.0, 0.0, ULog3DPlotWidget::Projection::Orthographic },       // Right  - from +X
  { 0.0, 90.0, ULog3DPlotWidget::Projection::Orthographic },       // Top    - straight down
  { 0.0, -90.0, ULog3DPlotWidget::Projection::Orthographic },      // Bottom - straight up
  { 45.0, kIsometricPitch, ULog3DPlotWidget::Projection::Orthographic },  // Isometric
  { 35.0, 22.0, ULog3DPlotWidget::Projection::Perspective },       // Perspective
  { 0.0, 0.0, ULog3DPlotWidget::Projection::Oblique },             // Oblique - front face true
};
constexpr int kStandardViewCount = static_cast<int>(sizeof(kStandardViews) / sizeof(kStandardViews[0]));

// Cabinet oblique: the receding axis is drawn at 45 degrees and at half
// scale. At full scale (a cavalier oblique) the depth reads as longer
// than the width, which is the distortion the halving exists to fix.
constexpr double kObliqueAngleDeg = 45.0;
constexpr double kObliqueDepthRatio = 0.5;
}  // namespace

QString ULog3DPlotWidget::standardViewName(StandardView view)
{
  switch (view)
  {
    case FrontView: return "Front";
    case RearView: return "Rear";
    case LeftView: return "Left";
    case RightView: return "Right";
    case TopView: return "Top (Bird's-eye)";
    case BottomView: return "Bottom";
    case IsometricView: return "Isometric";
    case PerspectiveView: return "Perspective";
    case ObliqueView: return "Oblique";
  }
  return "Perspective";
}

void ULog3DPlotWidget::setStandardView(StandardView view)
{
  const int index = std::max(0, std::min(kStandardViewCount - 1, static_cast<int>(view)));
  _yawDeg = kStandardViews[index].yaw;
  _pitchDeg = kStandardViews[index].pitch;
  _projection = kStandardViews[index].projection;
  update();
  emit orientationChanged();
}

int ULog3DPlotWidget::currentStandardView() const
{
  for (int i = 0; i < kStandardViewCount; ++i)
  {
    // The projection is part of the view's identity, not a detail of it:
    // the oblique view sits at the same yaw and pitch as the front view
    // and looks nothing like it, and an isometric orbited to by hand is
    // still a perspective picture.
    if (_projection != kStandardViews[i].projection)
    {
      continue;
    }
    if (_projection == Projection::Oblique)
    {
      return i;  // the shear is fixed - there is no orbiting it
    }
    // Yaw wraps, so 0 and 360 are the same view: fold the difference into
    // [-180, 180] before comparing.
    const double yawDelta = std::abs(std::fmod(_yawDeg - kStandardViews[i].yaw + 540.0, 360.0) - 180.0);
    if (yawDelta > 0.1)
    {
      continue;
    }
    if (std::abs(_pitchDeg - kStandardViews[i].pitch) > 0.1)
    {
      continue;
    }
    return i;
  }
  return -1;
}

void ULog3DPlotWidget::resetView()
{
  _zoom = 1.0;
  _pan = QPointF(0, 0);
  setStandardView(PerspectiveView);
}

void ULog3DPlotWidget::recomputeBounds()
{
  for (int axis = 0; axis < 3; ++axis)
  {
    _min[axis] = std::numeric_limits<double>::max();
    _max[axis] = std::numeric_limits<double>::lowest();
  }
  _tMin = std::numeric_limits<double>::max();
  _tMax = std::numeric_limits<double>::lowest();

  for (const ULog3DPoint& p : _points)
  {
    const double v[3] = { p.x, p.y, p.z };
    if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2]))
    {
      continue;
    }
    for (int axis = 0; axis < 3; ++axis)
    {
      _min[axis] = std::min(_min[axis], v[axis]);
      _max[axis] = std::max(_max[axis], v[axis]);
    }
    _tMin = std::min(_tMin, p.t);
    _tMax = std::max(_tMax, p.t);
  }

  for (int axis = 0; axis < 3; ++axis)
  {
    if (_min[axis] > _max[axis])  // no finite samples at all
    {
      _min[axis] = 0.0;
      _max[axis] = 1.0;
    }
  }
  if (_tMin > _tMax)
  {
    _tMin = 0.0;
    _tMax = 1.0;
  }

  updateStride();
}

void ULog3DPlotWidget::updateStride()
{
  // QVector::size() is int under Qt 5 and qsizetype under Qt 6, and
  // std::max cannot deduce one type from an int and a qsizetype - hence
  // the explicit width here rather than a bare literal.
  const int total = static_cast<int>(_points.size());
  _stride = std::max(1, (total + kMaxDrawnPoints - 1) / kMaxDrawnPoints);
  _drawnPoints = (total == 0) ? 0 : (total + _stride - 1) / _stride;
}

void ULog3DPlotWidget::appendPoint(const ULog3DPoint& point, int maxPoints)
{
  _points.append(point);
  _placeholder = QStringLiteral("No data.");

  bool trimmed = false;
  if (maxPoints > 0 && _points.size() > maxPoints + maxPoints / 8)
  {
    // Trimmed in blocks rather than one sample at a time: dropping the
    // front of a vector shifts everything behind it, and doing that on
    // every sample is the one way to make a live feed expensive.
    _points.remove(0, static_cast<int>(_points.size()) - maxPoints);
    trimmed = true;
  }

  if (trimmed)
  {
    // The samples that held the extremes may be the ones just dropped.
    recomputeBounds();
  }
  else if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z))
  {
    // Widen the box to fit the new sample. Cheaper than a full pass, and
    // the same answer while nothing is being removed.
    const double v[3] = { point.x, point.y, point.z };
    for (int axis = 0; axis < 3; ++axis)
    {
      if (_points.size() == 1)
      {
        _min[axis] = _max[axis] = v[axis];
      }
      else
      {
        _min[axis] = std::min(_min[axis], v[axis]);
        _max[axis] = std::max(_max[axis], v[axis]);
      }
    }
    if (_points.size() == 1)
    {
      _tMin = _tMax = point.t;
    }
    else
    {
      _tMin = std::min(_tMin, point.t);
      _tMax = std::max(_tMax, point.t);
    }
    updateStride();
  }
  else
  {
    updateStride();
  }

  update();
}

void ULog3DPlotWidget::normalise(const ULog3DPoint& p, double* x, double* y, double* z) const
{
  const double v[3] = { p.x, p.y, p.z };
  double out[3] = { 0.0, 0.0, 0.0 };

  if (_equalAxes)
  {
    // One scale for all three, taken from the widest axis, so the shape
    // of the data is preserved: a magnetometer sphere stays round.
    double span = 0.0;
    for (int axis = 0; axis < 3; ++axis)
    {
      span = std::max(span, _max[axis] - _min[axis]);
    }
    span = std::max(span, 1e-12);
    for (int axis = 0; axis < 3; ++axis)
    {
      const double centre = (_min[axis] + _max[axis]) / 2.0;
      out[axis] = (v[axis] - centre) / span;
    }
  }
  else
  {
    for (int axis = 0; axis < 3; ++axis)
    {
      const double span = std::max(_max[axis] - _min[axis], 1e-12);
      const double centre = (_min[axis] + _max[axis]) / 2.0;
      out[axis] = (v[axis] - centre) / span;
    }
  }

  *x = out[0];
  *y = out[1];
  *z = out[2];
}

bool ULog3DPlotWidget::Camera::project(double x, double y, double z, QPointF* out, double* depth) const
{
  if (oblique)
  {
    // Not a rotation at all. The front face is left exactly as the front
    // view draws it - X across, Z up, both true - and the depth axis is
    // pushed off behind it at a fixed angle instead of being turned into
    // the picture. That is what an oblique projection is for: one face
    // stays measurable while the solid still reads as a solid.
    const double across = x + obliqueDx * y;
    const double up = z + obliqueDy * y;
    // Only the box's near/far shading reads this, and depth here is just
    // how far back along the sheared axis a point sits.
    *depth = distance + y;
    *out = QPointF(screenCentre.x() + pan.x() + obliqueScale * across,
                   screenCentre.y() + pan.y() - obliqueScale * up);
    return true;
  }

  // Yaw about the vertical (Z) axis, then pitch the whole thing back, so
  // dragging sideways spins the data and dragging up looks down on it.
  const double xr = x * cosYaw + y * sinYaw;
  const double yr = -x * sinYaw + y * cosYaw;

  const double forward = yr * cosPitch - z * sinPitch;
  const double up = yr * sinPitch + z * cosPitch;

  const double d = forward + distance;
  *depth = d;
  if (d < kMinDepth)
  {
    return false;
  }
  *out = QPointF(screenCentre.x() + pan.x() + focal * xr / d, screenCentre.y() + pan.y() - focal * up / d);
  return true;
}

ULog3DPlotWidget::Camera ULog3DPlotWidget::camera() const
{
  Camera cam;
  const double yaw = _yawDeg * kPi / 180.0;
  const double pitch = _pitchDeg * kPi / 180.0;
  cam.sinYaw = std::sin(yaw);
  cam.cosYaw = std::cos(yaw);
  cam.sinPitch = std::sin(pitch);
  cam.cosPitch = std::cos(pitch);
  // At distance 3 a unit cube fills a little over a third of the view;
  // the factor puts it comfortably inside the widget at zoom 1.
  cam.distance = 3.0;
  cam.focal = std::min(width(), height()) * 1.55 * _zoom;
  if (_projection == Projection::Orthographic)
  {
    // Same projected size (the scale is focal/distance), but with the
    // camera so far back that the depth spread no longer changes it - a
    // sight view has to be a flat projection to be worth having, and an
    // isometric is only isometric without convergence.
    constexpr double kOrthoPullback = 40.0;
    cam.distance *= kOrthoPullback;
    cam.focal *= kOrthoPullback;
  }
  else if (_projection == Projection::Oblique)
  {
    const double angle = kObliqueAngleDeg * kPi / 180.0;
    cam.oblique = true;
    cam.obliqueDx = kObliqueDepthRatio * std::cos(angle);
    cam.obliqueDy = kObliqueDepthRatio * std::sin(angle);
    // The same on-screen size as everything else: the perspective path's
    // scale at the centre of the data is focal/distance.
    cam.obliqueScale = cam.focal / cam.distance;
  }
  cam.screenCentre = QPointF(width() / 2.0, height() / 2.0);
  cam.pan = _pan;
  return cam;
}

QString ULog3DPlotWidget::formatValue(double v)
{
  const double magnitude = std::abs(v);
  if (magnitude != 0.0 && (magnitude < 0.01 || magnitude >= 100000.0))
  {
    return QString::number(v, 'g', 3);
  }
  return QString::number(v, 'f', magnitude < 10.0 ? 3 : 1);
}

// Wireframe of the data's bounding box: without it there is no telling
// where the origin is or how the shape is oriented once it has been spun.
void ULog3DPlotWidget::paintBox(QPainter& painter, const Camera& cam)
{
  // Corners of the box that holds the normalised data.
  double lo[3];
  double hi[3];
  {
    ULog3DPoint loPoint{ _min[0], _min[1], _min[2], 0.0 };
    ULog3DPoint hiPoint{ _max[0], _max[1], _max[2], 0.0 };
    normalise(loPoint, &lo[0], &lo[1], &lo[2]);
    normalise(hiPoint, &hi[0], &hi[1], &hi[2]);
  }

  QPointF corner[8];
  double depth[8];
  bool ok[8];
  for (int i = 0; i < 8; ++i)
  {
    const double x = (i & 1) ? hi[0] : lo[0];
    const double y = (i & 2) ? hi[1] : lo[1];
    const double z = (i & 4) ? hi[2] : lo[2];
    ok[i] = cam.project(x, y, z, &corner[i], &depth[i]);
  }

  static const int edges[12][2] = { { 0, 1 }, { 2, 3 }, { 4, 5 }, { 6, 7 }, { 0, 2 }, { 1, 3 },
                                    { 4, 6 }, { 5, 7 }, { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 } };
  // Far edges dimmer than near ones - the cheapest depth cue there is,
  // and enough to stop the box reading as a flat hexagon.
  double near = std::numeric_limits<double>::max();
  double far = std::numeric_limits<double>::lowest();
  for (int i = 0; i < 8; ++i)
  {
    if (ok[i])
    {
      near = std::min(near, depth[i]);
      far = std::max(far, depth[i]);
    }
  }
  const double span = std::max(1e-9, far - near);

  for (const auto& edge : edges)
  {
    if (!ok[edge[0]] || !ok[edge[1]])
    {
      continue;
    }
    const double mid = (depth[edge[0]] + depth[edge[1]]) / 2.0;
    const int alpha = static_cast<int>(120 - 70 * (mid - near) / span);
    painter.setPen(QPen(QColor(0xff, 0xff, 0xff, std::max(30, alpha)), 1.0));
    painter.drawLine(corner[edge[0]], corner[edge[1]]);
  }

}

// Drawn after the data and the axes rather than with the box: the corner
// is exactly where three edges, an axis arrow and usually some data all
// meet, and a readout with anything through it is not a readout.
void ULog3DPlotWidget::paintBoxLabels(QPainter& painter, const Camera& cam)
{
  double lo[3];
  double hi[3];
  {
    ULog3DPoint loPoint{ _min[0], _min[1], _min[2], 0.0 };
    ULog3DPoint hiPoint{ _max[0], _max[1], _max[2], 0.0 };
    normalise(loPoint, &lo[0], &lo[1], &lo[2]);
    normalise(hiPoint, &hi[0], &hi[1], &hi[2]);
  }

  QPointF loCorner;
  QPointF hiCorner;
  double depth = 0.0;
  const bool loOk = cam.project(lo[0], lo[1], lo[2], &loCorner, &depth);
  const bool hiOk = cam.project(hi[0], hi[1], hi[2], &hiCorner, &depth);

  const QFontMetrics metrics(painter.font());
  const auto drawCornerLabel = [&](const QPointF& at, const QString& text, bool below) {
    QRectF plate(0, 0, metrics.horizontalAdvance(text) + 10.0, metrics.height() + 2.0);
    plate.moveTo(at.x() + 4.0, below ? at.y() + 3.0 : at.y() - plate.height() - 3.0);
    plate.moveLeft(std::max(2.0, std::min(plate.left(), width() - plate.width() - 2.0)));
    plate.moveTop(std::max(2.0, std::min(plate.top(), height() - 20.0 - plate.height())));

    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0, 0, 0, 150));
    painter.drawRoundedRect(plate, 3, 3);
    painter.setPen(QColor(0xa8, 0xb1, 0xc0));
    painter.drawText(plate, Qt::AlignCenter, text);
  };

  if (loOk)
  {
    drawCornerLabel(loCorner,
                    QString("(%1, %2, %3)").arg(formatValue(_min[0]), formatValue(_min[1]), formatValue(_min[2])),
                    /*below=*/true);
  }
  if (hiOk)
  {
    drawCornerLabel(hiCorner,
                    QString("(%1, %2, %3)").arg(formatValue(_max[0]), formatValue(_max[1]), formatValue(_max[2])),
                    /*below=*/false);
  }
}

void ULog3DPlotWidget::paintAxes(QPainter& painter, const Camera& cam)
{
  // Arrows from the centre of the box, one per axis, in the usual
  // X=red / Y=green / Z=blue convention.
  const double length = 0.62;
  const QColor colours[3] = { QColor(0xff, 0x6b, 0x5e), QColor(0x62, 0xd2, 0x6f), QColor(0x62, 0xa8, 0xff) };
  const QString* labels[3] = { &_xLabel, &_yLabel, &_zLabel };

  QPointF origin;
  double originDepth = 0.0;
  if (!cam.project(0.0, 0.0, 0.0, &origin, &originDepth))
  {
    return;
  }

  for (int axis = 0; axis < 3; ++axis)
  {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    (axis == 0 ? x : axis == 1 ? y : z) = length;

    QPointF tip;
    double depth = 0.0;
    if (!cam.project(x, y, z, &tip, &depth))
    {
      continue;
    }
    painter.setPen(QPen(colours[axis], 1.6));
    painter.drawLine(origin, tip);

    // Arrow head, pointing along the projected direction.
    QPointF direction = tip - origin;
    const double norm = std::hypot(direction.x(), direction.y());
    if (norm > 1e-6)
    {
      direction /= norm;
      const QPointF side(-direction.y(), direction.x());
      QPolygonF head;
      head << tip << (tip - direction * 9.0 + side * 3.5) << (tip - direction * 9.0 - side * 3.5);
      painter.setBrush(colours[axis]);
      painter.setPen(Qt::NoPen);
      painter.drawPolygon(head);
    }

    // Kept short and pulled back inside the widget - out at the tip of an
    // arrow there is no room for a full "topic/field", and half a name
    // hanging off the edge is worse than none.
    const QFontMetrics metrics(painter.font());
    const QString text = metrics.elidedText(shortLabel(*labels[axis]), Qt::ElideRight, 150);
    const double textWidth = metrics.horizontalAdvance(text);
    QPointF at = tip + QPointF(6, -2);
    at.setX(std::max(4.0, std::min(at.x(), width() - textWidth - 4.0)));
    at.setY(std::max(metrics.ascent() + 2.0, std::min(at.y(), height() - 22.0)));

    painter.setPen(colours[axis]);
    painter.drawText(at, text);
  }
}

void ULog3DPlotWidget::paintData(QPainter& painter, const Camera& cam)
{
  if (_points.isEmpty())
  {
    return;
  }

  const double tSpan = std::max(1e-9, _tMax - _tMin);
  const bool drawLine = (_style == Line || _style == PointsAndLine);
  const bool drawPoints = (_style == Points || _style == PointsAndLine);

  // Project once, draw twice: the line and the dots share the result.
  QVector<QPointF> screen;
  QVector<int> band;  // colour band, or -1 for a point behind the camera
  screen.reserve(_drawnPoints);
  band.reserve(_drawnPoints);

  for (int i = 0; i < _points.size(); i += _stride)
  {
    const ULog3DPoint& p = _points[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
    {
      screen.append(QPointF());
      band.append(-1);
      continue;
    }
    double nx = 0.0;
    double ny = 0.0;
    double nz = 0.0;
    normalise(p, &nx, &ny, &nz);

    QPointF projectedPoint;
    double depth = 0.0;
    if (!cam.project(nx, ny, nz, &projectedPoint, &depth))
    {
      screen.append(QPointF());
      band.append(-1);
      continue;
    }
    screen.append(projectedPoint);
    if (_colorByTime)
    {
      const double fraction = (p.t - _tMin) / tSpan;
      band.append(std::max(0, std::min(kColourBands - 1, static_cast<int>(fraction * kColourBands))));
    }
    else
    {
      band.append(0);
    }
  }

  const auto bandColour = [this](int index) {
    return _colorByTime ? timeColour((index + 0.5) / kColourBands) : QColor(0x4d, 0xc3, 0xff);
  };

  if (drawLine)
  {
    // Runs of one colour are drawn as a single polyline; a per-segment
    // pen change on a hundred thousand samples is what would make this
    // crawl while the view is being dragged.
    painter.setRenderHint(QPainter::Antialiasing, true);
    QPolygonF run;
    int runBand = -1;
    for (int i = 0; i < screen.size(); ++i)
    {
      const bool broken = band[i] < 0 || (runBand >= 0 && band[i] != runBand);
      if (broken && run.size() > 1)
      {
        painter.drawPolyline(run);
      }
      if (band[i] < 0)
      {
        run.clear();
        runBand = -1;
        continue;
      }
      if (broken)
      {
        const QPointF joint = run.isEmpty() ? screen[i] : run.last();
        run.clear();
        run << joint;
      }
      if (band[i] != runBand)
      {
        painter.setPen(QPen(bandColour(band[i]), 1.3));
        runBand = band[i];
      }
      run << screen[i];
    }
    if (run.size() > 1)
    {
      painter.drawPolyline(run);
    }
  }

  if (drawPoints)
  {
    // Bucketed by colour so the whole cloud is at most a couple of dozen
    // drawPoints() calls.
    painter.setRenderHint(QPainter::Antialiasing, false);
    QVector<QVector<QPointF>> buckets(_colorByTime ? kColourBands : 1);
    for (int i = 0; i < screen.size(); ++i)
    {
      if (band[i] >= 0)
      {
        buckets[band[i]].append(screen[i]);
      }
    }
    const qreal dotSize = _drawnPoints > 8000 ? 1.6 : 2.4;
    for (int b = 0; b < buckets.size(); ++b)
    {
      if (buckets[b].isEmpty())
      {
        continue;
      }
      painter.setPen(QPen(bandColour(b), dotSize, Qt::SolidLine, Qt::RoundCap));
      painter.drawPoints(buckets[b].constData(), static_cast<int>(buckets[b].size()));
    }
  }
}

void ULog3DPlotWidget::paintLegend(QPainter& painter)
{
  painter.setRenderHint(QPainter::Antialiasing, false);

  QStringList lines;
  lines << QString("X  %1").arg(_xLabel);
  lines << QString("Y  %1").arg(_yLabel);
  lines << QString("Z  %1").arg(_zLabel);

  const QFontMetrics metrics(painter.font());
  // The legend carries the full names, so it is the one place they have
  // to fit; anything wider than the widget is elided rather than clipped.
  const int maxTextWidth = std::max(60, width() - 60);
  int textWidth = 0;
  for (QString& line : lines)
  {
    line = metrics.elidedText(line, Qt::ElideMiddle, maxTextWidth);
    textWidth = std::max(textWidth, metrics.horizontalAdvance(line));
  }

  const int lineHeight = metrics.height() + 2;
  const QRectF box(8, 8, textWidth + 26, lines.size() * lineHeight + 8);
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor(0, 0, 0, 140));
  painter.drawRoundedRect(box, 4, 4);

  const QColor colours[3] = { QColor(0xff, 0x6b, 0x5e), QColor(0x62, 0xd2, 0x6f), QColor(0x62, 0xa8, 0xff) };
  for (int i = 0; i < lines.size(); ++i)
  {
    const double y = box.top() + 4 + i * lineHeight;
    painter.setPen(Qt::NoPen);
    painter.setBrush(colours[i]);
    painter.drawRect(QRectF(box.left() + 7, y + lineHeight / 2.0 - 3, 8, 6));
    painter.setPen(QColor(0xe6, 0xe9, 0xef));
    painter.drawText(QRectF(box.left() + 21, y, box.width() - 24, lineHeight), Qt::AlignVCenter | Qt::AlignLeft,
                     lines[i]);
  }

  // Status strip: what is drawn, and how to drive it.
  QString info = QString("%1 samples").arg(_points.size());
  if (_stride > 1)
  {
    info += QString(" (every %1%2 drawn)").arg(_stride).arg(_stride == 2 ? "nd" : _stride == 3 ? "rd" : "th");
  }
  if (_colorByTime && _tMax > _tMin)
  {
    info += QString("  |  %1-%2 s, blue to red").arg(_tMin, 0, 'f', 1).arg(_tMax, 0, 'f', 1);
  }
  const int standard = currentStandardView();
  if (standard >= 0)
  {
    // The projection is named alongside the view, since "front" and
    // "oblique" sit at the same angles and only the projection tells
    // them apart - and since whether a length on screen is true depends
    // on it.
    QString projection;
    switch (_projection)
    {
      case Projection::Orthographic: projection = ", orthographic"; break;
      case Projection::Oblique: projection = ", cabinet oblique"; break;
      case Projection::Perspective: break;
    }
    info += QString("  |  %1 view%2")
                .arg(standardViewName(static_cast<StandardView>(standard)).toLower())
                .arg(projection);
  }
  else
  {
    info += QString("  |  yaw %1%3  pitch %2%3")
                .arg(_yawDeg, 0, 'f', 0)
                .arg(_pitchDeg, 0, 'f', 0)
                .arg(QChar(ushort(0x00B0)));
  }
  info += "  |  drag: orbit  right-drag: move  wheel: zoom";

  const QRect strip(0, height() - 18, width(), 18);
  painter.fillRect(strip, QColor(0, 0, 0, 140));
  painter.setPen(QColor(0xd8, 0xdc, 0xe4));
  const QRect textRect = strip.adjusted(6, 0, -6, 0);
  painter.drawText(textRect, Qt::AlignVCenter | Qt::AlignLeft,
                   metrics.elidedText(info, Qt::ElideRight, textRect.width()));
}

void ULog3DPlotWidget::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  QLinearGradient background(QPointF(0, 0), QPointF(0, height()));
  background.setColorAt(0.0, QColor(0x16, 0x1a, 0x21));
  background.setColorAt(1.0, QColor(0x0e, 0x10, 0x15));
  painter.fillRect(rect(), background);

  if (_points.isEmpty())
  {
    painter.setPen(palette().color(QPalette::PlaceholderText));
    painter.drawText(rect().adjusted(16, 16, -16, -16), Qt::AlignCenter | Qt::TextWordWrap, _placeholder);
    return;
  }

  const Camera cam = camera();
  painter.setRenderHint(QPainter::Antialiasing, true);
  paintBox(painter, cam);
  paintData(painter, cam);
  // Axes on top of the cloud: they are the reference, and losing them
  // inside a dense sphere defeats the point of having them.
  painter.setRenderHint(QPainter::Antialiasing, true);
  paintAxes(painter, cam);
  paintBoxLabels(painter, cam);
  paintLegend(painter);
}

void ULog3DPlotWidget::mousePressEvent(QMouseEvent* event)
{
  _dragStart = event->pos();
  _dragYaw = _yawDeg;
  _dragPitch = _pitchDeg;
  _dragPan = _pan;

  if (event->button() == Qt::LeftButton)
  {
    _orbiting = true;
    setCursor(Qt::ClosedHandCursor);
  }
  else if (event->button() == Qt::RightButton || event->button() == Qt::MiddleButton)
  {
    _panning = true;
    setCursor(Qt::SizeAllCursor);
  }
}

void ULog3DPlotWidget::mouseMoveEvent(QMouseEvent* event)
{
  const QPoint delta = event->pos() - _dragStart;
  if (_orbiting)
  {
    _yawDeg = std::fmod(std::fmod(_dragYaw + delta.x() * 0.4, 360.0) + 360.0, 360.0);
    // Stopping just short of straight up avoids the degenerate view where
    // the data collapses onto a line.
    _pitchDeg = std::max(-89.0, std::min(89.0, _dragPitch + delta.y() * 0.3));
    // Orbiting out of a sight view puts the perspective camera back.
    // Orbiting is a camera gesture, so it lands on the camera projection:
    // an isometric or an oblique dragged away from its defining angles is
    // no longer either of them.
    _projection = Projection::Perspective;
    update();
    emit orientationChanged();
  }
  else if (_panning)
  {
    _pan = _dragPan + QPointF(delta);
    update();
  }
}

void ULog3DPlotWidget::mouseReleaseEvent(QMouseEvent*)
{
  if (_orbiting || _panning)
  {
    _orbiting = false;
    _panning = false;
    unsetCursor();
  }
}

void ULog3DPlotWidget::mouseDoubleClickEvent(QMouseEvent* event)
{
  if (event->button() == Qt::LeftButton)
  {
    resetView();
  }
}

void ULog3DPlotWidget::keyPressEvent(QKeyEvent* event)
{
  switch (event->key())
  {
    case Qt::Key_0: setStandardView(PerspectiveView); break;
    case Qt::Key_1: setStandardView(FrontView); break;
    case Qt::Key_2: setStandardView(RearView); break;
    case Qt::Key_3: setStandardView(LeftView); break;
    case Qt::Key_4: setStandardView(RightView); break;
    case Qt::Key_5: setStandardView(TopView); break;
    case Qt::Key_6: setStandardView(BottomView); break;
    case Qt::Key_7: setStandardView(IsometricView); break;
    case Qt::Key_8: setStandardView(PerspectiveView); break;
    case Qt::Key_9: setStandardView(ObliqueView); break;
    default: QWidget::keyPressEvent(event); return;
  }
  event->accept();
}

void ULog3DPlotWidget::wheelEvent(QWheelEvent* event)
{
  const double steps = event->angleDelta().y() / 120.0;
  if (steps == 0.0)
  {
    return;
  }
  _zoom = std::max(0.15, std::min(30.0, _zoom * std::pow(1.15, steps)));
  update();
  event->accept();
}
