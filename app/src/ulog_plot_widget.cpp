#include "ulog_plot_widget.h"
#include "ulog_transform.h"

#include <QPainter>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QContextMenuEvent>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QMimeData>
#include <QMenu>
#include <QFontMetrics>
#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
// Mime type used to drag curves from the tree onto a plot - the same
// pattern as PlotJuggler's "curveslist/add_curve".
constexpr const char* kCurveMimeType = "application/x-ulog-curve";
constexpr const char* kXYMimeType = "application/x-ulog-xy";

constexpr int kMarginLeft = 62;
constexpr int kMarginRight = 10;
constexpr int kMarginTop = 8;
constexpr int kMarginBottom = 22;
constexpr int kLegendRowHeight = 15;
}  // namespace

const char* ulogCurveMimeType()
{
  return kCurveMimeType;
}

const char* ulogXYMimeType()
{
  return kXYMimeType;
}

ULogPlotWidget::ULogPlotWidget(QWidget* parent) : QWidget(parent)
{
  setMinimumSize(160, 110);
  setMouseTracking(true);
  setAcceptDrops(true);
  setFocusPolicy(Qt::StrongFocus);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

QColor ULogPlotWidget::colorForIndex(int index)
{
  static const QColor palette[] = {
    QColor(0x1f, 0x77, 0xb4), QColor(0xd6, 0x27, 0x28), QColor(0x2c, 0xa0, 0x2c),
    QColor(0xff, 0x7f, 0x0e), QColor(0x94, 0x67, 0xbd), QColor(0x8c, 0x56, 0x4b),
    QColor(0xe3, 0x77, 0xc2), QColor(0x17, 0xbe, 0xcf), QColor(0xbc, 0xbd, 0x22),
    QColor(0x7f, 0x7f, 0x7f),
  };
  return palette[index % (sizeof(palette) / sizeof(palette[0]))];
}

QStringList ULogPlotWidget::curveNames() const
{
  QStringList names;
  for (const Curve& c : _curves)
  {
    names.append(c.name);
  }
  return names;
}

bool ULogPlotWidget::hasCurve(const QString& name) const
{
  for (const Curve& c : _curves)
  {
    if (c.name == name)
    {
      return true;
    }
  }
  return false;
}

void ULogPlotWidget::addCurve(const QString& name, const std::shared_ptr<const ULogCurveData>& data)
{
  if (!data || data->x.empty() || hasCurve(name))
  {
    return;
  }

  Curve curve;
  curve.name = name;
  curve.color = colorForIndex(_curves.size());
  curve.data = data;
  curve.sourceData = data;
  _curves.append(curve);

  // First curve on an empty plot defines the initial view.
  if (_curves.size() == 1)
  {
    zoomToFit();
  }
  else
  {
    recomputeYRange();
    update();
  }
}

void ULogPlotWidget::removeCurve(const QString& name)
{
  for (int i = 0; i < _curves.size(); ++i)
  {
    if (_curves[i].name == name)
    {
      _curves.remove(i);
      break;
    }
  }
  recomputeYRange();
  update();
}

void ULogPlotWidget::clearCurves()
{
  _curves.clear();
  _isXY = false;
  update();
}

QRectF ULogPlotWidget::dataBounds() const
{
  if (_curves.isEmpty())
  {
    return QRectF(0.0, 0.0, 1.0, 1.0);
  }

  double xMin = std::numeric_limits<double>::max();
  double xMax = std::numeric_limits<double>::lowest();
  double yMin = std::numeric_limits<double>::max();
  double yMax = std::numeric_limits<double>::lowest();
  for (const Curve& c : _curves)
  {
    xMin = std::min(xMin, c.data->xMin);
    xMax = std::max(xMax, c.data->xMax);
    yMin = std::min(yMin, c.data->yMin);
    yMax = std::max(yMax, c.data->yMax);
  }
  if (xMax <= xMin)
  {
    xMax = xMin + 1.0;
  }
  if (yMax <= yMin)
  {
    yMin -= 1.0;
    yMax += 1.0;
  }
  return QRectF(QPointF(xMin, yMin), QPointF(xMax, yMax));
}

void ULogPlotWidget::zoomToFit()
{
  const QRectF bounds = dataBounds();
  _xMin = bounds.left();
  _xMax = bounds.right();
  _autoY = true;
  recomputeYRange();
  update();
}

void ULogPlotWidget::setViewXRange(double xMin, double xMax)
{
  if (xMax <= xMin)
  {
    return;
  }
  if (_xMin == xMin && _xMax == xMax)
  {
    return;
  }
  _xMin = xMin;
  _xMax = xMax;
  if (_autoY)
  {
    recomputeYRange();
  }
  update();
}

// Y range follows whatever X window is visible (PlotJuggler's
// getVisualizationRangeY(range_X)), so zooming into a quiet stretch of a
// signal actually fills the plot instead of staying flat against the
// full-log scale.
void ULogPlotWidget::recomputeYRange()
{
  if (!_autoY || _curves.isEmpty())
  {
    return;
  }

  double yMin = std::numeric_limits<double>::max();
  double yMax = std::numeric_limits<double>::lowest();
  bool any = false;

  for (const Curve& c : _curves)
  {
    const ULogCurveData& d = *c.data;
    auto it0 = std::lower_bound(d.x.begin(), d.x.end(), _xMin);
    auto it1 = std::upper_bound(d.x.begin(), d.x.end(), _xMax);
    size_t i0 = static_cast<size_t>(it0 - d.x.begin());
    size_t i1 = static_cast<size_t>(it1 - d.x.begin());
    if (i0 > 0)
    {
      --i0;  // include the sample entering the view from the left
    }
    if (i1 < d.y.size())
    {
      ++i1;
    }
    for (size_t i = i0; i < i1; ++i)
    {
      const double v = d.y[i];
      if (std::isfinite(v))
      {
        yMin = std::min(yMin, v);
        yMax = std::max(yMax, v);
        any = true;
      }
    }
  }

  if (!any)
  {
    return;
  }
  if (yMax - yMin < 1e-12)
  {
    const double pad = std::max(1.0, std::abs(yMax) * 0.05);
    yMin -= pad;
    yMax += pad;
  }
  else
  {
    const double pad = (yMax - yMin) * 0.05;
    yMin -= pad;
    yMax += pad;
  }
  _yMin = yMin;
  _yMax = yMax;
}

void ULogPlotWidget::setTrackerTime(double t, bool visible)
{
  _trackerTime = t;
  _trackerVisible = visible;
  update();
}

void ULogPlotWidget::setSelected(bool selected)
{
  if (_selected != selected)
  {
    _selected = selected;
    update();
  }
}

QRectF ULogPlotWidget::canvasRect() const
{
  const int legendRows = _curves.isEmpty() ? 0 : _curves.size();
  const int bottom = kMarginBottom + legendRows * kLegendRowHeight;
  QRectF r = QRectF(rect()).adjusted(kMarginLeft, kMarginTop, -kMarginRight, -bottom);
  if (r.width() < 10 || r.height() < 10)
  {
    r = QRectF(rect()).adjusted(kMarginLeft, kMarginTop, -kMarginRight, -kMarginBottom);
  }
  return r;
}

double ULogPlotWidget::xToPixel(double x, const QRectF& c) const
{
  return c.left() + (x - _xMin) / (_xMax - _xMin) * c.width();
}

double ULogPlotWidget::yToPixel(double y, const QRectF& c) const
{
  return c.bottom() - (y - _yMin) / (_yMax - _yMin) * c.height();
}

double ULogPlotWidget::pixelToX(double px, const QRectF& c) const
{
  return _xMin + (px - c.left()) / c.width() * (_xMax - _xMin);
}

double ULogPlotWidget::pixelToY(double py, const QRectF& c) const
{
  return _yMin + (c.bottom() - py) / c.height() * (_yMax - _yMin);
}

void ULogPlotWidget::setXYCurve(const QString& label, const std::shared_ptr<const ULogCurveData>& xyData)
{
  if (!xyData || xyData->x.empty())
  {
    return;
  }
  // An XY plot holds exactly one curve; its X axis is another signal's
  // value rather than time, so mixing it with time curves is meaningless.
  _curves.clear();
  _isXY = true;

  Curve curve;
  curve.name = label;
  curve.color = colorForIndex(0);
  curve.data = xyData;
  curve.sourceData = xyData;
  _curves.append(curve);

  _autoY = true;
  zoomToFit();
}

void ULogPlotWidget::setCurveStyle(CurveStyle style)
{
  if (_style == style)
  {
    return;
  }
  _style = style;
  // Steps changes the polyline's geometry, so its cached form is stale.
  invalidateCurveCache();
  update();
}

void ULogPlotWidget::setCurveTransform(const QString& name, const ULogTransformSpec& spec)
{
  for (Curve& c : _curves)
  {
    if (c.name != name)
    {
      continue;
    }
    if (!c.sourceData)
    {
      c.sourceData = c.data;
    }
    c.data = applyULogTransform(*c.sourceData, spec);
    c.transform = spec;
    c.cacheValid = false;
    recomputeYRange();
    update();
    return;
  }
}

ULogTransformSpec ULogPlotWidget::curveTransform(const QString& name) const
{
  for (const Curve& c : _curves)
  {
    if (c.name == name)
    {
      return c.transform;
    }
  }
  return ULogTransformSpec();
}

void ULogPlotWidget::invalidateCurveCache()
{
  for (Curve& c : _curves)
  {
    c.cacheValid = false;
  }
}

bool ULogPlotWidget::decimate(const ULogCurveData& d, const QRectF& canvas, QPolygonF& poly) const
{
  poly.clear();
  if (d.x.empty())
  {
    return false;
  }

  // Only the samples inside the view (plus one on each side so the curve
  // is drawn entering and leaving the canvas) are considered at all -
  // binary search, since ULog timestamps are non-decreasing.
  auto it0 = std::lower_bound(d.x.begin(), d.x.end(), _xMin);
  auto it1 = std::upper_bound(d.x.begin(), d.x.end(), _xMax);
  size_t i0 = static_cast<size_t>(it0 - d.x.begin());
  size_t i1 = static_cast<size_t>(it1 - d.x.begin());
  if (i0 > 0)
  {
    --i0;
  }
  if (i1 < d.x.size())
  {
    ++i1;
  }
  if (i1 <= i0)
  {
    return false;
  }

  const size_t count = i1 - i0;
  const int pixels = std::max(1, static_cast<int>(canvas.width()));

  // Few enough points to draw directly.
  if (count <= static_cast<size_t>(pixels) * 2)
  {
    poly.reserve(static_cast<int>(count) * (_style == Steps ? 2 : 1));
    for (size_t i = i0; i < i1; ++i)
    {
      const QPointF pt(xToPixel(d.x[i], canvas), yToPixel(d.y[i], canvas));
      // Steps holds the previous value until the new sample's time, so
      // each sample contributes a horizontal then a vertical segment.
      if (_style == Steps && !poly.isEmpty())
      {
        poly.append(QPointF(pt.x(), poly.last().y()));
      }
      poly.append(pt);
    }
    return false;
  }

  // Otherwise keep only the min and max of each pixel column. This is the
  // equivalent of Qwt's FilterPointsAggressive, and is what bounds the
  // cost of drawing a multi-hundred-thousand-sample curve.
  poly.reserve(pixels * 2 + 2);
  const double xSpan = _xMax - _xMin;
  size_t i = i0;
  for (int px = 0; px < pixels && i < i1; ++px)
  {
    const double colEnd = _xMin + (px + 1) * xSpan / pixels;

    double lo = std::numeric_limits<double>::max();
    double hi = std::numeric_limits<double>::lowest();
    bool any = false;
    size_t firstInCol = i;

    while (i < i1 && d.x[i] <= colEnd)
    {
      const double v = d.y[i];
      if (std::isfinite(v))
      {
        lo = std::min(lo, v);
        hi = std::max(hi, v);
        any = true;
      }
      ++i;
    }

    if (!any)
    {
      continue;
    }

    const double xPix = xToPixel(d.x[firstInCol], canvas);
    // Emitting min then max (a vertical segment) preserves the visual
    // envelope of fast-changing signals instead of aliasing them away.
    poly.append(QPointF(xPix, yToPixel(lo, canvas)));
    if (hi != lo)
    {
      poly.append(QPointF(xPix, yToPixel(hi, canvas)));
    }
  }
  return true;
}

void ULogPlotWidget::niceTicks(double lo, double hi, int maxTicks, QVector<double>& ticks)
{
  ticks.clear();
  if (!(hi > lo) || maxTicks < 2)
  {
    return;
  }
  const double raw = (hi - lo) / maxTicks;
  const double mag = std::pow(10.0, std::floor(std::log10(raw)));
  const double norm = raw / mag;
  double step = mag;
  if (norm > 5.0)
  {
    step = 10.0 * mag;
  }
  else if (norm > 2.0)
  {
    step = 5.0 * mag;
  }
  else if (norm > 1.0)
  {
    step = 2.0 * mag;
  }
  const double first = std::ceil(lo / step) * step;
  for (double v = first; v <= hi + step * 1e-6; v += step)
  {
    ticks.append(v);
  }
}

void ULogPlotWidget::paintEvent(QPaintEvent*)
{
  QPainter p(this);
  p.fillRect(rect(), palette().base());

  const QRectF canvas = canvasRect();
  const QColor gridColor = palette().color(QPalette::Mid);
  const QColor textColor = palette().color(QPalette::Text);

  // Selection highlight - shows which plot a double-clicked tree item
  // will be sent to.
  if (_selected)
  {
    p.setPen(QPen(QColor(0x15, 0x65, 0xc0), 2));
    p.drawRect(rect().adjusted(1, 1, -2, -2));
  }

  if (_curves.isEmpty())
  {
    p.setPen(palette().color(QPalette::PlaceholderText));
    p.drawText(rect(), Qt::AlignCenter, "Drag curves here");
    return;
  }

  QVector<double> xTicks;
  QVector<double> yTicks;
  niceTicks(_xMin, _xMax, std::max(2, static_cast<int>(canvas.width() / 80)), xTicks);
  niceTicks(_yMin, _yMax, std::max(2, static_cast<int>(canvas.height() / 40)), yTicks);

  p.setPen(QPen(gridColor, 1, Qt::DotLine));
  for (double t : xTicks)
  {
    const double px = xToPixel(t, canvas);
    p.drawLine(QPointF(px, canvas.top()), QPointF(px, canvas.bottom()));
  }
  for (double t : yTicks)
  {
    const double py = yToPixel(t, canvas);
    p.drawLine(QPointF(canvas.left(), py), QPointF(canvas.right(), py));
  }

  p.setPen(QPen(gridColor, 1));
  p.drawRect(canvas);

  p.setPen(textColor);
  if (_isXY)
  {
    p.drawText(QPointF(canvas.left() + 4, canvas.top() - 2), "XY");
  }
  const QFontMetrics fm = p.fontMetrics();
  for (double t : xTicks)
  {
    const QString label = QString::number(t, 'g', 6);
    p.drawText(QPointF(xToPixel(t, canvas) - fm.horizontalAdvance(label) / 2.0, canvas.bottom() + fm.ascent() + 3),
               label);
  }
  for (double t : yTicks)
  {
    const QString label = QString::number(t, 'g', 6);
    p.drawText(QPointF(canvas.left() - fm.horizontalAdvance(label) - 5, yToPixel(t, canvas) + fm.ascent() / 2.0 - 1),
               label);
  }

  // Rebuild the decimated polylines only when the view or canvas actually
  // changed; tracker movement and selection changes reuse them as-is.
  const bool cacheStale = (_cacheXMin != _xMin) || (_cacheXMax != _xMax) || (_cacheYMin != _yMin) ||
                           (_cacheYMax != _yMax) || (_cacheCanvas != canvas);
  if (cacheStale)
  {
    for (Curve& c : _curves)
    {
      c.cacheValid = false;
    }
    _cacheXMin = _xMin;
    _cacheXMax = _xMax;
    _cacheYMin = _yMin;
    _cacheYMax = _yMax;
    _cacheCanvas = canvas;
  }

  // Curves, clipped to the canvas.
  p.save();
  p.setClipRect(canvas);
  for (Curve& c : _curves)
  {
    if (!c.cacheValid)
    {
      c.cacheDecimated = decimate(*c.data, canvas, c.cachedPoly);
      c.cacheValid = true;
    }
    const QPolygonF& poly = c.cachedPoly;

    // A decimated curve is a dense min/max zigzag - one vertical segment
    // per pixel column - where antialiasing costs a lot and changes
    // nothing visible. Sparse curves still get it.
    p.setRenderHint(QPainter::Antialiasing, !c.cacheDecimated);

    // Width 1.0 (a cosmetic pen) hits Qt's fast raster path; a fractional
    // width forces the general stroker, which on a decimated curve's
    // thousands of segments dominates the frame time.
    const qreal lineWidth = c.cacheDecimated ? 1.0 : 1.4;

    if (_style == Dots)
    {
      p.setPen(QPen(c.color, 4.0, Qt::SolidLine, Qt::RoundCap));
      p.drawPoints(poly);
    }
    else if (_style == Sticks)
    {
      // A vertical stick from y = 0 (clamped into view) up to each sample.
      const double zeroPix = yToPixel(0.0, canvas);
      const double baseline = std::min(std::max(zeroPix, canvas.top()), canvas.bottom());
      p.setPen(QPen(c.color, lineWidth));
      QVector<QLineF> sticks;
      sticks.reserve(poly.size());
      for (const QPointF& pt : poly)
      {
        sticks.append(QLineF(pt.x(), baseline, pt.x(), pt.y()));
      }
      p.drawLines(sticks);
    }
    else if (poly.size() >= 2)
    {
      p.setPen(QPen(c.color, lineWidth));
      p.drawPolyline(poly);
    }
    else if (poly.size() == 1)
    {
      p.setPen(QPen(c.color, 3.0));
      p.drawPoint(poly.first());
    }

    // Dots on top of the line. Only worth drawing when the samples are
    // actually distinguishable - on a decimated (denser-than-pixels)
    // curve they would merge into a solid smear and cost real time.
    if (_style == LinesAndDots && !c.cacheDecimated && !poly.isEmpty())
    {
      p.setPen(QPen(c.color, 4.0, Qt::SolidLine, Qt::RoundCap));
      p.drawPoints(poly);
    }
  }
  p.restore();

  // Time tracker + per-curve value readout at that time.
  if (_trackerVisible && _trackerTime >= _xMin && _trackerTime <= _xMax)
  {
    const double px = xToPixel(_trackerTime, canvas);
    p.setPen(QPen(QColor(0x40, 0x40, 0x40), 1, Qt::DashLine));
    p.drawLine(QPointF(px, canvas.top()), QPointF(px, canvas.bottom()));

    p.save();
    p.setClipRect(canvas);
    for (const Curve& c : _curves)
    {
      const ULogCurveData& d = *c.data;
      auto it = std::lower_bound(d.x.begin(), d.x.end(), _trackerTime);
      if (it == d.x.end())
      {
        continue;
      }
      size_t idx = static_cast<size_t>(it - d.x.begin());
      // Snap to whichever neighbouring sample is closer in time.
      if (idx > 0 && (d.x[idx] - _trackerTime) > (_trackerTime - d.x[idx - 1]))
      {
        --idx;
      }
      const QPointF pt(xToPixel(d.x[idx], canvas), yToPixel(d.y[idx], canvas));
      p.setBrush(c.color);
      p.setPen(QPen(c.color, 1));
      p.drawEllipse(pt, 3.0, 3.0);
    }
    p.restore();
  }

  // Legend, one row per curve below the canvas. Includes the tracker value
  // when the tracker is active, which is how PlotJuggler surfaces values.
  int row = 0;
  for (const Curve& c : _curves)
  {
    const int y = static_cast<int>(canvas.bottom()) + kMarginBottom + row * kLegendRowHeight - 2;
    p.setPen(QPen(c.color, 2));
    p.drawLine(static_cast<int>(canvas.left()), y - 4, static_cast<int>(canvas.left()) + 14, y - 4);

    QString label = c.name;
    if (_trackerVisible)
    {
      const ULogCurveData& d = *c.data;
      auto it = std::lower_bound(d.x.begin(), d.x.end(), _trackerTime);
      if (it != d.x.end())
      {
        size_t idx = static_cast<size_t>(it - d.x.begin());
        if (idx > 0 && (d.x[idx] - _trackerTime) > (_trackerTime - d.x[idx - 1]))
        {
          --idx;
        }
        label += QString("  =  %1").arg(d.y[idx], 0, 'g', 6);
      }
    }
    p.setPen(textColor);
    p.drawText(static_cast<int>(canvas.left()) + 20, y, label);
    ++row;
  }

  if (_rubberBand)
  {
    const QRect r = QRect(_dragStart, _dragCurrent).normalized();
    p.setPen(QPen(QColor(0x15, 0x65, 0xc0), 1, Qt::DashLine));
    p.setBrush(QColor(0x15, 0x65, 0xc0, 40));
    p.drawRect(r);
  }
}

void ULogPlotWidget::wheelEvent(QWheelEvent* event)
{
  if (_curves.isEmpty())
  {
    return;
  }
  const QRectF canvas = canvasRect();
#if QT_VERSION >= QT_VERSION_CHECK(5, 14, 0)
  const QPointF pos = event->position();
#else
  const QPointF pos = event->posF();
#endif

  const double factor = std::pow(0.85, event->angleDelta().y() / 120.0);
  const double anchorX = pixelToX(pos.x(), canvas);
  const double newSpan = std::max(1e-9, (_xMax - _xMin) * factor);
  const double frac = (anchorX - _xMin) / (_xMax - _xMin);

  _xMin = anchorX - frac * newSpan;
  _xMax = _xMin + newSpan;
  if (_autoY)
  {
    recomputeYRange();
  }
  update();
  emit viewXRangeChangedByUser(_xMin, _xMax);
  event->accept();
}

void ULogPlotWidget::mousePressEvent(QMouseEvent* event)
{
  emit selected();

  if (_curves.isEmpty())
  {
    return;
  }

  // Ctrl+left (or right-drag) draws a zoom rectangle; plain left pans -
  // matching PlotJuggler's PlotZoomer/PlotPanner split.
  if (event->button() == Qt::LeftButton && (event->modifiers() & Qt::ControlModifier))
  {
    _rubberBand = true;
    _dragStart = event->pos();
    _dragCurrent = event->pos();
  }
  else if (event->button() == Qt::LeftButton)
  {
    _panning = true;
    _dragStart = event->pos();
    setCursor(Qt::ClosedHandCursor);
  }
}

void ULogPlotWidget::mouseMoveEvent(QMouseEvent* event)
{
  const QRectF canvas = canvasRect();

  if (_rubberBand)
  {
    _dragCurrent = event->pos();
    update();
    return;
  }

  if (_panning && !_curves.isEmpty())
  {
    const double dxPixels = event->pos().x() - _dragStart.x();
    const double dyPixels = event->pos().y() - _dragStart.y();
    const double dx = dxPixels * (_xMax - _xMin) / canvas.width();
    const double dy = dyPixels * (_yMax - _yMin) / canvas.height();
    _xMin -= dx;
    _xMax -= dx;
    // Dragging vertically takes over the Y axis; it stops auto-following
    // the data until the next zoom-to-fit.
    if (std::abs(dyPixels) > 0.0)
    {
      _autoY = false;
      _yMin += dy;
      _yMax += dy;
    }
    _dragStart = event->pos();
    update();
    emit viewXRangeChangedByUser(_xMin, _xMax);
    return;
  }

  // Hovering over the canvas moves the shared time tracker. Meaningless
  // on an XY plot, whose X axis is a value rather than a timestamp.
  if (!_isXY && !_curves.isEmpty() && canvas.contains(event->pos()))
  {
    const double t = pixelToX(event->pos().x(), canvas);
    _trackerTime = t;
    _trackerVisible = true;
    update();
    emit trackerMovedByUser(t);
  }
}

void ULogPlotWidget::mouseReleaseEvent(QMouseEvent* event)
{
  if (_panning && event->button() == Qt::LeftButton)
  {
    _panning = false;
    unsetCursor();
    return;
  }

  if (_rubberBand && event->button() == Qt::LeftButton)
  {
    _rubberBand = false;
    const QRect r = QRect(_dragStart, event->pos()).normalized();
    update();

    if (r.width() < 5 || r.height() < 5)
    {
      return;  // a click, not a drag
    }
    const QRectF canvas = canvasRect();
    const double x0 = pixelToX(r.left(), canvas);
    const double x1 = pixelToX(r.right(), canvas);
    const double y0 = pixelToY(r.bottom(), canvas);
    const double y1 = pixelToY(r.top(), canvas);
    if (x1 > x0 && y1 > y0)
    {
      _xMin = x0;
      _xMax = x1;
      _yMin = y0;
      _yMax = y1;
      _autoY = false;  // the rectangle picked Y explicitly
      update();
      emit viewXRangeChangedByUser(_xMin, _xMax);
    }
  }
}

void ULogPlotWidget::mouseDoubleClickEvent(QMouseEvent*)
{
  if (_curves.isEmpty())
  {
    return;
  }
  _autoY = true;
  zoomToFit();
  emit viewXRangeChangedByUser(_xMin, _xMax);
}

void ULogPlotWidget::contextMenuEvent(QContextMenuEvent* event)
{
  QMenu menu(this);

  QMenu* styleMenu = menu.addMenu("Line Style");
  struct StyleEntry { const char* label; CurveStyle style; };
  static const StyleEntry kStyles[] = {
    { "Lines", Lines }, { "Dots", Dots }, { "Lines and Dots", LinesAndDots },
    { "Sticks", Sticks }, { "Steps", Steps },
  };
  QVector<QAction*> styleActions;
  for (const StyleEntry& e : kStyles)
  {
    QAction* a = styleMenu->addAction(e.label);
    a->setCheckable(true);
    a->setChecked(_style == e.style);
    styleActions.append(a);
  }

  QAction* filter = menu.addAction("&Apply filter to data...");
  filter->setEnabled(!_curves.isEmpty());
  menu.addSeparator();

  QAction* fit = menu.addAction("Zoom to Fit");
  QAction* autoY = menu.addAction("Auto-scale Y axis");
  autoY->setCheckable(true);
  autoY->setChecked(_autoY);
  menu.addSeparator();
  QAction* splitH = menu.addAction("Split Horizontally");
  QAction* splitV = menu.addAction("Split Vertically");
  menu.addSeparator();
  QAction* clear = menu.addAction("Remove All Curves");
  clear->setEnabled(!_curves.isEmpty());

  QMenu* removeMenu = menu.addMenu("Remove Curve");
  removeMenu->setEnabled(!_curves.isEmpty());
  QVector<QAction*> removeActions;
  for (const Curve& c : _curves)
  {
    removeActions.append(removeMenu->addAction(c.name));
  }

  menu.addSeparator();
  QAction* closePlot = menu.addAction("Close This Plot");

  QAction* chosen = menu.exec(event->globalPos());
  if (!chosen)
  {
    return;
  }

  const int styleIdx = styleActions.indexOf(chosen);
  if (styleIdx >= 0)
  {
    setCurveStyle(kStyles[styleIdx].style);
    return;
  }

  if (chosen == filter)
  {
    ULogTransformDialog dialog(curveNames(), _curves.isEmpty() ? QString() : _curves.first().name,
                                curveTransform(_curves.isEmpty() ? QString() : _curves.first().name), this);
    if (dialog.exec() == QDialog::Accepted)
    {
      setCurveTransform(dialog.selectedCurve(), dialog.spec());
    }
    return;
  }

  if (chosen == fit)
  {
    _autoY = true;
    zoomToFit();
    emit viewXRangeChangedByUser(_xMin, _xMax);
  }
  else if (chosen == autoY)
  {
    _autoY = autoY->isChecked();
    if (_autoY)
    {
      recomputeYRange();
    }
    update();
  }
  else if (chosen == splitH)
  {
    emit splitRequested(Qt::Horizontal);
  }
  else if (chosen == splitV)
  {
    emit splitRequested(Qt::Vertical);
  }
  else if (chosen == clear)
  {
    clearCurves();
  }
  else if (chosen == closePlot)
  {
    emit closeRequested();
  }
  else
  {
    const int idx = removeActions.indexOf(chosen);
    if (idx >= 0)
    {
      removeCurve(removeActions[idx]->text());
    }
  }
}

void ULogPlotWidget::dragEnterEvent(QDragEnterEvent* event)
{
  if (event->mimeData()->hasFormat(kCurveMimeType) || event->mimeData()->hasFormat(kXYMimeType))
  {
    event->acceptProposedAction();
  }
}

void ULogPlotWidget::dropEvent(QDropEvent* event)
{
  if (event->mimeData()->hasFormat(kXYMimeType))
  {
    emit selected();
    const QStringList names =
        QString::fromUtf8(event->mimeData()->data(kXYMimeType)).split('\n', Qt::SkipEmptyParts);
    if (names.size() == 2)
    {
      emit xyCurveDropped(names);
    }
    event->acceptProposedAction();
    return;
  }

  if (!event->mimeData()->hasFormat(kCurveMimeType))
  {
    return;
  }
  emit selected();
  // The window owns the curve data, so it resolves these names and calls
  // addCurve() - the payload is a newline-separated list of curve names.
  const QString payload = QString::fromUtf8(event->mimeData()->data(kCurveMimeType));
  const QStringList names = payload.split('\n', Qt::SkipEmptyParts);
  if (!names.isEmpty())
  {
    emit curvesDropped(names);
  }
  event->acceptProposedAction();
}
