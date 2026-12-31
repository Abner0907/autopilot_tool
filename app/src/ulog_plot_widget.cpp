#include "ulog_plot_widget.h"
#include "screen_scaling.h"
#include "ulog_transform.h"
#include "plot_render.h"

#include <QPainter>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QContextMenuEvent>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QMimeData>
#include <QColorDialog>
#include <QIcon>
#include <QMenu>
#include <QPixmap>
#include <QFontMetrics>
#include <QTimer>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace
{
// Mime type used to drag curves from the tree onto a plot - the same
// pattern as PlotJuggler's "curveslist/add_curve".
constexpr const char* kCurveMimeType = "application/x-ulog-curve";
constexpr const char* kXYMimeType = "application/x-ulog-xy";

constexpr int kMarginLeft = 62;
constexpr int kMarginRight = 10;
constexpr int kMarginTop = 8;

// The strip under the canvas holding the x-axis tick labels, and the
// height of one legend row below it. Both are derived from the font
// rather than fixed, so the legend cannot land on top of the tick labels
// at whatever point size the platform gives us.
int tickBandHeight(const QFontMetrics& metrics)
{
  return metrics.height() + 6;
}

int legendRowHeight(const QFontMetrics& metrics)
{
  return metrics.height() + 3;
}
}  // namespace

// Hover value box on by default - it is the quickest way to read a plot,
// and PlotJuggler shows values the same way.
bool ULogPlotWidget::s_valueTooltipDefault = true;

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
  setMinimumSize(ScreenScaling::scaled(160), ScreenScaling::scaled(110));
  setMouseTracking(true);
  setAcceptDrops(true);
  setFocusPolicy(Qt::StrongFocus);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  // The cached layer covers the whole widget, so Qt need not clear it
  // first - one less full-surface fill per repaint.
  setAttribute(Qt::WA_OpaquePaintEvent, true);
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
  // A time curve on an XY plot would be drawn against a signal's value as
  // if it were time. The caller says so rather than this silently
  // dropping the curve - see ULogViewerWindow::addCurvesToPlot().
  if (_isXY)
  {
    return;
  }

  Curve curve;
  curve.name = name;
  curve.color = colorForIndex(_curves.size());
  curve.data = data;
  curve.sourceData = data;
  _curves.append(curve);
  invalidateCurveCache();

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

void ULogPlotWidget::setCurveColor(const QString& name, const QColor& color)
{
  if (!color.isValid())
  {
    return;
  }
  for (Curve& curve : _curves)
  {
    if (curve.name == name)
    {
      curve.color = color;
      invalidateCurveCache();
      update();
      return;
    }
  }
}

QColor ULogPlotWidget::curveColor(const QString& name) const
{
  for (const Curve& curve : _curves)
  {
    if (curve.name == name)
    {
      return curve.color;
    }
  }
  return QColor();
}

void ULogPlotWidget::setCurveHidden(const QString& name, bool hidden)
{
  for (Curve& c : _curves)
  {
    if (c.name == name && c.hidden != hidden)
    {
      c.hidden = hidden;
      // The auto Y range follows what is on screen, so hiding the curve
      // that was setting the scale should let the rest fill the plot.
      _yDirty = true;
      _layerDirty = true;
      update();
      return;
    }
  }
}

bool ULogPlotWidget::isCurveHidden(const QString& name) const
{
  for (const Curve& c : _curves)
  {
    if (c.name == name)
    {
      return c.hidden;
    }
  }
  return false;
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
  // An emptied XY plot goes back to being an ordinary time plot, so time
  // curves can be dropped on it again.
  if (_curves.isEmpty())
  {
    _isXY = false;
  }
  invalidateCurveCache();
  recomputeYRange();
  update();
}

void ULogPlotWidget::clearCurves()
{
  _curves.clear();
  _isXY = false;
  // "Clear all curves" means all of them, including the ones being held
  // for a log that has them.
  _unresolved = QJsonArray();
  _unresolvedXY = false;
  invalidateCurveCache();
  update();
}

void ULogPlotWidget::setUnresolvedCurves(const QJsonArray& curves, bool wasXY)
{
  _unresolved = curves;
  _unresolvedXY = wasXY && !curves.isEmpty();
}

QRectF ULogPlotWidget::dataBounds() const
{
  double xMin = std::numeric_limits<double>::max();
  double xMax = std::numeric_limits<double>::lowest();
  double yMin = std::numeric_limits<double>::max();
  double yMax = std::numeric_limits<double>::lowest();
  const auto includeCurve = [&](const Curve& c) {
    if (c.data->x.empty())
    {
      return;
    }
    xMin = std::min(xMin, c.data->xMin);
    xMax = std::max(xMax, c.data->xMax);
    yMin = std::min(yMin, c.data->yMin);
    yMax = std::max(yMax, c.data->yMax);
  };
  for (const Curve& c : _curves)
  {
    if (!c.hidden)
    {
      includeCurve(c);
    }
  }
  if (xMax < xMin)
  {
    for (const Curve& c : _curves)
    {
      includeCurve(c);
    }
  }
  if (xMax < xMin)
  {
    return {};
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

bool ULogPlotWidget::zoomToFit()
{
  const QRectF data = dataBounds();
  const bool hasSamples = data.isValid();
  const QRectF bounds = hasSamples ? data : QRectF(0.0, 0.0, 1.0, 1.0);
  _xMin = bounds.left();
  _xMax = bounds.right();
  _yMin = bounds.top();
  _yMax = bounds.bottom();
  _autoY = true;
  recomputeYRange();
  update();
  return hasSamples;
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
  // The Y range is recomputed once in the repaint this schedules, not per
  // event: a pan delivers hundreds of events a second, each of which would
  // otherwise rescan every curve on every pane sharing the time axis.
  _yDirty = true;
  scheduleUpdate();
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

  // Off the min/max pyramid rather than sample by sample: this runs on
  // every step of a pan and every wheel notch, for every curve.
  for (const Curve& c : _curves)
  {
    if (c.hidden)
    {
      continue;
    }
    double lo = 0.0;
    double hi = 0.0;
    bool found = false;
    if (_isXY)
    {
      // XY samples are in flight order, so there is no sorted X interval
      // to look up. Include where a line enters or leaves the visible span.
      const auto& data = *c.data;
      const auto includeY = [&](double y) {
        lo = found ? std::min(lo, y) : y;
        hi = found ? std::max(hi, y) : y;
        found = true;
      };
      const bool connects = _style != Dots && _style != Sticks;
      for (size_t i = 0; i < data.x.size(); ++i)
      {
        const double x = data.x[i];
        const double y = data.y[i];
        if (!std::isfinite(x) || !std::isfinite(y))
        {
          continue;
        }
        if (x >= _xMin && x <= _xMax)
        {
          includeY(y);
        }
        if (!connects || i == 0 || !std::isfinite(data.x[i - 1]) || !std::isfinite(data.y[i - 1]))
        {
          continue;
        }
        const double lastX = data.x[i - 1];
        const double lastY = data.y[i - 1];
        const double left = std::min(lastX, x);
        const double right = std::max(lastX, x);
        for (double edge : { _xMin, _xMax })
        {
          if (left < edge && edge < right)
          {
            includeY(_style == Steps ? lastY : lastY + (edge - lastX) / (x - lastX) * (y - lastY));
          }
        }
      }
    }
    else
    {
      ulogCurveYRange(*c.data, _xMin, _xMax, lo, hi, found);
    }
    if (found)
    {
      yMin = std::min(yMin, lo);
      yMax = std::max(yMax, hi);
      any = true;
    }
  }

  if (!any)
  {
    return;
  }
  // "Flat" has to be judged against the values' own magnitude, not against
  // an absolute epsilon. A constant field with a large value - a device
  // id, a raw timestamp - comes back from the pyramid widened by one ulp
  // on each side (see ulogCurveYRange), which is a range of ~1e-9 at 2e6:
  // not zero, but far below anything the numbers can express. Scaling the
  // axis to it gives an axis whose ticks are all the same number.
  if (yMax - yMin <= std::max(1e-12, std::abs(yMax) * 1e-12))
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

void ULogPlotWidget::setReplayMarker(double t, bool visible)
{
  if (_replayTime == t && _replayVisible == visible)
  {
    return;  // playback repaints every frame; do not repaint for nothing
  }
  _replayTime = t;
  _replayVisible = visible;
  scheduleUpdate();
}

void ULogPlotWidget::setTrackerTime(double t, bool visible)
{
  if (_trackerTime == t && _trackerVisible == visible)
  {
    return;  // the tracker is broadcast to every plot on every mouse move
  }
  _trackerTime = t;
  _trackerVisible = visible;
  scheduleUpdate();
}

void ULogPlotWidget::setSelected(bool selected)
{
  if (_selected != selected)
  {
    _selected = selected;
    update();
  }
}

void ULogPlotWidget::setMaximized(bool maximized)
{
  if (_maximized == maximized)
  {
    return;
  }
  _maximized = maximized;
  update();
}

void ULogPlotWidget::setValueTooltipEnabled(bool enabled)
{
  if (_valueTooltip != enabled)
  {
    _valueTooltip = enabled;
    update();
  }
}

void ULogPlotWidget::leaveEvent(QEvent* event)
{
  // Drop the hover box the moment the pointer leaves, so it does not sit
  // frozen at the last position.
  _hovering = false;
  update();
  QWidget::leaveEvent(event);
}

void ULogPlotWidget::changeEvent(QEvent* event)
{
  // The cached layer holds palette colours and font-metric positions, so
  // a theme or font switch has to throw it away.
  if (event->type() == QEvent::PaletteChange || event->type() == QEvent::FontChange ||
      event->type() == QEvent::StyleChange)
  {
    _layerDirty = true;
  }
  QWidget::changeEvent(event);
}

// Width to leave for the Y tick labels. A latitude axis needs labels like
// "22.5432107" to say anything at all, which do not fit the default strip
// - so the strip grows to whatever the labels of the current view need,
// rather than the labels being drawn off the left edge.
int ULogPlotWidget::leftMargin(const QFontMetrics& metrics, int canvasHeight) const
{
  if (_curves.isEmpty() || canvasHeight < 10 || !(_yMax > _yMin))
  {
    return kMarginLeft;
  }
  QVector<double> ticks;
  niceTicks(_yMin, _yMax, std::max(2, canvasHeight / 40), ticks);
  const double step = (ticks.size() > 1) ? (ticks[1] - ticks[0]) : 0.0;
  int widest = 0;
  for (double t : ticks)
  {
    widest = std::max(widest, metrics.horizontalAdvance(plotFormatTick(t, step)));
  }
  // Cap it so a pathological label cannot squeeze the canvas away.
  return std::min(std::max(kMarginLeft, widest + 8), std::max(kMarginLeft, width() / 3));
}

QRectF ULogPlotWidget::canvasRect() const
{
  const QFontMetrics metrics(font());
  const int legendRows = _curves.isEmpty() ? 0 : _curves.size();
  const int bottom = tickBandHeight(metrics) + legendRows * legendRowHeight(metrics) + 4;
  const int left = leftMargin(metrics, static_cast<int>(height()) - kMarginTop - bottom);
  QRectF r = QRectF(rect()).adjusted(left, kMarginTop, -kMarginRight, -bottom);
  if (r.width() < 10 || r.height() < 10)
  {
    // Too small for the legend; keep the plot itself usable.
    r = QRectF(rect()).adjusted(left, kMarginTop, -kMarginRight, -tickBandHeight(metrics));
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

void ULogPlotWidget::addXYCurve(const QString& label, const QStringList& sourceNames,
                                const std::shared_ptr<const ULogCurveData>& xyData)
{
  if (!xyData || xyData->x.empty() || hasCurve(label))
  {
    return;
  }
  // An XY plot's X axis is another signal's value rather than time, so
  // time curves cannot share it - the first XY curve dropped on a time
  // plot takes it over. Further XY curves are added alongside, which is
  // how two estimates of the same trajectory get compared.
  if (!_isXY)
  {
    _curves.clear();
    _isXY = true;
    _trackerVisible = false;
  }

  Curve curve;
  curve.name = label;
  curve.color = colorForIndex(_curves.size());
  curve.data = xyData;
  curve.sourceData = xyData;
  curve.xySources = sourceNames;
  _curves.append(curve);
  invalidateCurveCache();

  // Unlike a time plot, whose X axis is shared and stays put, an XY plot
  // owns its X axis - so a curve reaching outside the current window
  // refits rather than being drawn off-screen.
  _autoY = true;
  if (_curves.size() == 1 || xyData->xMin < _xMin || xyData->xMax > _xMax)
  {
    zoomToFit();
  }
  else
  {
    recomputeYRange();
    update();
  }
}

QVector<QStringList> ULogPlotWidget::xySourcePairs() const
{
  QVector<QStringList> pairs;
  for (const Curve& c : _curves)
  {
    if (c.xySources.size() == 2)
    {
      pairs.append(c.xySources);
    }
  }
  return pairs;
}

void ULogPlotWidget::setCurveStyle(CurveStyle style)
{
  if (_style == style)
  {
    return;
  }
  _style = style;
  // Steps changes the polyline's geometry, so its cached form is stale.
  _yDirty = _yDirty || _isXY;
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
    _layerDirty = true;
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

void ULogPlotWidget::scheduleUpdate()
{
  // ~30 Hz, or the time the last paint actually took if this pane is heavy
  // enough that even that is out of reach. 30 Hz reads as smooth while
  // dragging and leaves the machine room for the other panes, which all
  // repaint on the same gesture; at 60 Hz a grid of large panes spends the
  // whole gesture painting and falls behind the pointer.
  const qint64 minInterval = std::max<qint64>(30, _lastPaintMs);
  const qint64 since = _sinceLastPaint.isValid() ? _sinceLastPaint.elapsed() : minInterval;
  if (since >= minInterval)
  {
    update();
    return;
  }
  if (_updatePending)
  {
    return;  // a repaint is already queued; this change rides along with it
  }
  _updatePending = true;
  QTimer::singleShot(static_cast<int>(minInterval - since), this, [this]() {
    _updatePending = false;
    update();
  });
}

void ULogPlotWidget::invalidateCurveCache()
{
  for (Curve& c : _curves)
  {
    c.cacheValid = false;
  }
  _layerDirty = true;
}

bool ULogPlotWidget::decimate(const ULogCurveData& d, const QRectF& canvas, QPolygonF& poly) const
{
  return ulogDecimateCurve(
      d, _xMin, _xMax, static_cast<int>(canvas.width()), _style == Steps,
      [&](double x) { return xToPixel(x, canvas); }, [&](double y) { return yToPixel(y, canvas); }, poly);
}

void ULogPlotWidget::drawXYReplay(QPainter& p, const QRectF& canvas) const
{
  const bool multiple = _curves.size() > 1;
  int row = 0;
  p.save();
  p.setClipRect(canvas);
  p.setRenderHint(QPainter::Antialiasing);
  for (const Curve& c : _curves)
  {
    if (c.hidden)
      continue;
    const auto& times = c.sourceData->xyTime;
    const auto& d = *c.data;
    if (times.empty() || times.size() != d.x.size() || times.size() != d.y.size() ||
        _replayTime < times.front() || _replayTime > times.back())
      continue;

    // Sample order matters at crossings. Match the time plots' nearest-sample rule.
    const auto it = std::lower_bound(times.begin(), times.end(), _replayTime);
    if (it == times.end())
      continue;
    size_t i = static_cast<size_t>(it - times.begin());
    if (i > 0 && times[i] - _replayTime > _replayTime - times[i - 1])
      --i;
    const double x = d.x[i], y = d.y[i];
    if (!std::isfinite(x) || !std::isfinite(y))
      continue;
    const QPointF pt(xToPixel(x, canvas), yToPixel(y, canvas));
    if (!canvas.contains(pt))
      continue;

    p.setPen(QPen(Qt::white, 2.5));
    p.setBrush(multiple ? c.color : QColor(0xb7, 0x1c, 0x1c));
    p.drawEllipse(pt, 7, 7);
    const QString label = QString("%1 s   X %2   Y %3")
                              .arg(_replayTime, 0, 'f', 3).arg(x, 0, 'f', 3).arg(y, 0, 'f', 3);
    const QFontMetrics fm(p.font());
    const int w = fm.horizontalAdvance(label) + 12, h = fm.height() + 6;
    if (w > canvas.width() || h + 12 > canvas.height() / 2)
      continue;
    // Two trajectories can be almost coincident. Keep readouts separate.
    const double left = multiple ? canvas.left() + 3 : qBound(canvas.left(), pt.x() - w / 2.0, canvas.right() - w);
    const double top = multiple ? canvas.top() + 3 + row++ * (h + 3)
                                : (pt.y() - h - 12 >= canvas.top() ? pt.y() - h - 12 : pt.y() + 12);
    if (top + h > canvas.bottom())
      continue;
    const QRectF tag(left, top, w, h);
    p.setPen(Qt::NoPen);
    p.drawRoundedRect(tag, 3, 3);
    p.setPen(Qt::white);
    p.drawText(tag, Qt::AlignCenter, label);
  }
  p.restore();
}

void ULogPlotWidget::projectXYCurve(Curve& curve, const QRectF& canvas) const
{
  const auto& data = *curve.data;
  QPolygonF& poly = curve.cachedPoly;
  poly.clear();
  curve.segmentStarts.clear();
  poly.reserve(static_cast<int>(data.x.size()));
  bool startOfSegment = true;
  for (size_t i = 0; i < data.x.size(); ++i)
  {
    if (!std::isfinite(data.x[i]) || !std::isfinite(data.y[i]))
    {
      startOfSegment = true;
      continue;
    }
    const QPointF point(xToPixel(data.x[i], canvas), yToPixel(data.y[i], canvas));
    if (startOfSegment)
    {
      curve.segmentStarts.append(poly.size());
      startOfSegment = false;
    }
    else if (_style == Steps)
    {
      poly.append(QPointF(point.x(), poly.last().y()));
    }
    poly.append(point);
  }
  curve.cacheDecimated = false;
}

void ULogPlotWidget::niceTicks(double lo, double hi, int maxTicks, QVector<double>& ticks)
{
  plotNiceTicks(lo, hi, maxTicks, ticks);
}

// Rebuilds the cached background/grid/curve image when the view, the
// canvas or the curves themselves have changed; otherwise leaves it be, so
// a repaint driven by the tracker or the replay marker only has to blit it.
void ULogPlotWidget::ensureStaticLayer(const QRectF& canvas)
{
  const qreal dpr = devicePixelRatioF();
  const QSize pixels(static_cast<int>(std::ceil(width() * dpr)), static_cast<int>(std::ceil(height() * dpr)));

  // The decimated polylines are built for one view window and one canvas
  // size; either changing invalidates them and the layer drawn from them.
  if ((_cacheXMin != _xMin) || (_cacheXMax != _xMax) || (_cacheYMin != _yMin) || (_cacheYMax != _yMax) ||
      (_cacheCanvas != canvas))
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
    _layerDirty = true;
  }

  if (!_layerDirty && _layer.size() == pixels && qFuzzyCompare(_layer.devicePixelRatio(), dpr))
  {
    return;
  }

  if (pixels.isEmpty())
  {
    return;
  }
  // Reuse the image while its size holds: a pan reaches this every frame,
  // and reallocating several megabytes per frame per pane costs more than
  // the drawing does.
  if (_layer.size() != pixels)
  {
    _layer = QImage(pixels, QImage::Format_ARGB32_Premultiplied);
    _layer.setDevicePixelRatio(dpr);
  }
  _layer.fill(palette().base().color());

  QVector<int> bands;
  {
    QPainter lp(&_layer);
    // A painter on an image starts with the application font, not this
    // widget's - and canvasRect() is laid out with the widget's metrics.
    lp.setFont(font());
    paintStaticLayer(lp, canvas, bands);
  }
  // Dense curves are written into the pixels once the painter has let go
  // of the image - see rasterizeBand().
  for (int index : bands)
  {
    // The draw loop above never adds a hidden curve to `bands`, but this
    // runs off indices collected earlier - so check rather than assume.
    if (!_curves[index].hidden)
    {
      rasterizeBand(_layer, _curves[index].cachedPoly, _curves[index].color, canvas, dpr);
    }
  }
  _layerDirty = false;
}

// Draws the dotted grid straight into the layer's pixels: a dot every
// other pixel along each tick line, which is what a Qt::DotLine pen paints
// but without routing several hundred dashes per line through the stroker.
void ULogPlotWidget::rasterizeGrid(QImage& img, const QVector<double>& xPixels, const QVector<double>& yPixels,
                                   const QColor& colour, const QRectF& canvas, qreal dpr)
{
  if (img.isNull())
  {
    return;
  }
  const int stride = img.bytesPerLine() / 4;
  uint32_t* base = reinterpret_cast<uint32_t*>(img.bits());
  const uint32_t pixel = colour.rgba();

  const int left = std::max(0, static_cast<int>(std::floor(canvas.left() * dpr)));
  const int right = std::min(img.width() - 1, static_cast<int>(std::ceil(canvas.right() * dpr)));
  const int top = std::max(0, static_cast<int>(std::floor(canvas.top() * dpr)));
  const int bottom = std::min(img.height() - 1, static_cast<int>(std::ceil(canvas.bottom() * dpr)));
  if (right < left || bottom < top)
  {
    return;
  }

  for (double x : xPixels)
  {
    const int px = static_cast<int>(std::lround(x * dpr));
    if (px < left || px > right)
    {
      continue;
    }
    uint32_t* q = base + static_cast<size_t>(top) * stride + px;
    for (int y = top; y <= bottom; y += 2, q += 2 * stride)
    {
      *q = pixel;
    }
  }
  for (double y : yPixels)
  {
    const int py = static_cast<int>(std::lround(y * dpr));
    if (py < top || py > bottom)
    {
      continue;
    }
    uint32_t* row = base + static_cast<size_t>(py) * stride;
    for (int x = left; x <= right; x += 2)
    {
      row[x] = pixel;
    }
  }
}

// Draws a decimated curve straight into the layer's pixels.
//
// `poly` is the min and the max of each pixel column, so the shape is a run
// of vertical spans joined end to end - and handing that to QPainter as a
// polyline is startlingly expensive: stroking one dense band across a wide
// pane measures ~46 ms here, against a fraction of a millisecond to write
// the same pixels. That difference is most of what made panning a log of
// noisy signals feel stuck. Nothing is lost visually: a decimated curve is
// a hard one-pixel-wide run per column either way, and it is already drawn
// without antialiasing for the same reason.
void ULogPlotWidget::rasterizeBand(QImage& img, const QPolygonF& poly, const QColor& colour,
                                   const QRectF& canvas, qreal dpr)
{
  if (poly.isEmpty() || img.isNull())
  {
    return;
  }
  const int stride = img.bytesPerLine() / 4;
  uint32_t* base = reinterpret_cast<uint32_t*>(img.bits());
  const uint32_t pixel = colour.rgba();  // opaque, so premultiplication is a no-op

  const int clipLeft = std::max(0, static_cast<int>(std::floor(canvas.left() * dpr)));
  const int clipRight = std::min(img.width() - 1, static_cast<int>(std::ceil(canvas.right() * dpr)));
  const int clipTop = std::max(0, static_cast<int>(std::floor(canvas.top() * dpr)));
  const int clipBottom = std::min(img.height() - 1, static_cast<int>(std::ceil(canvas.bottom() * dpr)));
  const int columns = clipRight - clipLeft + 1;
  if (columns <= 0 || clipBottom < clipTop)
  {
    return;
  }

  // Pass one: the curve's topmost and bottommost row in each pixel column.
  // Kept in scratch buffers that live across calls - this runs once per
  // curve per frame while a pan is in flight.
  static thread_local std::vector<int> topRow;
  static thread_local std::vector<int> bottomRow;
  topRow.assign(static_cast<size_t>(columns), std::numeric_limits<int>::max());
  bottomRow.assign(static_cast<size_t>(columns), std::numeric_limits<int>::min());

  auto mark = [&](int px, double ya, double yb) {
    if (px < clipLeft || px > clipRight)
    {
      return;
    }
    int y0 = static_cast<int>(std::lround(std::min(ya, yb) * dpr));
    int y1 = static_cast<int>(std::lround(std::max(ya, yb) * dpr));
    y0 = std::max(y0, clipTop);
    y1 = std::min(y1, clipBottom);
    if (y1 < y0)
    {
      return;  // this part of the curve is outside the canvas
    }
    const size_t col = static_cast<size_t>(px - clipLeft);
    topRow[col] = std::min(topRow[col], y0);
    bottomRow[col] = std::max(bottomRow[col], y1);
  };

  // Every segment of the polyline, not only the vertical ones: the near
  // horizontal pieces joining one column to the next are what keeps a flat
  // signal a continuous line rather than a row of dashes.
  for (int i = 1; i < poly.size(); ++i)
  {
    const QPointF& a = poly[i - 1];
    const QPointF& b = poly[i];
    const int xa = static_cast<int>(std::lround(a.x() * dpr));
    const int xb = static_cast<int>(std::lround(b.x() * dpr));
    if (xa == xb)
    {
      mark(xa, a.y(), b.y());
      continue;
    }
    const double slope = (b.y() - a.y()) / (b.x() - a.x());
    const int step = xb > xa ? 1 : -1;
    for (int px = xa; px != xb + step; px += step)
    {
      // The segment's extent within this column, so the line stays
      // connected however steeply it runs.
      const double xStart = px / dpr;
      const double xEnd = (px + step) / dpr;
      const double ya = a.y() + slope * (std::clamp(xStart, std::min(a.x(), b.x()), std::max(a.x(), b.x())) - a.x());
      const double yb = a.y() + slope * (std::clamp(xEnd, std::min(a.x(), b.x()), std::max(a.x(), b.x())) - a.x());
      mark(px, ya, yb);
    }
  }
  if (poly.size() == 1)
  {
    mark(static_cast<int>(std::lround(poly.first().x() * dpr)), poly.first().y(), poly.first().y());
  }

  // Pass two: fill, a block of rows at a time. Walking each column top to
  // bottom instead touches a fresh cache line for every pixel - the image
  // is stored row by row - and measures five times slower on a wide pane.
  constexpr int kRowBlock = 16;
  for (int blockTop = clipTop; blockTop <= clipBottom; blockTop += kRowBlock)
  {
    const int blockBottom = std::min(blockTop + kRowBlock - 1, clipBottom);
    for (int col = 0; col < columns; ++col)
    {
      const int top = topRow[static_cast<size_t>(col)];
      const int bottom = bottomRow[static_cast<size_t>(col)];
      if (top > bottom)
      {
        continue;  // nothing drawn in this column
      }
      const int y0 = std::max(top, blockTop);
      const int y1 = std::min(bottom, blockBottom);
      if (y1 < y0)
      {
        continue;
      }
      uint32_t* q = base + static_cast<size_t>(y0) * stride + clipLeft + col;
      for (int y = y0; y <= y1; ++y, q += stride)
      {
        *q = pixel;
      }
    }
  }
}

void ULogPlotWidget::paintStaticLayer(QPainter& p, const QRectF& canvas, QVector<int>& bands)
{
  const QColor gridColor = palette().color(QPalette::Mid);
  const QColor textColor = palette().color(QPalette::Text);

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

  // The dotted grid goes straight into the pixels as well. A dashed pen
  // turns each grid line into hundreds of separate little strokes, which
  // measured 1.4 ms a frame here - six times what the curves cost.
  {
    const qreal dpr = _layer.devicePixelRatio();
    QVector<double> xPix;
    QVector<double> yPix;
    xPix.reserve(xTicks.size());
    yPix.reserve(yTicks.size());
    for (double t : xTicks)
    {
      xPix.append(xToPixel(t, canvas));
    }
    for (double t : yTicks)
    {
      yPix.append(yToPixel(t, canvas));
    }
    p.end();
    rasterizeGrid(_layer, xPix, yPix, gridColor, canvas, dpr);
    p.begin(&_layer);
    p.setFont(font());
  }

  p.setPen(QPen(gridColor, 1));
  p.drawRect(canvas);

  p.setPen(textColor);
  if (_isXY)
  {
    p.drawText(QPointF(canvas.left() + 4, canvas.top() - 2), "XY");
  }
  const QFontMetrics fm = p.fontMetrics();
  const double xStep = (xTicks.size() > 1) ? (xTicks[1] - xTicks[0]) : 0.0;
  const double yStep = (yTicks.size() > 1) ? (yTicks[1] - yTicks[0]) : 0.0;
  for (double t : xTicks)
  {
    const QString label = plotFormatTick(t, xStep);
    p.drawText(QPointF(xToPixel(t, canvas) - fm.horizontalAdvance(label) / 2.0, canvas.bottom() + fm.ascent() + 3),
               label);
  }
  for (double t : yTicks)
  {
    const QString label = plotFormatTick(t, yStep);
    p.drawText(QPointF(canvas.left() - fm.horizontalAdvance(label) - 5, yToPixel(t, canvas) + fm.ascent() / 2.0 - 1),
               label);
  }

  // Curves, clipped to the canvas.
  p.save();
  p.setClipRect(canvas);
  for (int index = 0; index < _curves.size(); ++index)
  {
    Curve& c = _curves[index];
    if (c.hidden)
    {
      continue;
    }
    if (!c.cacheValid)
    {
      if (_isXY)
      {
        projectXYCurve(c, canvas);
      }
      else
      {
        c.cacheDecimated = decimate(*c.data, canvas, c.cachedPoly);
      }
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

    if (c.cacheDecimated && (_style == Lines || _style == Steps || _style == LinesAndDots))
    {
      // A dense band is written into the pixels directly, once this
      // painter is done with the image.
      bands.append(index);
      continue;
    }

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
    else if (_isXY)
    {
      for (int i = 0; i < c.segmentStarts.size(); ++i)
      {
        const int start = c.segmentStarts[i];
        const int end = i + 1 < c.segmentStarts.size() ? c.segmentStarts[i + 1] : poly.size();
        if (end - start > 1)
        {
          p.setPen(QPen(c.color, lineWidth));
          p.drawPolyline(poly.constData() + start, end - start);
        }
        else
        {
          p.setPen(QPen(c.color, 3.0));
          p.drawPoint(poly[start]);
        }
      }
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
}

void ULogPlotWidget::paintEvent(QPaintEvent*)
{
  // How long this pane takes to draw is what scheduleUpdate() paces the
  // next repaint by, so it is measured on every path out of here.
  struct FrameTimer
  {
    QElapsedTimer timer;
    qint64& outMs;
    QElapsedTimer& since;
    explicit FrameTimer(qint64& ms, QElapsedTimer& s) : outMs(ms), since(s) { timer.start(); }
    ~FrameTimer()
    {
      outMs = timer.elapsed();
      since.restart();
    }
  } frame(_lastPaintMs, _sinceLastPaint);

  if (_yDirty)
  {
    recomputeYRange();  // no-op unless the Y axis is auto-scaling
    _yDirty = false;
  }

  QPainter p(this);
  const QRectF canvas = canvasRect();

  // Background, grid, axis labels and curves come from the cached layer;
  // only the things that follow the pointer are painted per repaint.
  ensureStaticLayer(canvas);
  if (_layer.isNull())
  {
    p.fillRect(rect(), palette().base());
    return;
  }
  p.drawImage(0, 0, _layer);

  // Selection highlight - shows which plot a double-clicked tree item
  // will be sent to. Kept out of the layer so selecting a plot does not
  // redraw its curves.
  if (_selected)
  {
    p.setPen(QPen(QColor(0x15, 0x65, 0xc0), 2));
    p.drawRect(rect().adjusted(1, 1, -2, -2));
  }

  if (_curves.isEmpty())
  {
    return;
  }

  // Replay position: thick and red, so that during playback it reads as
  // the flight's current time rather than as another cursor line.
  if (_isXY && _replayVisible)
  {
    drawXYReplay(p, canvas);
  }
  else if (_replayVisible && _replayTime >= _xMin && _replayTime <= _xMax)
  {
    const double px = xToPixel(_replayTime, canvas);
    // An opaque casing under a dark red line: the default curve palette
    // contains a red of its own, and a thin marker in a similar red
    // disappears into it exactly when the plot is busiest.
    const QColor markerColour(0xb7, 0x1c, 0x1c);
    p.setPen(QPen(Qt::white, 6.0));
    p.drawLine(QPointF(px, canvas.top()), QPointF(px, canvas.bottom()));
    p.setPen(QPen(markerColour, 3.0));
    p.drawLine(QPointF(px, canvas.top()), QPointF(px, canvas.bottom()));

    // Playhead arrows at both ends, which read as a position marker
    // whatever the curves underneath are doing.
    p.setPen(Qt::NoPen);
    p.setBrush(markerColour);
    QPolygonF top;
    top << QPointF(px - 6, canvas.top()) << QPointF(px + 6, canvas.top()) << QPointF(px, canvas.top() + 8);
    p.drawPolygon(top);
    QPolygonF bottom;
    bottom << QPointF(px - 6, canvas.bottom()) << QPointF(px + 6, canvas.bottom())
            << QPointF(px, canvas.bottom() - 8);
    p.drawPolygon(bottom);

    // A small tab at the top carrying the time, so the marker says what
    // it is even in a plot the reader has just glanced at.
    const QString label = QString::number(_replayTime, 'f', 3) + " s";
    const QFontMetrics metrics(p.font());
    // Inside the canvas: the top margin is only a few pixels, so a tab
    // above it would be clipped by the widget edge.
    const QRectF tab(px - metrics.horizontalAdvance(label) / 2.0 - 4, canvas.top() + 2,
                      metrics.horizontalAdvance(label) + 8, metrics.height() + 2);
    p.setPen(Qt::NoPen);
    p.setBrush(markerColour);
    p.drawRect(tab);
    p.setPen(Qt::white);
    p.drawText(tab, Qt::AlignCenter, label);
  }

  // Time tracker + per-curve value readout at that time.
  if (!_isXY && _trackerVisible && _trackerTime >= _xMin && _trackerTime <= _xMax)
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
      if (!std::isfinite(d.y[idx]))
      {
        continue;  // a NaN would make QPainter draw an undefined ellipse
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
    // Below the tick-label strip, not across it.
    const QFontMetrics metrics(p.font());
    const int y = static_cast<int>(canvas.bottom()) + tickBandHeight(metrics) + row * legendRowHeight(metrics) +
                  metrics.ascent();
    // A hidden curve keeps its row so it can be brought back, but is
    // drawn faded with a dashed swatch - it has to be obvious at a glance
    // which signals are on the plot and which are only listed.
    const int swatch = y - metrics.ascent() / 2 + 1;
    if (c.hidden)
    {
      QColor faded = c.color;
      faded.setAlpha(90);
      p.setPen(QPen(faded, 2, Qt::DotLine));
    }
    else
    {
      p.setPen(QPen(c.color, 2));
    }
    p.drawLine(static_cast<int>(canvas.left()), swatch, static_cast<int>(canvas.left()) + 14, swatch);

    QString label = c.name;
    if (!_isXY && _trackerVisible)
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
        label += "  =  " + plotFormatValue(d.y[idx]);
      }
    }
    QColor textColour = palette().color(QPalette::Text);
    if (c.hidden)
    {
      textColour.setAlpha(110);
    }
    p.setPen(textColour);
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

  // Floating name/value readout at the cursor. Drawn last so it sits over
  // the curves, and not while a drag gesture is mid-flight (it would just
  // be in the way).
  if (_valueTooltip && _hovering && !_panning && !_rubberBand && canvas.contains(_hoverPos))
  {
    drawValueTooltip(p, canvas);
  }
}

void ULogPlotWidget::drawValueTooltip(QPainter& p, const QRectF& canvas) const
{
  const double t = pixelToX(_hoverPos.x(), canvas);
  const QFontMetrics fm(p.font());

  // One row per curve: its colour, and its value at the hovered time
  // (nearest sample). The header is the time itself - omitted on an XY
  // plot, where the X axis is a value, not a timestamp.
  struct Row
  {
    QColor color;
    QString text;
  };
  QVector<Row> rows;
  for (const Curve& c : _curves)
  {
    // A hidden curve is not under the cursor, so it does not belong in
    // the box that says what is.
    if (c.hidden)
    {
      continue;
    }
    const ULogCurveData& d = *c.data;
    if (d.x.empty())
    {
      continue;
    }
    if (_isXY)
    {
      double best = std::numeric_limits<double>::infinity();
      size_t nearest = d.x.size();
      for (size_t i = 0; i < d.x.size(); ++i)
      {
        if (!std::isfinite(d.x[i]) || !std::isfinite(d.y[i]))
        {
          continue;
        }
        const double dx = xToPixel(d.x[i], canvas) - _hoverPos.x();
        const double dy = yToPixel(d.y[i], canvas) - _hoverPos.y();
        const double distance = dx * dx + dy * dy;
        if (distance < best)
        {
          best = distance;
          nearest = i;
        }
      }
      if (nearest != d.x.size())
      {
        rows.append({ c.color, QString("%1  (%2, %3)").arg(c.name, plotFormatValue(d.x[nearest]),
                                                            plotFormatValue(d.y[nearest])) });
      }
      continue;
    }
    auto it = std::lower_bound(d.x.begin(), d.x.end(), t);
    size_t idx = static_cast<size_t>(it - d.x.begin());
    if (idx >= d.x.size())
    {
      idx = d.x.size() - 1;
    }
    else if (idx > 0 && (d.x[idx] - t) > (t - d.x[idx - 1]))
    {
      --idx;  // snap to whichever neighbouring sample is closer in time
    }
    rows.append({ c.color, c.name + " = " + plotFormatValue(d.y[idx]) });
  }
  if (rows.isEmpty())
  {
    return;
  }

  const QString header = _isXY ? QString() : QString("t = %1 s").arg(t, 0, 'f', 3);

  constexpr int kPad = 6;
  constexpr int kSwatch = 14;
  constexpr int kGap = 6;
  const int lineH = fm.height() + 2;
  int textW = header.isEmpty() ? 0 : fm.horizontalAdvance(header);
  for (const Row& r : rows)
  {
    textW = std::max(textW, fm.horizontalAdvance(r.text));
  }
  const int boxW = kPad * 2 + kSwatch + kGap + textW;
  const int boxH = kPad * 2 + (rows.size() + (header.isEmpty() ? 0 : 1)) * lineH;

  // Beside the cursor, flipped to whichever side keeps it inside the
  // widget so it never spills off the edge or hides under the pointer.
  int bx = _hoverPos.x() + 16;
  int by = _hoverPos.y() + 16;
  if (bx + boxW > width() - 2)
  {
    bx = _hoverPos.x() - 16 - boxW;
  }
  if (by + boxH > height() - 2)
  {
    by = _hoverPos.y() - 16 - boxH;
  }
  bx = std::max(2, bx);
  by = std::max(2, by);
  const QRect box(bx, by, boxW, boxH);

  p.save();
  p.setRenderHint(QPainter::Antialiasing, true);
  p.setClipping(false);  // the box may overhang the canvas onto the margins
  p.setPen(QPen(palette().color(QPalette::Mid), 1));
  QColor fill = palette().color(QPalette::ToolTipBase);
  fill.setAlpha(235);
  p.setBrush(fill);
  p.drawRoundedRect(box, 4, 4);

  const QColor headerColor = palette().color(QPalette::ToolTipText);
  const int textX = box.left() + kPad + kSwatch + kGap;
  int y = box.top() + kPad + fm.ascent();
  if (!header.isEmpty())
  {
    p.setPen(headerColor);
    p.drawText(box.left() + kPad, y, header);
    y += lineH;
  }
  for (const Row& r : rows)
  {
    const int swatchY = y - fm.ascent() / 2;
    p.setPen(QPen(r.color, 2));
    p.drawLine(box.left() + kPad, swatchY, box.left() + kPad + kSwatch, swatchY);
    p.setPen(headerColor);
    p.drawText(textX, y, r.text);
    y += lineH;
  }
  p.restore();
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
  _yDirty = true;
  scheduleUpdate();
  emit viewXRangeChangedByUser(_xMin, _xMax);
  event->accept();
}

void ULogPlotWidget::mousePressEvent(QMouseEvent* event)
{
  // A click on a curve's legend row picks its colour - the legend is
  // where the eye already is when the colours need sorting out.
  if (event->button() == Qt::LeftButton)
  {
    const int row = legendRowAt(event->pos());
    if (row >= 0)
    {
      pickCurveColor(_curves[row].name);
      event->accept();
      return;
    }
  }

  emit selected();

  if (_curves.isEmpty())
  {
    return;
  }

  // Plain left drags a zoom-selection rectangle; Ctrl+left pans instead.
  if (event->button() == Qt::LeftButton && (event->modifiers() & Qt::ControlModifier))
  {
    _panning = true;
    _dragStart = event->pos();
    setCursor(Qt::ClosedHandCursor);
  }
  else if (event->button() == Qt::LeftButton)
  {
    _rubberBand = true;
    _dragStart = event->pos();
    _dragCurrent = event->pos();
  }
}

void ULogPlotWidget::mouseMoveEvent(QMouseEvent* event)
{
  const QRectF canvas = canvasRect();

  // Remember where the pointer is for the hover value box, whatever else
  // this move turns out to be doing.
  _hoverPos = event->pos();
  const bool wasHovering = _hovering;
  _hovering = !_curves.isEmpty() && canvas.contains(event->pos());

  if (_rubberBand)
  {
    _dragCurrent = event->pos();
    scheduleUpdate();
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
    _yDirty = true;  // recomputed in the repaint, not per move event
    scheduleUpdate();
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
    scheduleUpdate();
    emit trackerMovedByUser(t);
  }
  else if (_hovering || wasHovering)
  {
    // XY plots and the moment the pointer leaves the canvas: the tracker
    // did not repaint, but the hover box still has to move (or clear).
    scheduleUpdate();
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
      const auto canvas = canvasRect();
      if (r.width() < 5 && r.height() < 5 && canvas.contains(event->pos()))
      {
        if (!_isXY)
          emit timeClicked(pixelToX(event->pos().x(), canvas));
        else
          seekXY(event->pos(), canvas);
      }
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

void ULogPlotWidget::seekXY(const QPoint& pos, const QRectF& canvas)
{
  // Hit-test in screen space so zoom and different X/Y scales are respected.
  // Search original samples, since decimation drops the timestamp at crossings.
  double best = 12 * 12, time = 0;
  bool found = false;
  for (const auto& curve : _curves)
  {
    const auto& times = curve.sourceData->xyTime;
    const auto& d = *curve.data;
    if (curve.hidden || times.size() != d.x.size() || times.size() != d.y.size())
      continue;
    for (size_t i = 0; i < times.size(); ++i)
    {
      const double dx = xToPixel(d.x[i], canvas) - pos.x();
      const double dy = yToPixel(d.y[i], canvas) - pos.y();
      const double distance = dx * dx + dy * dy;
      if (distance < best)
      {
        found = true;
        best = distance;
        time = times[i];
      }
    }
  }
  if (found)
    emit timeClicked(time);
}

void ULogPlotWidget::mouseDoubleClickEvent(QMouseEvent* event)
{
  if (_curves.isEmpty())
  {
    return;
  }

  // Double-clicking a curve - either its line on the canvas or its row in
  // the legend - takes it off the plot and puts it back, so one signal can
  // be pulled out of a crowded plot without losing it. Anywhere else keeps
  // the old meaning: zoom to fit.
  int index = legendRowAt(event->pos());
  if (index < 0)
  {
    index = curveLineAt(event->pos());
  }
  if (index >= 0 && index < _curves.size())
  {
    setCurveHidden(_curves[index].name, !_curves[index].hidden);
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
  // Filling the grid with one plot and going back again. With a single
  // plot there is nothing to fill, so the entry is only useful once the
  // grid has been split.
  QAction* maximize = menu.addAction(_maximized ? "Restore Tiled Layout" : "Maximize This Plot");
  menu.addSeparator();
  QAction* splitH = menu.addAction("Split Horizontally");
  QAction* splitV = menu.addAction("Split Vertically");
  menu.addSeparator();
  QAction* clear = menu.addAction("Remove All Curves");
  clear->setEnabled(!_curves.isEmpty());

  QMenu* colourMenu = menu.addMenu("Curve Colour");
  colourMenu->setEnabled(!_curves.isEmpty());
  QVector<QAction*> colourActions;
  for (const Curve& c : _curves)
  {
    // A swatch of the curve's own colour, so the menu reads like the
    // legend it corresponds to.
    QPixmap swatch(12, 12);
    swatch.fill(c.color);
    QAction* action = colourMenu->addAction(QIcon(swatch), c.name);
    colourActions.append(action);
  }

  // Checkable, so the menu shows which curves are currently on the plot -
  // the same state double-clicking a line toggles.
  QMenu* showMenu = menu.addMenu("Show Curve");
  showMenu->setEnabled(!_curves.isEmpty());
  QVector<QAction*> showActions;
  for (const Curve& c : _curves)
  {
    QAction* action = showMenu->addAction(c.name);
    action->setCheckable(true);
    action->setChecked(!c.hidden);
    showActions.append(action);
  }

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

  const int showIdx = showActions.indexOf(chosen);
  if (showIdx >= 0 && showIdx < _curves.size())
  {
    setCurveHidden(_curves[showIdx].name, !_curves[showIdx].hidden);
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

  if (chosen == maximize)
  {
    emit maximizeRequested();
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
    const int colourIdx = colourActions.indexOf(chosen);
    if (colourIdx >= 0)
    {
      pickCurveColor(colourActions[colourIdx]->text());
      return;
    }
    const int idx = removeActions.indexOf(chosen);
    if (idx >= 0)
    {
      removeCurve(removeActions[idx]->text());
    }
  }
}

void ULogPlotWidget::pickCurveColor(const QString& name)
{
  const QColor current = curveColor(name);
  const QColor chosen = QColorDialog::getColor(current.isValid() ? current : Qt::white, this,
                                                QString("Colour for %1").arg(name));
  setCurveColor(name, chosen);
}

// Which drawn curve, if any, passes within a few pixels of `pos`.
//
// Hit-tested against the cached polylines - what is actually on screen -
// so a decimated curve is picked where its zigzag is drawn rather than
// where its raw samples would have been.
int ULogPlotWidget::curveLineAt(const QPoint& pos) const
{
  // Generous enough to hit a 1 px line without having to be exact, tight
  // enough that two curves a few pixels apart stay separable.
  constexpr double kTolerance = 5.0;
  const QPointF point(pos);

  int best = -1;
  double bestDistance = kTolerance;

  // Backwards, so the curve drawn last (on top) wins where lines overlap.
  for (int i = _curves.size() - 1; i >= 0; --i)
  {
    const Curve& c = _curves[i];
    // Only what is drawn can be clicked; a hidden curve is brought back
    // from its legend row instead.
    if (c.hidden || !c.cacheValid || c.cachedPoly.size() < 2)
    {
      continue;
    }

    int nextSegment = 1;
    for (int k = 0; k + 1 < c.cachedPoly.size(); ++k)
    {
      if (_isXY && nextSegment < c.segmentStarts.size() && k + 1 == c.segmentStarts[nextSegment])
      {
        ++nextSegment;
        continue;
      }
      const QPointF a = c.cachedPoly[k];
      const QPointF b = c.cachedPoly[k + 1];
      const QPointF ab = b - a;
      const double lengthSq = ab.x() * ab.x() + ab.y() * ab.y();

      // Distance from the point to this segment, clamped to its ends so a
      // gap between segments cannot report a false hit.
      double distance = 0.0;
      if (lengthSq < 1e-9)
      {
        distance = std::hypot(point.x() - a.x(), point.y() - a.y());
      }
      else
      {
        const QPointF ap = point - a;
        double u = (ap.x() * ab.x() + ap.y() * ab.y()) / lengthSq;
        u = std::max(0.0, std::min(1.0, u));
        const QPointF closest = a + ab * u;
        distance = std::hypot(point.x() - closest.x(), point.y() - closest.y());
      }

      if (distance < bestDistance)
      {
        bestDistance = distance;
        best = i;
        break;  // this curve is already close enough; try the next one
      }
    }
  }
  return best;
}

// Which legend row, if any, a point below the canvas falls on.
int ULogPlotWidget::legendRowAt(const QPoint& pos) const
{
  if (_curves.isEmpty())
  {
    return -1;
  }
  const QRectF canvas = canvasRect();
  const QFontMetrics metrics(font());
  const int top = static_cast<int>(canvas.bottom()) + tickBandHeight(metrics);
  if (pos.y() < top || pos.x() < canvas.left())
  {
    return -1;
  }
  const int row = (pos.y() - top) / legendRowHeight(metrics);
  return row < _curves.size() ? row : -1;
}

void ULogPlotWidget::dragEnterEvent(QDragEnterEvent* event)
{
  if (event->mimeData()->hasFormat(kCurveMimeType) || event->mimeData()->hasFormat(kXYMimeType))
  {
    event->acceptProposedAction();
  }
}

// Accepting the enter is not enough once the viewer is drawn through
// ScreenScaling's fit view: the QGraphicsProxyWidget in between hands every
// move to us un-accepted (a plain widget window pre-accepts them after an
// accepted enter), and a move left rejected makes Qt cancel the drop.
void ULogPlotWidget::dragMoveEvent(QDragMoveEvent* event)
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
