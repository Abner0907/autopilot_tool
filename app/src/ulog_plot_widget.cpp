#include "ulog_plot_widget.h"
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
  _xySources.clear();
  // "Clear all curves" means all of them, including the ones being held
  // for a log that has them.
  _unresolved = QJsonArray();
  _unresolvedXY = false;
  update();
}

void ULogPlotWidget::setUnresolvedCurves(const QJsonArray& curves, bool wasXY)
{
  _unresolved = curves;
  _unresolvedXY = wasXY && !curves.isEmpty();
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

void ULogPlotWidget::setReplayMarker(double t, bool visible)
{
  if (_replayTime == t && _replayVisible == visible)
  {
    return;  // playback repaints every frame; do not repaint for nothing
  }
  _replayTime = t;
  _replayVisible = visible;
  update();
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

QRectF ULogPlotWidget::canvasRect() const
{
  const QFontMetrics metrics(font());
  const int legendRows = _curves.isEmpty() ? 0 : _curves.size();
  const int bottom = tickBandHeight(metrics) + legendRows * legendRowHeight(metrics) + 4;
  QRectF r = QRectF(rect()).adjusted(kMarginLeft, kMarginTop, -kMarginRight, -bottom);
  if (r.width() < 10 || r.height() < 10)
  {
    // Too small for the legend; keep the plot itself usable.
    r = QRectF(rect()).adjusted(kMarginLeft, kMarginTop, -kMarginRight, -tickBandHeight(metrics));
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

void ULogPlotWidget::setXYCurve(const QString& label, const QStringList& sourceNames,
                                const std::shared_ptr<const ULogCurveData>& xyData)
{
  if (!xyData || xyData->x.empty())
  {
    return;
  }
  // An XY plot holds exactly one curve; its X axis is another signal's
  // value rather than time, so mixing it with time curves is meaningless.
  _curves.clear();
  _isXY = true;
  _xySources = sourceNames;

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
  return plotDecimateMinMax(
      d.x.size(), [&](size_t i) { return d.x[i]; }, [&](size_t i) { return d.y[i]; }, _xMin, _xMax,
      [&](double x) { return xToPixel(x, canvas); }, [&](double y) { return yToPixel(y, canvas); },
      static_cast<int>(canvas.width()), _style == Steps, poly);
}

void ULogPlotWidget::niceTicks(double lo, double hi, int maxTicks, QVector<double>& ticks)
{
  plotNiceTicks(lo, hi, maxTicks, ticks);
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

  // Replay position: thick and red, so that during playback it reads as
  // the flight's current time rather than as another cursor line.
  if (_replayVisible && _replayTime >= _xMin && _replayTime <= _xMax)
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
    const QString label = QString::number(_replayTime, 'f', 1) + " s";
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
    // Below the tick-label strip, not across it.
    const QFontMetrics metrics(p.font());
    const int y = static_cast<int>(canvas.bottom()) + tickBandHeight(metrics) + row * legendRowHeight(metrics) +
                  metrics.ascent();
    p.setPen(QPen(c.color, 2));
    const int swatch = y - metrics.ascent() / 2 + 1;
    p.drawLine(static_cast<int>(canvas.left()), swatch, static_cast<int>(canvas.left()) + 14, swatch);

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
    const ULogCurveData& d = *c.data;
    if (d.x.empty())
    {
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
    rows.append({ c.color, QString("%1 = %2").arg(c.name).arg(d.y[idx], 0, 'g', 6) });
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

  // Remember where the pointer is for the hover value box, whatever else
  // this move turns out to be doing.
  _hoverPos = event->pos();
  const bool wasHovering = _hovering;
  _hovering = !_curves.isEmpty() && canvas.contains(event->pos());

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
  else if (_hovering || wasHovering)
  {
    // XY plots and the moment the pointer leaves the canvas: the tracker
    // did not repaint, but the hover box still has to move (or clear).
    update();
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
