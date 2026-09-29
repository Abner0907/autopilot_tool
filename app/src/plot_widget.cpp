#include "plot_widget.h"
#include "plot_render.h"

#include <QPainter>
#include <QMenu>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QMimeData>
#include <QContextMenuEvent>
#include <QFontMetrics>
#include <algorithm>
#include <limits>

namespace
{
constexpr int kMarginLeft = 58;
constexpr int kMarginRight = 8;
constexpr int kMarginTop = 6;
// The strip under the canvas holding the x-axis tick labels, and one
// legend row below it - derived from the font so the two cannot overlap.
int tickBandHeight(const QFontMetrics& metrics)
{
  return metrics.height() + 5;
}

int legendRowHeight(const QFontMetrics& metrics)
{
  return metrics.height() + 3;
}
constexpr const char* kInspectorCurveMime = "application/x-mavlink-inspector-curve";
}  // namespace

const char* inspectorCurveMimeType()
{
  return kInspectorCurveMime;
}

PlotWidget::PlotWidget(QWidget* parent) : QWidget(parent)
{
  _clock.start();
  setMinimumHeight(200);
  setAcceptDrops(true);
}

void PlotWidget::dragEnterEvent(QDragEnterEvent* event)
{
  if (event->mimeData()->hasFormat(kInspectorCurveMime))
  {
    event->acceptProposedAction();
  }
}

// Needed as well as the enter when the window is drawn through
// ScreenScaling's fit view (small screens): the proxy there delivers moves
// un-accepted, and a rejected move cancels the drop.
void PlotWidget::dragMoveEvent(QDragMoveEvent* event)
{
  if (event->mimeData()->hasFormat(kInspectorCurveMime))
  {
    event->acceptProposedAction();
  }
}

void PlotWidget::dropEvent(QDropEvent* event)
{
  if (!event->mimeData()->hasFormat(kInspectorCurveMime))
  {
    return;
  }
  const QStringList payload =
      QString::fromUtf8(event->mimeData()->data(kInspectorCurveMime)).split('\n', Qt::SkipEmptyParts);
  if (!payload.isEmpty())
  {
    emit curvesDropped(payload);
  }
  event->acceptProposedAction();
}

QColor PlotWidget::colorForIndex(int index)
{
  static const QColor palette[] = {
    QColor(0x1f, 0x77, 0xb4), QColor(0xd6, 0x27, 0x28), QColor(0x2c, 0xa0, 0x2c),
    QColor(0xff, 0x7f, 0x0e), QColor(0x94, 0x67, 0xbd), QColor(0x8c, 0x56, 0x4b),
    QColor(0xe3, 0x77, 0xc2), QColor(0x17, 0xbe, 0xcf), QColor(0xbc, 0xbd, 0x22),
    QColor(0x7f, 0x7f, 0x7f),
  };
  return palette[index % (sizeof(palette) / sizeof(palette[0]))];
}

void PlotWidget::addSeries(const QString& name)
{
  if (_series.contains(name))
  {
    return;
  }
  Series series;
  series.color = colorForIndex(_series.size());
  _series.insert(name, series);
}

void PlotWidget::removeSeries(const QString& name)
{
  _series.remove(name);
}

void PlotWidget::clearSeries()
{
  _series.clear();
}

void PlotWidget::setCurveStyle(CurveStyle style)
{
  if (_style != style)
  {
    _style = style;
    update();
  }
}

void PlotWidget::pushSample(const QString& name, double value)
{
  auto it = _series.find(name);
  if (it == _series.end())
  {
    return;
  }

  const double t = _clock.elapsed() / 1000.0;
  it->samples.append(QPointF(t, value));

  const double cutoff = t - _timeWindowSecs;
  while (!it->samples.isEmpty() && it->samples.first().x() < cutoff)
  {
    it->samples.removeFirst();
  }
}

QRectF PlotWidget::canvasRect() const
{
  const QFontMetrics metrics(font());
  const int legendRows = _series.isEmpty() ? 0 : _series.size();
  const int bottom = tickBandHeight(metrics) + legendRows * legendRowHeight(metrics) + 4;
  QRectF r = QRectF(rect()).adjusted(kMarginLeft, kMarginTop, -kMarginRight, -bottom);
  if (r.width() < 10 || r.height() < 10)
  {
    r = QRectF(rect()).adjusted(kMarginLeft, kMarginTop, -kMarginRight, -tickBandHeight(metrics));
  }
  return r;
}

void PlotWidget::contextMenuEvent(QContextMenuEvent* event)
{
  QMenu menu(this);
  QMenu* styleMenu = menu.addMenu("Line Style");

  struct StyleEntry
  {
    const char* label;
    CurveStyle style;
  };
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

  menu.addSeparator();
  QMenu* windowMenu = menu.addMenu("Time Window");
  QVector<QAction*> windowActions;
  static const double kWindows[] = { 10.0, 30.0, 60.0, 120.0 };
  for (double secs : kWindows)
  {
    QAction* a = windowMenu->addAction(QString("%1 s").arg(secs, 0, 'f', 0));
    a->setCheckable(true);
    a->setChecked(std::abs(_timeWindowSecs - secs) < 1e-9);
    windowActions.append(a);
  }

  menu.addSeparator();
  QMenu* removeMenu = menu.addMenu("Remove Curve");
  removeMenu->setEnabled(!_series.isEmpty());
  QVector<QAction*> removeActions;
  for (auto it = _series.constBegin(); it != _series.constEnd(); ++it)
  {
    removeActions.append(removeMenu->addAction(it.key()));
  }
  QAction* removeAll = menu.addAction("Remove All Curves");
  removeAll->setEnabled(!_series.isEmpty());

  QAction* chosen = menu.exec(event->globalPos());
  if (!chosen)
  {
    return;
  }

  const int removeIdx = removeActions.indexOf(chosen);
  if (removeIdx >= 0)
  {
    const QString name = removeActions[removeIdx]->text();
    removeSeries(name);
    emit curveRemovedByUser(name);
    update();
    return;
  }
  if (chosen == removeAll)
  {
    const QStringList names = seriesNames();
    clearSeries();
    for (const QString& n : names)
    {
      emit curveRemovedByUser(n);
    }
    update();
    return;
  }

  const int styleIdx = styleActions.indexOf(chosen);
  if (styleIdx >= 0)
  {
    setCurveStyle(kStyles[styleIdx].style);
    return;
  }
  const int windowIdx = windowActions.indexOf(chosen);
  if (windowIdx >= 0)
  {
    setTimeWindowSecs(kWindows[windowIdx]);
    update();
  }
}

void PlotWidget::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  painter.fillRect(rect(), palette().base());

  const QRectF canvas = canvasRect();

  if (_series.isEmpty())
  {
    painter.setPen(palette().color(QPalette::PlaceholderText));
    painter.drawText(rect(), Qt::AlignCenter, "Select numeric fields on the left to plot them here.");
    return;
  }

  const double tNow = _clock.elapsed() / 1000.0;
  const double tMin = tNow - _timeWindowSecs;

  double yMin = std::numeric_limits<double>::max();
  double yMax = std::numeric_limits<double>::lowest();
  bool hasSamples = false;
  for (const Series& series : _series)
  {
    for (const QPointF& p : series.samples)
    {
      if (p.x() >= tMin && std::isfinite(p.y()))
      {
        yMin = std::min(yMin, p.y());
        yMax = std::max(yMax, p.y());
        hasSamples = true;
      }
    }
  }
  if (!hasSamples)
  {
    yMin = 0.0;
    yMax = 1.0;
  }
  else if (yMax - yMin < 1e-12)
  {
    const double pad = std::max(1.0, std::abs(yMax) * 0.05);
    yMin -= pad;
    yMax += pad;
  }
  else
  {
    // A little headroom so curves don't touch the plot edges.
    const double pad = (yMax - yMin) * 0.05;
    yMin -= pad;
    yMax += pad;
  }

  auto xToPix = [&](double x) { return canvas.left() + (x - tMin) / _timeWindowSecs * canvas.width(); };
  auto yToPix = [&](double y) { return canvas.bottom() - (y - yMin) / (yMax - yMin) * canvas.height(); };

  const QColor gridColor = palette().color(QPalette::Mid);
  const QColor textColor = palette().color(QPalette::Text);

  QVector<double> xTicks;
  QVector<double> yTicks;
  plotNiceTicks(tMin, tNow, std::max(2, static_cast<int>(canvas.width() / 80)), xTicks);
  plotNiceTicks(yMin, yMax, std::max(2, static_cast<int>(canvas.height() / 40)), yTicks);

  painter.setPen(QPen(gridColor, 1, Qt::DotLine));
  for (double t : xTicks)
  {
    painter.drawLine(QPointF(xToPix(t), canvas.top()), QPointF(xToPix(t), canvas.bottom()));
  }
  for (double v : yTicks)
  {
    painter.drawLine(QPointF(canvas.left(), yToPix(v)), QPointF(canvas.right(), yToPix(v)));
  }

  painter.setPen(QPen(gridColor, 1));
  painter.drawRect(canvas);

  painter.setPen(textColor);
  const QFontMetrics fm = painter.fontMetrics();
  const double xStep = (xTicks.size() > 1) ? (xTicks[1] - xTicks[0]) : 0.0;
  const double yStep = (yTicks.size() > 1) ? (yTicks[1] - yTicks[0]) : 0.0;
  for (double t : xTicks)
  {
    const QString label = plotFormatTick(t, xStep);
    painter.drawText(QPointF(xToPix(t) - fm.horizontalAdvance(label) / 2.0, canvas.bottom() + fm.ascent() + 2),
                      label);
  }
  for (double v : yTicks)
  {
    const QString label = plotFormatTick(v, yStep);
    painter.drawText(QPointF(canvas.left() - fm.horizontalAdvance(label) - 4, yToPix(v) + fm.ascent() / 2.0 - 1),
                      label);
  }

  painter.save();
  painter.setClipRect(canvas);

  QPolygonF poly;
  for (auto it = _series.constBegin(); it != _series.constEnd(); ++it)
  {
    const Series& series = it.value();
    const QVector<QPointF>& s = series.samples;

    const bool decimated = plotDecimateMinMax(
        static_cast<size_t>(s.size()), [&](size_t i) { return s[static_cast<int>(i)].x(); },
        [&](size_t i) { return s[static_cast<int>(i)].y(); }, tMin, tNow, xToPix, yToPix,
        static_cast<int>(canvas.width()), _style == Steps, poly);

    // A decimated curve is a dense min/max zigzag where antialiasing costs
    // a lot and changes nothing visible; a width-1 cosmetic pen also keeps
    // Qt on its fast raster path.
    painter.setRenderHint(QPainter::Antialiasing, !decimated);
    const qreal lineWidth = decimated ? 1.0 : 1.6;

    if (_style == Dots)
    {
      painter.setPen(QPen(series.color, 4.0, Qt::SolidLine, Qt::RoundCap));
      painter.drawPoints(poly);
    }
    else if (_style == Sticks)
    {
      const double zeroPix = yToPix(0.0);
      const double baseline = std::min(std::max(zeroPix, canvas.top()), canvas.bottom());
      painter.setPen(QPen(series.color, lineWidth));
      QVector<QLineF> sticks;
      sticks.reserve(poly.size());
      for (const QPointF& pt : poly)
      {
        sticks.append(QLineF(pt.x(), baseline, pt.x(), pt.y()));
      }
      painter.drawLines(sticks);
    }
    else if (poly.size() >= 2)
    {
      painter.setPen(QPen(series.color, lineWidth));
      painter.drawPolyline(poly);
    }
    else if (poly.size() == 1)
    {
      painter.setPen(QPen(series.color, 3.0));
      painter.drawPoint(poly.first());
    }

    // Dots are only meaningful while individual samples are still
    // distinguishable; on a decimated curve they would merge into a smear.
    if (_style == LinesAndDots && !decimated && !poly.isEmpty())
    {
      painter.setPen(QPen(series.color, 4.0, Qt::SolidLine, Qt::RoundCap));
      painter.drawPoints(poly);
    }
  }
  painter.restore();

  // Legend: one row per series, with its latest value.
  int row = 0;
  for (auto it = _series.constBegin(); it != _series.constEnd(); ++it)
  {
    const Series& series = it.value();
    const QFontMetrics metrics(painter.font());
    const int y = static_cast<int>(canvas.bottom()) + tickBandHeight(metrics) + row * legendRowHeight(metrics) +
                  metrics.ascent();

    painter.setPen(QPen(series.color, 2));
    const int swatch = y - metrics.ascent() / 2 + 1;
    painter.drawLine(static_cast<int>(canvas.left()), swatch, static_cast<int>(canvas.left()) + 14, swatch);

    QString label = it.key();
    if (!series.samples.isEmpty())
    {
      label += "  =  " + plotFormatValue(series.samples.last().y());
    }
    painter.setPen(textColor);
    painter.drawText(static_cast<int>(canvas.left()) + 20, y, label);
    ++row;
  }
}
