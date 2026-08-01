#include "plot_widget.h"

#include <QPainter>
#include <algorithm>
#include <limits>

PlotWidget::PlotWidget(QWidget* parent) : QWidget(parent)
{
  _clock.start();
  setMinimumHeight(200);
}

QColor PlotWidget::colorForIndex(int index)
{
  static const QColor palette[] = {
    QColor(0x1f, 0x77, 0xb4), QColor(0xd6, 0x27, 0x28), QColor(0x2c, 0xa0, 0x2c),
    QColor(0xff, 0x7f, 0x0e), QColor(0x94, 0x67, 0xbd), QColor(0x8c, 0x56, 0x4b),
    QColor(0xe3, 0x77, 0xc2), QColor(0x7f, 0x7f, 0x7f),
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

void PlotWidget::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.fillRect(rect(), palette().base());

  const QRectF plotArea = rect().adjusted(8, 8, -8, -28);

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
      yMin = std::min(yMin, p.y());
      yMax = std::max(yMax, p.y());
      hasSamples = true;
    }
  }
  if (!hasSamples)
  {
    yMin = 0.0;
    yMax = 1.0;
  }
  else if (yMin == yMax)
  {
    yMin -= 1.0;
    yMax += 1.0;
  }
  else
  {
    // A little headroom so curves don't touch the plot edges.
    const double pad = (yMax - yMin) * 0.05;
    yMin -= pad;
    yMax += pad;
  }

  auto toPoint = [&](const QPointF& sample) {
    const double xFrac = (sample.x() - tMin) / _timeWindowSecs;
    const double yFrac = (sample.y() - yMin) / (yMax - yMin);
    return QPointF(plotArea.left() + xFrac * plotArea.width(), plotArea.bottom() - yFrac * plotArea.height());
  };

  painter.setPen(QPen(palette().color(QPalette::Mid), 1));
  painter.drawRect(plotArea);
  for (int i = 1; i < 4; ++i)
  {
    const double y = plotArea.top() + plotArea.height() * i / 4.0;
    painter.drawLine(QPointF(plotArea.left(), y), QPointF(plotArea.right(), y));
  }

  painter.setPen(palette().color(QPalette::Text));
  painter.drawText(QRectF(plotArea.left(), plotArea.bottom() + 2, plotArea.width(), 14), Qt::AlignLeft,
                    QString("%1s window").arg(_timeWindowSecs, 0, 'f', 0));
  painter.drawText(QRectF(plotArea.left(), plotArea.top() - 16, plotArea.width(), 14), Qt::AlignLeft,
                    QString("max: %1").arg(yMax, 0, 'f', 3));
  painter.drawText(QRectF(plotArea.left(), plotArea.bottom() - 14, plotArea.width(), 14), Qt::AlignLeft,
                    QString("min: %1").arg(yMin, 0, 'f', 3));

  int legendX = static_cast<int>(plotArea.left());
  for (auto it = _series.constBegin(); it != _series.constEnd(); ++it)
  {
    const Series& series = it.value();

    if (series.samples.size() >= 2)
    {
      QPolygonF polyline;
      polyline.reserve(series.samples.size());
      for (const QPointF& sample : series.samples)
      {
        if (sample.x() >= tMin)
        {
          polyline.append(toPoint(sample));
        }
      }
      painter.setPen(QPen(series.color, 2));
      painter.drawPolyline(polyline);
    }

    painter.setPen(QPen(series.color, 2));
    painter.drawLine(legendX, height() - 8, legendX + 12, height() - 8);
    painter.setPen(palette().color(QPalette::Text));
    painter.drawText(legendX + 16, height() - 4, it.key());
    legendX += 16 + painter.fontMetrics().horizontalAdvance(it.key()) + 16;
  }
}
