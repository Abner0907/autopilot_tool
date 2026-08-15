#include "log_report_charts.h"

#include <QFont>
#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cmath>
#include <limits>

namespace loganalysis
{
namespace
{
// Report palette: distinguishable in colour, and still distinguishable
// printed in grey because each entry differs in lightness as well as hue.
const QColor kSeriesColours[] = {
  QColor(0x1f, 0x6f, 0xb2), QColor(0xd9, 0x6a, 0x0b), QColor(0x2e, 0x8b, 0x3d),
  QColor(0x8e, 0x44, 0xad), QColor(0xc0, 0x39, 0x2b), QColor(0x00, 0x87, 0x8a),
};

QColor seriesColour(int index)
{
  return kSeriesColours[index % (sizeof(kSeriesColours) / sizeof(kSeriesColours[0]))];
}

// A "nice" tick step (1, 2, 5 x 10^n) covering `range` in about `target`
// steps, so axis labels land on round numbers.
double niceStep(double range, int target)
{
  if (range <= 0.0 || target <= 0)
  {
    return 1.0;
  }
  const double rough = range / target;
  const double magnitude = std::pow(10.0, std::floor(std::log10(rough)));
  const double normalised = rough / magnitude;
  double step = 10.0;
  if (normalised < 1.5)
  {
    step = 1.0;
  }
  else if (normalised < 3.0)
  {
    step = 2.0;
  }
  else if (normalised < 7.0)
  {
    step = 5.0;
  }
  return step * magnitude;
}

QString formatTick(double value, double step)
{
  const int decimals = step >= 1.0 ? 0 : std::min(3, static_cast<int>(std::ceil(-std::log10(step))));
  return QString::number(value, 'f', decimals);
}
}  // namespace

QImage renderChart(const Chart& chart, const QSize& size)
{
  QImage image(size, QImage::Format_RGB32);
  image.fill(Qt::white);
  if (chart.series.isEmpty())
  {
    return image;
  }

  QPainter painter(&image);
  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.setRenderHint(QPainter::TextAntialiasing, true);

  QFont font = painter.font();
  font.setPixelSize(22);
  painter.setFont(font);
  const QFontMetricsF metrics(font);

  // --- data range ---------------------------------------------------
  double xMin = std::numeric_limits<double>::max();
  double xMax = std::numeric_limits<double>::lowest();
  double yMin = xMin;
  double yMax = xMax;
  for (const ChartSeries& series : chart.series)
  {
    for (double v : series.x)
    {
      xMin = std::min(xMin, v);
      xMax = std::max(xMax, v);
    }
    for (double v : series.y)
    {
      yMin = std::min(yMin, v);
      yMax = std::max(yMax, v);
    }
  }
  if (xMin > xMax || yMin > yMax)
  {
    return image;
  }

  // A threshold only belongs on the axis if it is anywhere near the data;
  // a 60 m/s2 limit would otherwise flatten a 5 m/s2 trace into a line.
  const double dataSpan = std::max(1e-9, yMax - yMin);
  QVector<double> visibleThresholds;
  for (double threshold : chart.thresholds)
  {
    if (threshold >= yMin - dataSpan && threshold <= yMax + dataSpan * 1.5)
    {
      visibleThresholds.append(threshold);
      yMin = std::min(yMin, threshold);
      yMax = std::max(yMax, threshold);
    }
  }

  if (yMax - yMin < 1e-9)
  {
    yMin -= 0.5;
    yMax += 0.5;
  }
  const double yPad = (yMax - yMin) * 0.08;
  yMin -= yPad;
  yMax += yPad;
  if (xMax - xMin < 1e-9)
  {
    xMax = xMin + 1.0;
  }

  // --- plot area ----------------------------------------------------
  const double titleHeight = chart.title.isEmpty() ? 8.0 : metrics.height() + 14.0;
  QRectF plot(96.0, titleHeight + 10.0, size.width() - 130.0, size.height() - titleHeight - 78.0);

  if (chart.equalAxes)
  {
    // Same metres-per-pixel on both axes, so a circuit looks like a
    // circuit instead of an ellipse.
    const double xScale = plot.width() / (xMax - xMin);
    const double yScale = plot.height() / (yMax - yMin);
    const double scale = std::min(xScale, yScale);
    const double xCentre = (xMin + xMax) / 2.0;
    const double yCentre = (yMin + yMax) / 2.0;
    const double halfX = plot.width() / (2.0 * scale);
    const double halfY = plot.height() / (2.0 * scale);
    xMin = xCentre - halfX;
    xMax = xCentre + halfX;
    yMin = yCentre - halfY;
    yMax = yCentre + halfY;
  }

  const auto toScreen = [&](double x, double y) {
    return QPointF(plot.left() + (x - xMin) / (xMax - xMin) * plot.width(),
                    plot.bottom() - (y - yMin) / (yMax - yMin) * plot.height());
  };

  if (!chart.title.isEmpty())
  {
    QFont titleFont = font;
    titleFont.setBold(true);
    painter.setFont(titleFont);
    painter.setPen(QColor(0x26, 0x32, 0x38));
    painter.drawText(QRectF(plot.left(), 4.0, plot.width(), titleHeight), Qt::AlignLeft | Qt::AlignVCenter,
                      chart.title);
    painter.setFont(font);
  }

  // --- grid and ticks -----------------------------------------------
  painter.setPen(QPen(QColor(0xcf, 0xd8, 0xdc), 1.0));
  painter.setBrush(Qt::NoBrush);
  painter.drawRect(plot);

  const double yStep = niceStep(yMax - yMin, 5);
  painter.setPen(QColor(0x54, 0x6e, 0x7a));
  for (double tick = std::ceil(yMin / yStep) * yStep; tick <= yMax; tick += yStep)
  {
    const QPointF point = toScreen(xMin, tick);
    painter.setPen(QPen(QColor(0xec, 0xef, 0xf1), 1.0));
    painter.drawLine(QPointF(plot.left(), point.y()), QPointF(plot.right(), point.y()));
    painter.setPen(QColor(0x54, 0x6e, 0x7a));
    painter.drawText(QRectF(0, point.y() - metrics.height() / 2.0, plot.left() - 10.0, metrics.height()),
                      Qt::AlignRight | Qt::AlignVCenter, formatTick(tick, yStep));
  }

  const double xStep = niceStep(xMax - xMin, 6);
  for (double tick = std::ceil(xMin / xStep) * xStep; tick <= xMax; tick += xStep)
  {
    const QPointF point = toScreen(tick, yMin);
    painter.setPen(QPen(QColor(0xec, 0xef, 0xf1), 1.0));
    painter.drawLine(QPointF(point.x(), plot.top()), QPointF(point.x(), plot.bottom()));
    painter.setPen(QColor(0x54, 0x6e, 0x7a));
    painter.drawText(QRectF(point.x() - 60.0, plot.bottom() + 6.0, 120.0, metrics.height()),
                      Qt::AlignHCenter | Qt::AlignTop, formatTick(tick, xStep));
  }

  painter.setPen(QColor(0x54, 0x6e, 0x7a));
  painter.drawText(QRectF(plot.left(), size.height() - metrics.height() - 6.0, plot.width(), metrics.height()),
                    Qt::AlignHCenter | Qt::AlignVCenter, chart.xLabel);
  if (!chart.yLabel.isEmpty())
  {
    painter.save();
    painter.translate(24.0, plot.center().y());
    painter.rotate(-90.0);
    painter.drawText(QRectF(-plot.height() / 2.0, -metrics.height() / 2.0, plot.height(), metrics.height()),
                      Qt::AlignCenter, chart.yLabel);
    painter.restore();
  }

  // --- thresholds ---------------------------------------------------
  for (double threshold : visibleThresholds)
  {
    const QPointF point = toScreen(xMin, threshold);
    painter.setPen(QPen(QColor(0xc0, 0x39, 0x2b, 170), 2.0, Qt::DashLine));
    painter.drawLine(QPointF(plot.left(), point.y()), QPointF(plot.right(), point.y()));
    painter.setPen(QColor(0xc0, 0x39, 0x2b));
    painter.drawText(QRectF(plot.right() - 200.0, point.y() - metrics.height(), 196.0, metrics.height()),
                      Qt::AlignRight | Qt::AlignVCenter, QString("limit %1").arg(threshold, 0, 'g', 3));
  }

  // --- series -------------------------------------------------------
  painter.setClipRect(plot.adjusted(1, 1, -1, -1));
  for (int i = 0; i < chart.series.size(); ++i)
  {
    const ChartSeries& series = chart.series[i];
    QPainterPath path;
    const size_t count = std::min(series.x.size(), series.y.size());
    for (size_t j = 0; j < count; ++j)
    {
      const QPointF point = toScreen(series.x[j], series.y[j]);
      if (j == 0)
      {
        path.moveTo(point);
      }
      else
      {
        path.lineTo(point);
      }
    }
    QPen pen(seriesColour(i), series.style == ChartStyle::Dashed ? 2.0 : 2.4);
    if (series.style == ChartStyle::Dashed)
    {
      pen.setStyle(Qt::DashLine);
    }
    painter.setPen(pen);
    painter.setBrush(Qt::NoBrush);
    painter.drawPath(path);
  }
  painter.setClipping(false);

  // --- legend -------------------------------------------------------
  if (chart.series.size() > 1 || !chart.series.first().name.isEmpty())
  {
    double width = 0.0;
    for (const ChartSeries& series : chart.series)
    {
      width += metrics.horizontalAdvance(series.name) + 62.0;
    }
    double x = std::max(plot.left(), plot.right() - width);
    const double y = 6.0;
    for (int i = 0; i < chart.series.size(); ++i)
    {
      QPen pen(seriesColour(i), 3.0);
      if (chart.series[i].style == ChartStyle::Dashed)
      {
        pen.setStyle(Qt::DashLine);
      }
      painter.setPen(pen);
      painter.drawLine(QPointF(x, y + metrics.height() / 2.0), QPointF(x + 40.0, y + metrics.height() / 2.0));
      painter.setPen(QColor(0x37, 0x47, 0x4f));
      const double textWidth = metrics.horizontalAdvance(chart.series[i].name) + 10.0;
      painter.drawText(QRectF(x + 46.0, y, textWidth, metrics.height()), Qt::AlignLeft | Qt::AlignVCenter,
                        chart.series[i].name);
      x += textWidth + 52.0;
    }
  }
  return image;
}
}  // namespace loganalysis
