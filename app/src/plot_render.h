#pragma once

#include <QPolygonF>
#include <QString>
#include <QVector>
#include <algorithm>
#include <cmath>
#include <limits>

// Rendering helpers shared by the live MAVLink Inspector plot
// (plot_widget.h) and the ULog viewer's plot (ulog_plot_widget.h), so both
// draw curves the same way PlotJuggler does and there is only one copy of
// the logic.

// Formats one sample value for a legend row or a cursor readout.
//
// The obvious QString::number(v, 'g', 6) quietly throws away digits that
// matter: sensor_gps latitude/longitude are logged to 1e-7 degrees, and
// six significant digits round 22.5432107 to 22.5432 - a ~12 m error in
// what the readout claims the sample was. So: the shortest form that
// reads back as the same number, up to 12 significant digits.
//
// Values that came from a float32 field (most ULog fields are) only have
// to round-trip as a float, which keeps their binary representation error
// out of the label - "0.1", not "0.100000001".
inline QString plotFormatValue(double v)
{
  if (!std::isfinite(v))
  {
    return QString::number(v);
  }
  const bool fromFloat = static_cast<double>(static_cast<float>(v)) == v;
  for (int precision = 6; precision < 12; ++precision)
  {
    const QString s = QString::number(v, 'g', precision);
    if (fromFloat ? (s.toFloat() == static_cast<float>(v)) : (s.toDouble() == v))
    {
      return s;
    }
  }
  return QString::number(v, 'g', 12);
}

// Formats an axis tick, given the spacing between ticks. Six significant
// digits label neighbouring latitude ticks identically once zoomed in
// (22.5432, 22.5432, 22.5432 ...); the digits actually needed are the ones
// the step distinguishes, so derive the precision from the step instead of
// fixing it.
inline QString plotFormatTick(double v, double step)
{
  if (!std::isfinite(v) || !(step > 0.0) || !std::isfinite(step))
  {
    return QString::number(v, 'g', 6);
  }
  const int stepExp = static_cast<int>(std::floor(std::log10(step)));
  // Ticks far from zero relative to the step (a latitude axis) need the
  // extra significant digits; small ones stay short.
  const int valueExp = (v == 0.0) ? 0 : static_cast<int>(std::floor(std::log10(std::abs(v))));
  const int precision = std::min(15, std::max(1, valueExp - stepExp + 2));
  QString s = QString::number(v, 'g', precision);
  // 'g' trims to the shortest form, which can leave a rounded tick looking
  // exact; that is fine, but strip a lone trailing "." if one survives.
  if (s.endsWith('.'))
  {
    s.chop(1);
  }
  return s;
}

// "Nice" axis tick positions (1/2/5 x 10^n) covering [lo, hi].
inline void plotNiceTicks(double lo, double hi, int maxTicks, QVector<double>& ticks)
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

// Min/max decimation: within each horizontal pixel column only the lowest
// and highest sample are emitted, so the drawn point count is bounded by
// the plot's width rather than by how many samples exist. This is the
// equivalent of Qwt's FilterPointsAggressive, which is what keeps
// PlotJuggler responsive on logs with hundreds of thousands of samples.
// Because both extremes are kept, brief spikes survive - unlike naive
// subsampling, which would alias them away.
//
// `getX`/`getY` index the source samples (which must be sorted by x),
// `xToPix`/`yToPix` map data coordinates to widget pixels. When `steps` is
// set the polyline is built as a staircase (hold the previous value until
// the next sample's time).
//
// Returns true when decimation actually applied, i.e. the data was denser
// than one sample per pixel - callers use that to skip antialiasing and
// use a cheap cosmetic pen for what would just be a dense zigzag.
template <typename GetX, typename GetY, typename XToPix, typename YToPix>
// Non-finite samples are dropped rather than plotted. A signal can be NaN
// wherever the value was not available - PX4 writes NaN into
// vehicle_gps_position.heading when the receiver has no heading - and a
// QPolygonF containing NaN makes QPainter discard the whole polyline, so
// leaving them in loses the entire curve. Dropping them draws the line
// through the samples that do exist, which is how a curve with occasional
// missing values is normally read.
bool plotDecimateMinMax(size_t count, GetX getX, GetY getY, double xMin, double xMax, XToPix xToPix,
                        YToPix yToPix, int pixels, bool steps, QPolygonF& poly)
{
  poly.clear();
  if (count == 0)
  {
    return false;
  }

  // Restrict to the visible span, plus one sample on each side so the
  // curve is drawn entering and leaving the canvas.
  size_t lo = 0;
  size_t hi = count;
  {
    size_t first = 0;
    size_t last = count;
    while (first < last)
    {
      const size_t mid = first + (last - first) / 2;
      if (getX(mid) < xMin)
      {
        first = mid + 1;
      }
      else
      {
        last = mid;
      }
    }
    lo = first;

    first = lo;
    last = count;
    while (first < last)
    {
      const size_t mid = first + (last - first) / 2;
      if (getX(mid) <= xMax)
      {
        first = mid + 1;
      }
      else
      {
        last = mid;
      }
    }
    hi = first;
  }
  if (lo > 0)
  {
    --lo;
  }
  if (hi < count)
  {
    ++hi;
  }
  if (hi <= lo)
  {
    return false;
  }

  const size_t visible = hi - lo;
  const int columns = std::max(1, pixels);

  // Sparse enough to draw every sample.
  if (visible <= static_cast<size_t>(columns) * 2)
  {
    poly.reserve(static_cast<int>(visible) * (steps ? 2 : 1));
    for (size_t i = lo; i < hi; ++i)
    {
      const double v = getY(i);
      if (!std::isfinite(v))
      {
        continue;
      }
      const QPointF pt(xToPix(getX(i)), yToPix(v));
      if (steps && !poly.isEmpty())
      {
        poly.append(QPointF(pt.x(), poly.last().y()));
      }
      poly.append(pt);
    }
    return false;
  }

  poly.reserve(columns * 2 + 2);
  const double span = xMax - xMin;
  size_t i = lo;
  for (int px = 0; px < columns && i < hi; ++px)
  {
    const double columnEnd = xMin + (px + 1) * span / columns;

    double minY = std::numeric_limits<double>::max();
    double maxY = std::numeric_limits<double>::lowest();
    bool any = false;
    const size_t firstInColumn = i;

    while (i < hi && getX(i) <= columnEnd)
    {
      const double v = getY(i);
      if (std::isfinite(v))
      {
        minY = std::min(minY, v);
        maxY = std::max(maxY, v);
        any = true;
      }
      ++i;
    }
    if (!any)
    {
      continue;
    }

    const double xPix = xToPix(getX(firstInColumn));
    poly.append(QPointF(xPix, yToPix(minY)));
    if (maxY != minY)
    {
      poly.append(QPointF(xPix, yToPix(maxY)));
    }
  }
  return true;
}
