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

// Formats an axis tick, given the spacing between ticks.
//
// Always plain decimal, never scientific: 'g' formatting turns the 3000 s
// mark of a long flight into "3e+03" and a 1.5 MHz-ish value into
// "1.5e+06", which is unreadable as an axis - the reader has to decode an
// exponent to know where they are on the plot. A tick is a position on a
// ruler, so it is written the way a ruler is numbered.
//
// The number of decimals comes from the step rather than being fixed: six
// significant digits label neighbouring latitude ticks identically once
// zoomed in (22.5432, 22.5432, 22.5432 ...), while a step of 500 needs
// none at all. Steps out of plotNiceTicks() are always 1, 2 or 5 x 10^n,
// so the decimals the step itself needs are exactly the ones that tell
// one tick from the next.
inline QString plotFormatTick(double v, double step)
{
  if (!std::isfinite(v))
  {
    return QString::number(v);  // inf/nan have no decimal form
  }
  if (!(step > 0.0) || !std::isfinite(step))
  {
    // No usable step: show enough to be going on with and drop the
    // trailing zeros that padding to a fixed width would leave.
    QString s = QString::number(v, 'f', 6);
    if (s.contains('.'))
    {
      while (s.endsWith('0'))
      {
        s.chop(1);
      }
      if (s.endsWith('.'))
      {
        s.chop(1);
      }
    }
    return s;
  }

  // The epsilon keeps a step that lands just under a power of ten
  // (0.0999999... for 0.1, as the arithmetic in plotNiceTicks can leave
  // it) from being charged an extra decimal it does not need.
  const int stepExp = static_cast<int>(std::floor(std::log10(step) + 1e-9));
  const int decimals = std::min(12, std::max(0, -stepExp));
  QString s = QString::number(v, 'f', decimals);
  // -0.0 is the same tick as 0.0 and reads as an error.
  if (s.startsWith('-') && s.mid(1).toDouble() == 0.0)
  {
    s = s.mid(1);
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

  // Counted rather than accumulated (`v += step`), because a step can be
  // too small to move a double at this magnitude: a constant curve whose
  // value is large - a device id, a raw timestamp - has a range narrower
  // than the spacing between the doubles it is made of, and `v += step`
  // then leaves `v` where it was and the loop never ends. That was a hang
  // that grew the tick list until the process ran out of memory.
  //
  // The cap is the same guard from the other side: a range and a step that
  // disagree (a denormal step, a range spanning many decades) cannot ask
  // for an unbounded number of ticks.
  constexpr int kMaxTicks = 1000;
  const double span = hi + step * 1e-6 - first;
  // Clamped as a double before the cast: span/step can be infinite (a
  // denormal step under a wide span), and converting that to int is
  // undefined rather than merely large.
  const double steps = (span >= 0.0) ? std::floor(span / step) : -1.0;
  const int count = (steps >= 0.0) ? static_cast<int>(std::min(steps, double(kMaxTicks - 1))) + 1 : 0;
  for (int i = 0; i < count; ++i)
  {
    const double v = first + i * step;
    // A step below the magnitude's resolution repeats the same value;
    // one tick is the honest answer for a range that narrow.
    if (!ticks.isEmpty() && v == ticks.back())
    {
      break;
    }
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
