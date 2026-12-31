#pragma once

#include <QPolygonF>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <vector>

struct ULogCurveLod;

// One curve's sampled data in plot coordinates. For timeseries, x is
// seconds since the log started; XY curves use two fields in sample order.
// Held by shared_ptr and copied out of the
// parser once when a curve is added, rather than pointing into the
// ULogParser's storage - so loading a different file can't leave plots
// holding dangling pointers.
struct ULogCurveData
{
  std::vector<double> x;  // Non-decreasing for timeseries, unsorted for XY.
  std::vector<double> y;
  std::vector<double> xyTime;  // XY only: log seconds for each coordinate pair, in sample order.
  double xMin = 0.0;
  double xMax = 0.0;
  double yMin = 0.0;
  double yMax = 0.0;

  // Min/max pyramid over `y`, built on first use by ulogCurveLod(). It is
  // a pure cache of the samples above, hence mutable: the curve data
  // itself is shared as const between every plot that draws it.
  mutable std::shared_ptr<const ULogCurveLod> lod;
};

// A multi-resolution min/max pyramid: level L holds the smallest and
// largest value of every group of 2^(L+1) consecutive samples. Drawing or
// auto-scaling a view then costs one pass over the buckets at a level
// matched to the zoom, instead of one pass over every visible sample -
// which is what made panning a full-length log with several curves crawl.
//
// Buckets are index-aligned (bucket b covers samples [b << shift,
// (b+1) << shift)), so a bucket's time span is found from the x array
// itself and non-uniform sampling needs no special handling.
struct ULogCurveLod
{
  struct Level
  {
    // NaN in `minY` marks a bucket whose samples were all non-finite.
    std::vector<float> minY;
    std::vector<float> maxY;
    size_t shift = 0;  // bucket size = 1 << shift
  };
  std::vector<Level> levels;  // levels[i].shift == i + 1
};

// Returns the pyramid for `d`, building (and caching in `d.lod`) it on
// first call. Never null; `levels` is empty for very short curves, which
// are cheap to scan raw anyway.
std::shared_ptr<const ULogCurveLod> ulogCurveLod(const ULogCurveData& d);

// Index of the finest level whose buckets are no larger than
// `samplesPerColumn`, or -1 when even the coarsest is too fine to help.
int ulogLodLevelFor(const ULogCurveLod& lod, size_t samplesPerColumn);

// Value range of `d` over the time window [xMin, xMax], via the pyramid.
// `any` comes back false when the window holds no finite sample.
void ulogCurveYRange(const ULogCurveData& d, double xMin, double xMax, double& outMin, double& outMax,
                     bool& any);

// Sample index range covering [xMin, xMax], widened by one sample on each
// side so a curve is drawn entering and leaving the canvas.
void ulogCurveIndexRange(const ULogCurveData& d, double xMin, double xMax, size_t& lo, size_t& hi);

// Builds the polyline for one curve over the visible window.
//
// Sparse curves (at most ~2 samples per pixel column) are drawn sample for
// sample. Denser ones are reduced to the min and max within each pixel
// column - visually identical, but bounded by the plot's width rather than
// by the sample count, and read off the pyramid so the cost is bounded by
// the width too. Because both extremes are kept, brief spikes survive.
//
// Non-finite samples are dropped rather than plotted. A signal can be NaN
// wherever the value was not available - PX4 writes NaN into
// vehicle_gps_position.heading when the receiver has no heading - and a
// QPolygonF containing NaN makes QPainter discard the whole polyline, so
// leaving them in loses the entire curve.
//
// Returns true when decimation actually applied, which callers use to skip
// antialiasing and use a cheap cosmetic pen for what would just be a dense
// zigzag.
template <typename XToPix, typename YToPix>
bool ulogDecimateCurve(const ULogCurveData& d, double xMin, double xMax, int pixels, bool steps,
                       XToPix xToPix, YToPix yToPix, QPolygonF& poly)
{
  poly.clear();
  if (d.x.empty() || !(xMax > xMin))
  {
    return false;
  }

  size_t lo = 0;
  size_t hi = 0;
  ulogCurveIndexRange(d, xMin, xMax, lo, hi);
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
      const double v = d.y[i];
      if (!std::isfinite(v))
      {
        continue;
      }
      const QPointF pt(xToPix(d.x[i]), yToPix(v));
      if (steps && !poly.isEmpty())
      {
        poly.append(QPointF(pt.x(), poly.last().y()));
      }
      poly.append(pt);
    }
    return false;
  }

  const std::shared_ptr<const ULogCurveLod> lodPtr = ulogCurveLod(d);
  const int level = ulogLodLevelFor(*lodPtr, visible / static_cast<size_t>(columns));

  poly.reserve(columns * 2 + 2);
  const double span = xMax - xMin;

  auto flush = [&](double colX, double mn, double mx) {
    const double xPix = xToPix(colX);
    poly.append(QPointF(xPix, yToPix(mn)));
    if (mx != mn)
    {
      poly.append(QPointF(xPix, yToPix(mx)));
    }
  };
  auto columnOf = [&](double x) {
    int col = static_cast<int>((x - xMin) / span * columns);
    return std::min(std::max(col, 0), columns - 1);
  };

  int curCol = std::numeric_limits<int>::min();
  double colX = 0.0;
  double mn = 0.0;
  double mx = 0.0;

  if (level < 0)
  {
    // Denser than one sample per pixel, but too short for the pyramid to
    // have a usable level - scan the samples directly.
    for (size_t i = lo; i < hi; ++i)
    {
      const double v = d.y[i];
      if (!std::isfinite(v))
      {
        continue;
      }
      const int col = columnOf(d.x[i]);
      if (col != curCol)
      {
        if (curCol != std::numeric_limits<int>::min())
        {
          flush(colX, mn, mx);
        }
        curCol = col;
        colX = d.x[i];
        mn = mx = v;
      }
      else
      {
        mn = std::min(mn, v);
        mx = std::max(mx, v);
      }
    }
  }
  else
  {
    const ULogCurveLod::Level& lvl = lodPtr->levels[static_cast<size_t>(level)];
    const size_t bucketSize = size_t(1) << lvl.shift;
    const size_t firstBucket = lo >> lvl.shift;
    const size_t lastBucket = std::min((hi - 1) >> lvl.shift, lvl.minY.size() - 1);

    for (size_t b = firstBucket; b <= lastBucket; ++b)
    {
      const float bmn = lvl.minY[b];
      if (std::isnan(bmn))
      {
        continue;  // every sample in this bucket was non-finite
      }
      const double bx = d.x[b * bucketSize];
      const int col = columnOf(bx);
      if (col != curCol)
      {
        if (curCol != std::numeric_limits<int>::min())
        {
          flush(colX, mn, mx);
        }
        curCol = col;
        colX = bx;
        mn = bmn;
        mx = lvl.maxY[b];
      }
      else
      {
        mn = std::min<double>(mn, bmn);
        mx = std::max<double>(mx, lvl.maxY[b]);
      }
    }
  }

  if (curCol != std::numeric_limits<int>::min())
  {
    flush(colX, mn, mx);
  }
  return true;
}
