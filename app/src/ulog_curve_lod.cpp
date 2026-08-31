#include "ulog_curve_data.h"

namespace
{
// Below this a raw scan is cheaper than the bookkeeping around the
// pyramid, and the pyramid's coarse levels would not exist anyway.
constexpr size_t kMinSamplesForLod = 512;
// How many buckets an auto-scale pass is allowed to walk. A few thousand
// float comparisons per curve is negligible next to a repaint, and keeps
// the range accurate at the edges of the window.
constexpr size_t kYRangeBudget = 2048;

// Accumulator and bucket types differ: the pyramid stores floats, but a
// range is accumulated in double. A latitude is ~2e-6 degrees (20 cm) away
// from its float, which is the whole span of a zoomed-in view - so
// accumulating in float collapses the Y range there.
template <typename T, typename U>
inline void merge(T& mn, T& mx, bool& any, U bmn, U bmx)
{
  if (std::isnan(bmn))
  {
    return;
  }
  if (!any)
  {
    mn = bmn;
    mx = bmx;
    any = true;
  }
  else
  {
    mn = std::min(mn, static_cast<T>(bmn));
    mx = std::max(mx, static_cast<T>(bmx));
  }
}
}  // namespace

std::shared_ptr<const ULogCurveLod> ulogCurveLod(const ULogCurveData& d)
{
  if (d.lod)
  {
    return d.lod;
  }

  auto lod = std::make_shared<ULogCurveLod>();
  const size_t n = d.y.size();
  if (n >= kMinSamplesForLod)
  {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (size_t shift = 1;; ++shift)
    {
      const size_t bucket = size_t(1) << shift;
      const size_t count = (n + bucket - 1) / bucket;
      ULogCurveLod::Level lvl;
      lvl.shift = shift;
      lvl.minY.assign(count, nan);
      lvl.maxY.assign(count, nan);

      if (shift == 1)
      {
        for (size_t i = 0; i < n; ++i)
        {
          const double v = d.y[i];
          if (!std::isfinite(v))
          {
            continue;
          }
          const size_t b = i >> 1;
          const float f = static_cast<float>(v);
          if (std::isnan(lvl.minY[b]))
          {
            lvl.minY[b] = f;
            lvl.maxY[b] = f;
          }
          else
          {
            lvl.minY[b] = std::min(lvl.minY[b], f);
            lvl.maxY[b] = std::max(lvl.maxY[b], f);
          }
        }
      }
      else
      {
        // Each bucket is the pair of buckets below it, so building the
        // whole pyramid costs one pass over the samples plus one over
        // half as many buckets, and so on - O(n) in total.
        const ULogCurveLod::Level& prev = lod->levels.back();
        for (size_t b = 0; b < count; ++b)
        {
          float mn = nan;
          float mx = nan;
          bool any = false;
          for (size_t k = b * 2; k < std::min(b * 2 + 2, prev.minY.size()); ++k)
          {
            merge(mn, mx, any, prev.minY[k], prev.maxY[k]);
          }
          lvl.minY[b] = any ? mn : nan;
          lvl.maxY[b] = any ? mx : nan;
        }
      }

      lod->levels.push_back(std::move(lvl));
      if (count < 4)
      {
        break;
      }
    }
  }

  d.lod = lod;
  return d.lod;
}

int ulogLodLevelFor(const ULogCurveLod& lod, size_t samplesPerColumn)
{
  int chosen = -1;
  for (size_t i = 0; i < lod.levels.size(); ++i)
  {
    if ((size_t(1) << lod.levels[i].shift) <= samplesPerColumn)
    {
      chosen = static_cast<int>(i);
    }
    else
    {
      break;
    }
  }
  return chosen;
}

void ulogCurveIndexRange(const ULogCurveData& d, double xMin, double xMax, size_t& lo, size_t& hi)
{
  const size_t count = d.x.size();
  lo = static_cast<size_t>(std::lower_bound(d.x.begin(), d.x.end(), xMin) - d.x.begin());
  hi = static_cast<size_t>(std::upper_bound(d.x.begin() + static_cast<std::ptrdiff_t>(lo), d.x.end(), xMax) -
                           d.x.begin());
  if (lo > 0)
  {
    --lo;  // include the sample entering the view from the left
  }
  if (hi < count)
  {
    ++hi;
  }
}

void ulogCurveYRange(const ULogCurveData& d, double xMin, double xMax, double& outMin, double& outMax,
                     bool& any)
{
  any = false;
  if (d.y.empty())
  {
    return;
  }

  size_t lo = 0;
  size_t hi = 0;
  ulogCurveIndexRange(d, xMin, xMax, lo, hi);
  if (hi <= lo)
  {
    return;
  }

  double mn = 0.0;
  double mx = 0.0;
  bool found = false;

  auto scanRaw = [&](size_t from, size_t to) {
    for (size_t i = from; i < to; ++i)
    {
      const double v = d.y[i];
      if (std::isfinite(v))
      {
        merge(mn, mx, found, v, v);
      }
    }
  };

  const size_t visible = hi - lo;
  const std::shared_ptr<const ULogCurveLod> lodPtr = ulogCurveLod(d);
  const int level = (visible > kYRangeBudget) ? ulogLodLevelFor(*lodPtr, visible / kYRangeBudget) : -1;

  if (level < 0)
  {
    scanRaw(lo, hi);
  }
  else
  {
    const ULogCurveLod::Level& lvl = lodPtr->levels[static_cast<size_t>(level)];
    const size_t bucketSize = size_t(1) << lvl.shift;
    // Whole buckets from the pyramid; the partial buckets at either end
    // are scanned raw, so the range is exact rather than spilling in
    // values from just outside the window.
    const size_t firstWhole = (lo + bucketSize - 1) / bucketSize;
    const size_t lastWhole = hi / bucketSize;  // exclusive
    if (firstWhole >= lastWhole)
    {
      scanRaw(lo, hi);
    }
    else
    {
      scanRaw(lo, firstWhole * bucketSize);
      for (size_t b = firstWhole; b < std::min(lastWhole, lvl.minY.size()); ++b)
      {
        merge(mn, mx, found, lvl.minY[b], lvl.maxY[b]);
      }
      scanRaw(lastWhole * bucketSize, hi);
    }
  }

  if (!found)
  {
    return;
  }
  any = true;
  // Values that came from the pyramid are floats, so widen by one ulp on
  // each side rather than reporting a range that clips the sample it came
  // from.
  outMin = std::nextafter(mn, -std::numeric_limits<double>::infinity());
  outMax = std::nextafter(mx, std::numeric_limits<double>::infinity());
}
