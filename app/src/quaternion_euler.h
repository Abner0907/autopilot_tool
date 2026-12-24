#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace attitude
{
struct EulerDegrees
{
  double roll, pitch, yaw;
};

// ULog / PlotJuggler convention: intrinsic ZYX, signed angles in degrees.
// Callers map their storage order to scalar-first before conversion.
inline EulerDegrees quaternionToEulerDegrees(double w, double x, double y, double z)
{
  const double norm2 = w * w + x * x + y * y + z * z;
  if (std::abs(norm2 - 1.0) > std::numeric_limits<double>::epsilon() && norm2 > 0.0)
  {
    const double mult = 1.0 / std::sqrt(norm2);
    w *= mult;
    x *= mult;
    y *= mult;
    z *= mult;
  }

  constexpr double kRadToDeg = 57.29577951308232;
  return {
    kRadToDeg * std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
    kRadToDeg * std::asin(std::clamp(2 * (w * y - z * x), -1.0, 1.0)),
    kRadToDeg * std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
  };
}
} // namespace attitude
