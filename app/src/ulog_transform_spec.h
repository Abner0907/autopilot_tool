#pragma once

#include <QString>
#include <QStringList>

// The data filters PlotJuggler offers under "Apply filter to data...",
// ported from plotjuggler_app/transforms/*.cpp. Each maps a source curve
// to a new one; the parameter fields that matter depend on `type` (see
// applyULogTransform).
struct ULogTransformSpec
{
  enum Type
  {
    None,
    FirstDerivative,
    Integral,
    MovingAverage,
    MovingRMS,
    MovingVariance,
    ScaleOffset,
    Absolute,
    OutlierRemoval,
    PressureAltitude,  // barometric pressure (hPa) -> ISA altitude (m)
    FFT,                // amplitude spectrum (Welch's method) of the curve
  };

  Type type = None;

  // FirstDerivative / Integral: fixed timestep; 0 means "use the actual
  // dt between consecutive samples" (PlotJuggler's _dT == 0.0 case).
  double dt = 0.0;

  // MovingAverage / MovingRMS / MovingVariance: window length in samples.
  int samples = 10;
  // MovingAverage only: timestamp the output at the window's midpoint
  // rather than at its newest sample.
  bool timeOffset = false;

  // ScaleOffset: y' = scale*y + valueOffset, x' = x + timeShift.
  double scale = 1.0;
  double valueOffset = 0.0;
  double timeShift = 0.0;

  // OutlierRemoval: spike rejection threshold factor.
  double threshold = 3.0;

  static QString typeName(Type t);
  static QStringList allTypeNames();
};

