#include "log_analyzers.h"

#include <QSet>
#include <QRegularExpression>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "flight_modes.h"
#include "math_constants.h"

namespace loganalysis
{
namespace
{
constexpr double kRadToDeg = 180.0 / PI;

void addMetric(Section& section, const QString& name, double value, int decimals, const QString& unit = QString(),
                const QString& note = QString())
{
  Metric metric;
  metric.name = name;
  metric.value = QString::number(value, 'f', decimals);
  metric.unit = unit;
  metric.note = note;
  section.metrics.append(metric);
}

void addText(Section& section, const QString& name, const QString& value, const QString& note = QString())
{
  Metric metric;
  metric.name = name;
  metric.value = value;
  metric.note = note;
  section.metrics.append(metric);
}

void addTextBlock(Section& section, const QString& title, const QString& text, const QString& note)
{
  QString body = text;
  static const QRegularExpression terminalSequence(R"(\x1B\[[0-?]*[ -/]*[@-~])");
  body.remove(terminalSequence);
  body.replace("\r\n", "\n");
  body.replace('\r', '\n');
  while (body.endsWith('\n'))
  {
    body.chop(1);
  }
  if (body.isEmpty())
  {
    return;
  }

  TextBlock block;
  block.title = title;
  block.text = body;
  block.note = note;
  section.texts.append(block);
}

void addFinding(Section& section, Severity severity, const QString& title, const QString& detail,
                const QString& evidence, const QStringList& related, const QString& recommendation)
{
  Finding finding;
  finding.severity = severity;
  finding.title = title;
  finding.detail = detail;
  finding.evidence = evidence;
  finding.related = related;
  finding.recommendation = recommendation;
  section.findings.append(finding);
}

void addMatrix(Section& section, const QString& information, const QString& rawData, const QString& derived,
                const QString& detection, const QString& related, const QString& conclusion, Severity outcome)
{
  MatrixRow row;
  row.information = information;
  row.rawData = rawData;
  row.derivedMetric = derived;
  row.detection = detection;
  row.related = related;
  row.conclusion = conclusion;
  row.outcome = outcome;
  section.matrix.append(row);
}

void addTimeline(Section& section, double timeSec, bool isEvent, const QString& label, const QString& detail,
                  Severity severity = Severity::Info)
{
  TimelineEntry entry;
  entry.timeSec = timeSec;
  entry.isEvent = isEvent;
  entry.label = label;
  entry.detail = detail;
  entry.severity = severity;
  section.timeline.append(entry);
}

void noteSource(Section& section, const Signal& signal)
{
  if (signal.valid() && !section.sources.contains(signal.source))
  {
    section.sources.append(signal.source);
  }
}

// "checked and inside the limit" vs "over the warn limit" vs "over the
// critical limit" - the shape almost every threshold check below wants.
Severity gradeAbove(double value, double warn, double critical)
{
  if (value >= critical)
  {
    return Severity::Critical;
  }
  return value >= warn ? Severity::Warning : Severity::Ok;
}

Severity gradeBelow(double value, double warn, double critical)
{
  if (value <= critical)
  {
    return Severity::Critical;
  }
  return value <= warn ? Severity::Warning : Severity::Ok;
}

// Root-mean-square of (actual - setpoint), sampled on the actual signal's
// timestamps with the setpoint held between its own samples.
bool trackingError(const Signal& actual, const Signal& setpoint, const Context& ctx, bool wrapAngle,
                    double* rmse, double* peak)
{
  if (!actual.valid() || !setpoint.valid())
  {
    return false;
  }

  size_t j = 0;
  double sumSquares = 0.0;
  size_t count = 0;
  double worst = 0.0;
  for (size_t i = 0; i < actual.v.size(); ++i)
  {
    const double time = actual.t[i];
    if (!ctx.includeTime(time))
    {
      continue;
    }
    while (j + 1 < setpoint.t.size() && setpoint.t[j + 1] <= time)
    {
      ++j;
    }
    if (time < setpoint.t[j] || !std::isfinite(actual.v[i]) || !std::isfinite(setpoint.v[j]) ||
        ctx.flightIndex(time) != ctx.flightIndex(setpoint.t[j])) continue;
    double error = actual.v[i] - setpoint.v[j];
    if (wrapAngle)
    {
      error = std::fmod(error + 540.0, 360.0) - 180.0;
    }
    sumSquares += error * error;
    worst = std::max(worst, std::abs(error));
    ++count;
  }
  if (count == 0)
  {
    return false;
  }
  *rmse = std::sqrt(sumSquares / static_cast<double>(count));
  *peak = worst;
  return true;
}

// Every output channel that actually moves. Which channels carry motors
// depends on the airframe and the servo mapping - this log flies a quad
// off RCOU channels 9-12 - so the outputs are found by behaviour rather
// than assumed to start at channel 1.
QVector<Signal> motorOutputs(const Context& ctx)
{
  QVector<Signal> outputs;
  for (int channel = 1; channel <= 16; ++channel)
  {
    Signal out = ctx.signal({ { "RCOU", qPrintable(QString("/C%1").arg(channel)), 1.0 } });
    if (!out.valid())
    {
      out = ctx.signal(
          { { "actuator_outputs", qPrintable(QString("/output.%1").arg(channel - 1, 2, 10, QChar('0'))), 1.0 } });
    }
    if (!out.valid())
    {
      continue;
    }
    const Stats stats = statsOf(out.v);
    // A channel pinned at one value is unused (or a fixed-position servo).
    if (!stats.valid() || stats.max - stats.min < 20.0)
    {
      continue;
    }
    outputs.append(out);
  }
  return outputs;
}

// A signal thinned down to something a chart can draw. Decimating by
// stride would drop exactly the spikes a reader is looking for, so each
// bucket contributes its minimum and its maximum, in time order: the
// envelope survives even at 1/100th of the samples.
ChartSeries seriesFrom(const QString& name, const Signal& signal, ChartStyle style = ChartStyle::Solid,
                        size_t maxPoints = 700)
{
  ChartSeries series;
  series.name = name;
  series.style = style;
  const size_t count = std::min(signal.t.size(), signal.v.size());
  if (count == 0)
  {
    return series;
  }

  if (count <= maxPoints)
  {
    series.x.assign(signal.t.begin(), signal.t.begin() + static_cast<std::ptrdiff_t>(count));
    series.y.assign(signal.v.begin(), signal.v.begin() + static_cast<std::ptrdiff_t>(count));
    return series;
  }

  const size_t buckets = maxPoints / 2;
  const double width = static_cast<double>(count) / static_cast<double>(buckets);
  series.x.reserve(maxPoints);
  series.y.reserve(maxPoints);
  for (size_t bucket = 0; bucket < buckets; ++bucket)
  {
    const size_t from = static_cast<size_t>(bucket * width);
    const size_t to = std::min(count, static_cast<size_t>((bucket + 1) * width));
    if (from >= to)
    {
      continue;
    }
    size_t lowest = from;
    size_t highest = from;
    for (size_t i = from; i < to; ++i)
    {
      if (signal.v[i] < signal.v[lowest]) lowest = i;
      if (signal.v[i] > signal.v[highest]) highest = i;
    }
    const size_t first = std::min(lowest, highest);
    const size_t second = std::max(lowest, highest);
    series.x.push_back(signal.t[first]);
    series.y.push_back(signal.v[first]);
    if (second != first)
    {
      series.x.push_back(signal.t[second]);
      series.y.push_back(signal.v[second]);
    }
  }
  return series;
}

void addChart(Section& section, const QString& title, const QString& yLabel, QVector<ChartSeries> series,
              QVector<double> thresholds = {}, const QString& xLabel = "time (s)")
{
  // A chart of nothing is worse than no chart.
  series.erase(std::remove_if(series.begin(), series.end(),
                              [](const ChartSeries& s) { return s.x.empty(); }),
                series.end());
  if (series.isEmpty())
  {
    return;
  }
  Chart chart;
  chart.title = title;
  chart.xLabel = xLabel;
  chart.yLabel = yLabel;
  chart.series = series;
  chart.thresholds = thresholds;
  section.charts.append(chart);
}

// ---------------------------------------------------------------------
// Vibration spectrum
//
// The vibration levels the firmware logs say how much the airframe is
// shaking; they cannot say at what frequency, which is what identifies
// the source. A propeller tone sits at the rotation rate, its blade
// harmonics above that, and a frame resonance stays put while the motors
// change speed. So the raw IMU stream gets a spectrum of its own.
// ---------------------------------------------------------------------

// In-place radix-2 FFT. Size must be a power of two.
void fftRadix2(std::vector<double>& real, std::vector<double>& imag)
{
  const size_t n = real.size();
  for (size_t i = 1, j = 0; i < n; ++i)
  {
    size_t bit = n >> 1;
    for (; j & bit; bit >>= 1)
    {
      j ^= bit;
    }
    j ^= bit;
    if (i < j)
    {
      std::swap(real[i], real[j]);
      std::swap(imag[i], imag[j]);
    }
  }
  for (size_t len = 2; len <= n; len <<= 1)
  {
    const double angle = -2.0 * PI / static_cast<double>(len);
    const double wReal = std::cos(angle);
    const double wImag = std::sin(angle);
    for (size_t i = 0; i < n; i += len)
    {
      double curReal = 1.0;
      double curImag = 0.0;
      for (size_t k = 0; k < len / 2; ++k)
      {
        const double uReal = real[i + k];
        const double uImag = imag[i + k];
        const double vReal = real[i + k + len / 2] * curReal - imag[i + k + len / 2] * curImag;
        const double vImag = real[i + k + len / 2] * curImag + imag[i + k + len / 2] * curReal;
        real[i + k] = uReal + vReal;
        imag[i + k] = uImag + vImag;
        real[i + k + len / 2] = uReal - vReal;
        imag[i + k + len / 2] = uImag - vImag;
        const double nextReal = curReal * wReal - curImag * wImag;
        curImag = curReal * wImag + curImag * wReal;
        curReal = nextReal;
      }
    }
  }
}

struct Spectrum
{
  std::vector<double> frequency;  // Hz
  std::vector<double> amplitude;  // peak amplitude per bin, input units
  double sampleRate = 0.0;
  double peakFrequency = 0.0;
  double peakAmplitude = 0.0;
  double noiseFloor = 0.0;  // median bin, for "is that peak real"

  bool valid() const { return !frequency.empty(); }
};

// Welch's method: half-overlapping Hann-windowed segments, averaged in
// power. Averaging is what separates a real tone from the noise floor - a
// single FFT of a whole flight is mostly leakage and drift.
Spectrum computeSpectrum(const Signal& signal, double from, double to)
{
  Spectrum spectrum;
  std::vector<double> time;
  std::vector<double> value;
  for (size_t i = 0; i < signal.v.size(); ++i)
  {
    if (to > from && (signal.t[i] < from || signal.t[i] > to))
    {
      continue;
    }
    if (!std::isfinite(signal.v[i]))
    {
      continue;
    }
    time.push_back(signal.t[i]);
    value.push_back(signal.v[i]);
  }
  constexpr size_t kSegment = 1024;
  if (time.size() < kSegment * 2)
  {
    return spectrum;
  }

  std::vector<double> intervals;
  intervals.reserve(time.size() - 1);
  for (size_t i = 1; i < time.size(); ++i)
  {
    intervals.push_back(time[i] - time[i - 1]);
  }
  const double dt = percentile(intervals, 0.5);
  if (dt <= 0.0)
  {
    return spectrum;
  }
  spectrum.sampleRate = 1.0 / dt;

  // Resample onto an even grid. The IMU stream is nominally even already,
  // but a dropped packet would otherwise shift every later sample and
  // smear the spectrum.
  const double span = time.back() - time.front();
  const size_t uniformCount = static_cast<size_t>(span / dt) + 1;
  if (uniformCount < kSegment * 2)
  {
    return spectrum;
  }
  std::vector<double> uniform(uniformCount);
  {
    size_t j = 0;
    for (size_t i = 0; i < uniformCount; ++i)
    {
      const double t = time.front() + static_cast<double>(i) * dt;
      while (j + 2 < time.size() && time[j + 1] < t)
      {
        ++j;
      }
      const double t0 = time[j];
      const double t1 = time[j + 1];
      const double f = (t1 > t0) ? (t - t0) / (t1 - t0) : 0.0;
      uniform[i] = value[j] + (value[j + 1] - value[j]) * std::min(std::max(f, 0.0), 1.0);
    }
  }

  std::vector<double> window(kSegment);
  double windowSum = 0.0;
  for (size_t i = 0; i < kSegment; ++i)
  {
    window[i] = 0.5 * (1.0 - std::cos(2.0 * PI * static_cast<double>(i) / static_cast<double>(kSegment - 1)));
    windowSum += window[i];
  }

  // Spread a bounded number of segments across the whole record, so a
  // long flight costs the same as a short one and still gets sampled end
  // to end.
  constexpr size_t kMaxSegments = 64;
  const size_t available = (uniformCount - kSegment) / (kSegment / 2) + 1;
  const size_t segments = std::min(available, kMaxSegments);
  const size_t stride = available > segments ? (uniformCount - kSegment) / (segments - 1) : kSegment / 2;

  const size_t bins = kSegment / 2;
  std::vector<double> power(bins, 0.0);
  for (size_t s = 0; s < segments; ++s)
  {
    const size_t offset = std::min(s * stride, uniformCount - kSegment);
    double mean = 0.0;
    for (size_t i = 0; i < kSegment; ++i)
    {
      mean += uniform[offset + i];
    }
    mean /= static_cast<double>(kSegment);

    std::vector<double> real(kSegment);
    std::vector<double> imag(kSegment, 0.0);
    for (size_t i = 0; i < kSegment; ++i)
    {
      real[i] = (uniform[offset + i] - mean) * window[i];
    }
    fftRadix2(real, imag);
    for (size_t k = 0; k < bins; ++k)
    {
      const double magnitude = std::hypot(real[k], imag[k]);
      power[k] += magnitude * magnitude;
    }
  }

  spectrum.frequency.reserve(bins);
  spectrum.amplitude.reserve(bins);
  for (size_t k = 0; k < bins; ++k)
  {
    // 2/sum(window) turns the one-sided magnitude back into the peak
    // amplitude of a sinusoid at that bin.
    const double amplitude = 2.0 * std::sqrt(power[k] / static_cast<double>(segments)) / windowSum;
    spectrum.frequency.push_back(static_cast<double>(k) * spectrum.sampleRate / static_cast<double>(kSegment));
    spectrum.amplitude.push_back(amplitude);
  }

  // The peak, ignoring the lowest bins: below a couple of hertz this is
  // the vehicle manoeuvring, not vibration.
  const double lowCut = 3.0;
  std::vector<double> aboveCut;
  for (size_t k = 0; k < bins; ++k)
  {
    if (spectrum.frequency[k] < lowCut)
    {
      continue;
    }
    aboveCut.push_back(spectrum.amplitude[k]);
    if (spectrum.amplitude[k] > spectrum.peakAmplitude)
    {
      spectrum.peakAmplitude = spectrum.amplitude[k];
      spectrum.peakFrequency = spectrum.frequency[k];
    }
  }
  spectrum.noiseFloor = percentile(aboveCut, 0.5);
  return spectrum;
}

// A control loop's behaviour, not just its error: how well it tracks, how
// much it rings, how far it overshoots a step, and how late it answers.
struct TrackingStats
{
  bool valid = false;
  double rmse = 0.0;
  double peak = 0.0;
  double peakTime = 0.0;
  size_t paired = 0;
  double lagSec = 0.0;              // best cross-correlation lag
  double oscillationHz = 0.0;       // zero-crossing estimate
  double oscillationAmplitude = 0.0;  // RMS of the detrended error
  double overshootPercent = 0.0;    // median overshoot on setpoint steps
  int steps = 0;                    // setpoint steps the overshoot came from
};

// maxHoldSec bounds how long a setpoint sample may be held forward. It
// matters when the setpoint has gaps - PX4 logs NaN on an axis it is not
// driving, and once those samples are dropped the last real command must
// not be compared against a response it never asked for. 0 = hold
// indefinitely, which is right for a setpoint logged continuously.
TrackingStats analyseTracking(const Signal& actual, const Signal& setpoint, const Context& ctx, bool wrapAngle,
                              double stepThreshold, double maxHoldSec = 0.0)
{
  TrackingStats stats;
  if (!actual.valid() || !setpoint.valid())
  {
    return stats;
  }

  // Pair the two on the actual signal's timestamps, holding the setpoint
  // between its own samples - they are logged at different rates.
  std::vector<double> time;
  std::vector<double> value;
  std::vector<double> target;
  size_t j = 0;
  for (size_t i = 0; i < actual.v.size(); ++i)
  {
    const double t = actual.t[i];
    if (!ctx.includeTime(t))
    {
      continue;
    }
    while (j + 1 < setpoint.t.size() && setpoint.t[j + 1] <= t)
    {
      ++j;
    }
    if (t < setpoint.t[j] || !std::isfinite(actual.v[i]) || !std::isfinite(setpoint.v[j]) ||
        ctx.flightIndex(t) != ctx.flightIndex(setpoint.t[j])) continue;
    if (maxHoldSec > 0.0 && (t - setpoint.t[j]) > maxHoldSec)
    {
      continue;
    }
    time.push_back(t);
    value.push_back(actual.v[i]);
    target.push_back(setpoint.v[j]);
  }
  if (time.size() < 20)
  {
    return stats;
  }

  std::vector<double> error(time.size());
  double sumSquares = 0.0;
  double sum = 0.0;
  for (size_t i = 0; i < time.size(); ++i)
  {
    double e = value[i] - target[i];
    if (wrapAngle)
    {
      e = std::fmod(e + 540.0, 360.0) - 180.0;
    }
    error[i] = e;
    sumSquares += e * e;
    sum += e;
    if (i == 0 || std::abs(e) > stats.peak) stats.peakTime = time[i];
    stats.peak = std::max(stats.peak, std::abs(e));
  }
  stats.paired = time.size();
  stats.rmse = std::sqrt(sumSquares / static_cast<double>(error.size()));

  // Oscillation: how often the error crosses its own mean, and how big it
  // is when it does. A loop that rings crosses often with real amplitude;
  // one that is merely noisy crosses often with none.
  const double mean = sum / static_cast<double>(error.size());
  std::vector<int> flights;
  for (double t : time) flights.push_back(ctx.flightIndex(t));
  double span = 0.0;
  size_t crossings = 0;
  double detrendedSquares = 0.0;
  for (size_t i = 1; i < error.size(); ++i)
  {
    const double a = error[i - 1] - mean;
    const double b = error[i] - mean;
    if (flights[i] == flights[i - 1]) span += time[i] - time[i - 1];
    if (flights[i] == flights[i - 1] && (a < 0.0) != (b < 0.0))
    {
      ++crossings;
    }
    detrendedSquares += b * b;
  }
  if (span > 0.0)
  {
    stats.oscillationHz = static_cast<double>(crossings) / (2.0 * span);
  }
  stats.oscillationAmplitude = std::sqrt(detrendedSquares / static_cast<double>(error.size() - 1));

  // Response lag: the shift that best lines the response up with the
  // command, found by cross-correlation over the first half second.
  {
    std::vector<double> intervals;
    intervals.reserve(time.size());
    for (size_t i = 1; i < time.size(); ++i)
    {
      intervals.push_back(time[i] - time[i - 1]);
    }
    const double dt = percentile(intervals, 0.5);
    const int maxLag = dt > 0.0 ? static_cast<int>(0.5 / dt) : 0;
    double best = -2.0;
    int bestLag = 0;
    for (int lag = 0; lag <= maxLag; ++lag)
    {
      double covariance = 0.0;
      double energyA = 0.0;
      double energyB = 0.0;
      for (size_t i = static_cast<size_t>(lag); i < value.size(); ++i)
      {
        if (flights[i] != flights[i - lag]) continue;
        const double a = value[i];
        const double b = target[i - static_cast<size_t>(lag)];
        covariance += a * b;
        energyA += a * a;
        energyB += b * b;
      }
      const double denominator = std::sqrt(energyA * energyB);
      const double correlation = denominator > 0.0 ? covariance / denominator : 0.0;
      if (correlation > best)
      {
        best = correlation;
        bestLag = lag;
      }
    }
    stats.lagSec = bestLag * dt;
  }

  // Overshoot: on each step in the command, how far past the new target
  // the response went, as a share of the step.
  //
  // Only steps the command then holds are usable. A vehicle being flown
  // manually never stops moving, and measuring against a target that is
  // still changing charges the next manoeuvre to this step's overshoot -
  // which is how a normal flight ends up "overshooting by 300%".
  {
    constexpr double kSettleSeconds = 1.0;
    std::vector<double> overshoots;
    for (size_t i = 1; i < target.size(); ++i)
    {
      const double step = target[i] - target[i - 1];
      if (flights[i] != flights[i - 1] || std::abs(step) < stepThreshold)
      {
        continue;
      }

      double excursion = 0.0;
      bool held = true;
      size_t k = i;
      for (; k < target.size() && time[k] - time[i] < kSettleSeconds; ++k)
      {
        if (flights[k] != flights[i] || std::abs(target[k] - target[i]) > 0.2 * std::abs(step))
        {
          held = false;  // the command moved on; this is not a step response
          break;
        }
        const double beyond = (step > 0.0) ? (value[k] - target[i]) : (target[i] - value[k]);
        excursion = std::max(excursion, beyond);
      }
      if (!held || k == i)
      {
        continue;
      }
      overshoots.push_back(100.0 * excursion / std::abs(step));
      i = k;  // one measurement per step, not per sample of it
    }
    stats.steps = static_cast<int>(overshoots.size());
    if (!overshoots.empty())
    {
      stats.overshootPercent = percentile(overshoots, 0.5);
    }
  }

  stats.valid = true;
  return stats;
}

// Longest gap between consecutive samples, which is how a dropout shows
// up in a log: the topic simply stops being written.
double longestGap(const Signal& signal)
{
  double worst = 0.0;
  for (size_t i = 1; i < signal.t.size(); ++i)
  {
    worst = std::max(worst, signal.t[i] - signal.t[i - 1]);
  }
  return worst;
}
}  // namespace

// ---------------------------------------------------------------------
// 01-04  what this log is
// ---------------------------------------------------------------------

void analyzeFlightMetadata(Context& ctx, Section& section)
{
  addText(section, "Log format", ctx.isDataflash() ? "ArduPilot dataflash" : "PX4 ULog");
  addMetric(section, "Log duration", ctx.duration(), 1, "s");
  addMetric(section, "Logged topics", static_cast<double>(ctx.log().timeseries().size()), 0);
  addMetric(section, "Parameters", static_cast<double>(ctx.log().parameters().size()), 0);
  addMetric(section, "Text messages", static_cast<double>(ctx.log().logs().size()), 0);
  if (!ctx.log().infoMultiple().empty())
  {
    // The multi-part records themselves are printed in section 03; what
    // belongs here is that the log carries them.
    QStringList keys;
    for (const auto& [key, values] : ctx.log().infoMultiple())
    {
      (void)values;
      keys.append(QString::fromStdString(key));
    }
    addMetric(section, "Multi-part records", static_cast<double>(keys.size()), 0, QString(), keys.join(", "));
  }

  size_t samples = 0;
  for (const auto& [name, series] : ctx.log().timeseries())
  {
    (void)name;
    samples += series.timestamps.size();
  }
  addMetric(section, "Total samples", static_cast<double>(samples), 0);

  section.severity = Severity::Info;
  section.summary = QString("%1 of logging across %2 topics.")
                        .arg(QString::number(ctx.duration(), 'f', 1) + " s")
                        .arg(ctx.log().timeseries().size());
}

void analyzeVehicleInformation(Context& ctx, Section& section)
{
  QString airframe;
  if (ctx.isDataflash())
  {
    // ArduPilot describes the airframe with FRAME_CLASS/FRAME_TYPE.
    if (ctx.hasParameter("FRAME_CLASS"))
    {
      const int frameClass = static_cast<int>(ctx.parameter("FRAME_CLASS"));
      const int frameType = static_cast<int>(ctx.parameter("FRAME_TYPE"));
      airframe = QString("%1 / type %2").arg(frameClassName(frameClass)).arg(frameType);
      addText(section, "Frame class", frameClassName(frameClass));
      addMetric(section, "Frame type", frameType, 0);
    }
  }
  else if (ctx.hasParameter("SYS_AUTOSTART"))
  {
    airframe = QString("PX4 airframe %1").arg(static_cast<int>(ctx.parameter("SYS_AUTOSTART")));
    addMetric(section, "SYS_AUTOSTART", ctx.parameter("SYS_AUTOSTART"), 0);
  }

  // Motor count from however many outputs actually move.
  const int motors = motorOutputs(ctx).size();
  if (motors > 0)
  {
    addMetric(section, "Active outputs", motors, 0, "channels", "channels whose output actually moved");
  }

  if (airframe.isEmpty())
  {
    airframe = "not recorded";
  }
  addText(section, "Airframe", airframe);
  section.severity = Severity::Info;
  section.summary = airframe;
}

namespace
{
// PX4 packs ver_sw_release as major<<24 | minor<<16 | patch<<8 | type.
QString decodePx4Release(const QString& raw)
{
  bool ok = false;
  const quint32 packed = raw.toUInt(&ok);
  if (!ok || packed == 0)
  {
    return QString();
  }
  const QString type = [packed]() -> QString {
    switch (packed & 0xFF)
    {
      case 0: return "dev";
      case 64: return "alpha";
      case 128: return "beta";
      case 192: return "rc";
      case 255: return "release";
      default: return QString();
    }
  }();
  QString version = QString("%1.%2.%3")
                        .arg((packed >> 24) & 0xFF)
                        .arg((packed >> 16) & 0xFF)
                        .arg((packed >> 8) & 0xFF);
  if (!type.isEmpty())
  {
    version += " " + type;
  }
  return version;
}
}  // namespace

void analyzeFirmwareInformation(Context& ctx, Section& section)
{
  QString version;

  // Everything the log records about itself, in full - this is the same
  // key/value set the viewer's Info tab shows, and in a report about a
  // specific aircraft the build details are the point.
  for (const auto& [key, value] : ctx.log().info())
  {
    const QString name = QString::fromStdString(key);
    const QString text = QString::fromStdString(value);
    if (name == "ver_sw_release")
    {
      const QString decoded = decodePx4Release(text);
      addText(section, name, decoded.isEmpty() ? text : QString("%1  (%2)").arg(decoded).arg(text));
      version = decoded.isEmpty() ? text : decoded;
      continue;
    }
    addText(section, name, text);
    if (version.isEmpty() && (name == "firmware_version" || name == "firmware_string"))
    {
      version = text;
    }
  }
  if (!version.isEmpty())
  {
    addText(section, "Version", version);
  }

  // ULog INFO_MULTIPLE: what the flight controller said about itself at
  // boot and what its performance counters read before and after the
  // flight. Too long for the key/value table above - and worth having
  // verbatim, since the console output is where a driver that failed to
  // start says so.
  int blocks = 0;
  for (const auto& [key, values] : ctx.log().infoMultiple())
  {
    const QString name = QString::fromStdString(key);
    for (int i = 0; i < static_cast<int>(values.size()); ++i)
    {
      // Only numbered when there is more than one: PX4 writes a single
      // record per key, and "boot_console_output (1 of 1)" reads as if
      // something were missing.
      const QString title =
          values.size() == 1 ? name : QString("%1 (%2 of %3)").arg(name).arg(i + 1).arg(values.size());
      const QString text = QString::fromStdString(values[static_cast<size_t>(i)]);
      const int before = section.texts.size();
      addTextBlock(section, title, text, QString("ULog INFO_MULTIPLE, %1 bytes").arg(text.size()));
      blocks += (section.texts.size() > before) ? 1 : 0;
    }
  }

  const bool empty = section.metrics.isEmpty() && section.texts.isEmpty();
  section.severity = empty ? Severity::NoData : Severity::Info;
  section.summary = empty ? "This log records no firmware identification."
                          : QString("%1 properties recorded%2%3.")
                                .arg(ctx.log().info().size())
                                .arg(version.isEmpty() ? QString() : QString("; firmware ") + version)
                                .arg(blocks == 0 ? QString()
                                                 : QString("; %1 multi-part record%2 (console output, perf dumps)")
                                                       .arg(blocks)
                                                       .arg(blocks == 1 ? "" : "s"));
}

void analyzeLogIntegrity(Context& ctx, Section& section)
{
  // Two things can go wrong with a log itself: it stops early (power cut
  // mid-write), or it drops records under load. Both show up as gaps in
  // topics that are otherwise written at a fixed rate.
  const Signal reference = ctx.signal({ { "IMU[0]", "/GyrX", 1.0 },
                                        { "sensor_combined", "/gyro_rad.00", 1.0 },
                                        { "ATT", "/Roll", 1.0 },
                                        { "vehicle_attitude", "/q_euler/roll_deg", 1.0 } });
  noteSource(section, reference);
  AnalysisTable audit{
    "Sampling and validity by signal",
    { "Signal", "Samples", "Finite", "First (s)", "Last (s)", "Median Hz", "Max gap (s)", "Equal / back" },
    { 32, 10, 9, 9, 9, 10, 12, 9 }, {},
    "Finite is the share of numeric samples. An inactive setpoint may be undefined by design. "
    "Timing statistics use positive intervals. The last column counts duplicate or backward timestamps. "
    "A gap in a recorded stream does not by itself identify packet loss."
  };
  const auto inspect = [&audit](const Signal& sample) {
    if (!sample.valid()) return;
    std::vector<double> dt;
    int repeated = 0;
    int backwards = 0;
    double gap = 0;
    for (size_t i = 1; i < sample.size(); ++i)
    {
      const double delta = sample.t[i] - sample.t[i - 1];
      if (delta > 0) dt.push_back(delta);
      else if (delta == 0) ++repeated;
      else ++backwards;
      gap = std::max(gap, delta);
    }
    const double median = percentile(dt, 0.5);
    audit.rows.append(QStringList{ sample.source, QString::number(sample.size()),
        QString::number(100.0 * statsOf(sample.v).count / sample.size(), 'f', 1) + "%",
        QString::number(sample.t.front(), 'f', 2), QString::number(sample.t.back(), 'f', 2),
        median > 0 ? QString::number(1.0 / median, 'f', 1) : "N/A",
        dt.empty() ? "N/A" : QString::number(gap, 'f', 3), QString("%1 / %2").arg(repeated).arg(backwards) });
  };
  inspect(reference);
  inspect(ctx.signal({ { "vehicle_status", "/nav_state" }, { "MODE", "/Mode" } }));
  inspect(ctx.signal({ { "vehicle_land_detected", "/landed" } }));
  inspect(ctx.signal({ { "vehicle_attitude", "/q_euler/pitch_deg" }, { "ATT", "/Pitch" } }));
  inspect(ctx.signal({ { "vehicle_local_position", "/z" }, { "CTUN", "/Alt" } }));
  inspect(ctx.signal({ { "vehicle_local_position_setpoint", "/z" }, { "CTUN", "/DAlt" } }));
  inspect(ctx.signal({ { "vehicle_gps_position", "/fix_type" }, { "GPS[0]", "/Status" } }));
  inspect(ctx.signal({ { "input_rc", "/values.00" }, { "RCIN", "/C1" } }));
  inspect(ctx.signal({ { "cpuload", "/load" }, { "PM", "/Load" } }));
  inspect(ctx.signal({ { "battery_status", "/voltage_v" }, { "BAT[0]", "/Volt" } }));
  if (!audit.rows.isEmpty()) section.tables.append(audit);
  if (reference.size() < 2)
  {
    section.summary = "No steadily-logged topic to check continuity against.";
    return;
  }

  const double gap = longestGap(reference);
  double median = 0.0;
  {
    std::vector<double> intervals;
    intervals.reserve(reference.t.size());
    for (size_t i = 1; i < reference.t.size(); ++i)
    {
      intervals.push_back(reference.t[i] - reference.t[i - 1]);
    }
    median = percentile(intervals, 0.5);
  }

  addMetric(section, "Reference rate", median > 0.0 ? 1.0 / median : 0.0, 1, "Hz", reference.source);
  addMetric(section, "Longest gap", gap, 3, "s");
  addMetric(section, "Gap / nominal interval", median > 0.0 ? gap / median : 0.0, 1, "x");

  // A gap of more than half a second in a 100+ Hz topic is a real
  // interruption, not scheduling jitter.
  const Severity outcome = gradeAbove(gap, 0.5, 2.0);
  if (outcome != Severity::Ok)
  {
    addFinding(section, outcome, "Logging gap",
                QString("The %1 topic stopped for %2 s.").arg(reference.source).arg(gap, 0, 'f', 2),
                QString("longest gap %1 s vs nominal %2 s").arg(gap, 0, 'f', 2).arg(median, 0, 'f', 3),
                { "SD card", "Logger" },
                "Check the SD card (class and free space) - dropped log records usually mean the card "
                "cannot keep up, and the same gaps hide whatever happened during them.");
  }
  else
  {
    section.severity = Severity::Ok;
  }
  addMatrix(section, "Log integrity", "sample timestamps", "longest gap vs nominal interval", "threshold 0.5 / 2.0 s",
            "SD card, Logger", "Logging gap", outcome);

  const auto& messages = ctx.log().logs();
  addMetric(section, "Text messages", static_cast<double>(messages.size()), 0, "", "See Recorder messages");
  section.summary = QString("Reference stream maximum gap %1 s. Text messages: %2.").arg(gap, 0, 'f', 2).arg(messages.size());
}

// ---------------------------------------------------------------------
// 05-07  what the flight was
// ---------------------------------------------------------------------

namespace
{
QString number(double value, int precision = 2)
{
  return std::isfinite(value) ? QString::number(value, 'f', precision) : QString("N/A");
}

void flightComparison(const Context& ctx, Section& section)
{
  const Signal vx = ctx.signal({ { "vehicle_local_position", "/vx" }, { "XKF1[0]", "/VN" } });
  const Signal vy = ctx.signal({ { "vehicle_local_position", "/vy" }, { "XKF1[0]", "/VE" } });
  const Signal height = ctx.signal({ { "vehicle_local_position", "/z", -1 }, { "XKF1[0]", "/PD", -1 } });
  const Signal voltage = ctx.signal({ { "battery_status", "/voltage_filtered_v" }, { "battery_status", "/voltage_v" },
                                      { "BAT[0]", "/Volt" } });
  const Signal cpu = ctx.signal({ { "cpuload", "/load", 100 }, { "PM", "/Load", 0.1 } });
  for (const Signal* signal : { &vx, &vy, &height, &voltage, &cpu }) noteSource(section, *signal);

  AnalysisTable table{
    "Flight comparison",
    { "Flight", "Start (s)", "End (s)", "Time (s)", "Peak Z (m)", "Speed (m/s)", "Min V", "CPU max", "End state" },
    { 8, 10, 10, 10, 12, 13, 9, 11, 17 }, {},
    "Peak Z is height above the local origin. Speed is peak horizontal speed. Voltage uses the first pack. "
    "N/A indicates no valid observation in that interval. An open interval stops at its last airborne sample."
  };
  struct Peaks { double z = NAN, speed = NAN, volts = NAN, load = NAN; };
  QVector<Peaks> peaks(ctx.flights().size());
  const auto visit = [&](const Signal& signal, auto update) {
    for (size_t i = 0; i < signal.size(); ++i)
    {
      const int index = ctx.flightIndex(signal.t[i]);
      if (index >= 0 && std::isfinite(signal.v[i])) update(peaks[index], i, signal.v[i]);
    }
  };
  visit(height, [](Peaks& p, size_t, double v) { p.z = std::fmax(p.z, v); });
  visit(cpu, [](Peaks& p, size_t, double v) { p.load = std::fmax(p.load, v); });
  visit(voltage, [](Peaks& p, size_t, double v) { if (v > 0) p.volts = std::fmin(p.volts, v); });
  visit(vx, [&](Peaks& p, size_t i, double v) {
    if (i < vy.size() && vx.t[i] == vy.t[i] && std::isfinite(vy.v[i]))
      p.speed = std::fmax(p.speed, std::hypot(v, vy.v[i]));
  });
  for (int i = 0; i < peaks.size(); ++i)
  {
    const auto& f = ctx.flights()[i];
    const auto& p = peaks[i];
    table.rows.append(QStringList{ QString::number(i + 1), number(f.start), number(f.end), number(f.end - f.start),
        number(p.z), number(p.speed), number(p.volts), std::isfinite(p.load) ? number(p.load, 1) + "%" : "N/A",
        f.landingObserved ? "Landed" : "Unconfirmed" });
  }
  section.tables.append(table);
}
}  // namespace

void analyzeFlightPhase(Context& ctx, Section& section)
{
  // "In flight" is taken from whatever the log says most directly: the
  // land detector on PX4, otherwise motor output well above idle.
  Signal source = ctx.signal({ { "vehicle_land_detected", "/landed", 1.0 } });
  bool landedFlag = source.valid();
  if (!landedFlag)
  {
    // The busiest output is the one that best separates flight from idle.
    const QVector<Signal> outputs = motorOutputs(ctx);
    double widest = 0.0;
    for (const Signal& out : outputs)
    {
      const Stats stats = statsOf(out.v);
      if (stats.max - stats.min > widest)
      {
        widest = stats.max - stats.min;
        source = out;
      }
    }
  }
  noteSource(section, source);
  if (!source.valid())
  {
    section.summary = "Neither a land detector nor motor outputs to work from.";
    return;
  }

  double threshold = 0.5;
  if (!landedFlag)
  {
    const Stats stats = statsOf(source.v);
    threshold = stats.min + std::max(60.0, (stats.max - stats.min) * 0.25);
    addMetric(section, "Estimated flight threshold", threshold, 0, "us", source.source);
  }

  // A detector transition closes the preceding interval. Motor output alone
  // is a weaker proxy, so keep one activity envelope for that fallback.
  double start = -1.0;
  double last = -1.0;
  for (size_t i = 0; i < source.size(); ++i)
  {
    const double t = source.t[i];
    if (!std::isfinite(source.v[i]) || t < last || t > ctx.duration()) continue;
    if (landedFlag ? source.v[i] < threshold : source.v[i] > threshold)
    {
      if (start < 0) start = std::max(0.0, t);
      last = t;
    }
    else if (landedFlag && start >= 0)
    {
      ctx.addFlight(start, t, true);
      start = -1.0;
    }
  }
  if (start >= 0) ctx.addFlight(start, last, false);

  for (int i = 0; i < ctx.flights().size(); ++i)
  {
    const auto& f = ctx.flights()[i];
    const QString label = QString("Flight %1").arg(i + 1);
    addTimeline(section, f.start, false, "Airborne", label + " / " + source.source);
    addTimeline(section, f.end, false, f.landingObserved ? "Landing" : "Last airborne sample", label);
  }

  // Arm and disarm bracket the flight and are what a timeline starts from.
  const Signal arming = ctx.signal({ { "vehicle_status", "/arming_state", 1.0 }, { "ARM", "/ArmState", 1.0 } });
  if (arming.valid())
  {
    const double armedValue = ctx.isDataflash() ? 1.0 : 2.0;
    bool wasArmed = false;
    for (size_t i = 0; i < arming.v.size(); ++i)
    {
      const bool armed = arming.v[i] == armedValue;
      if (armed != wasArmed)
      {
        addTimeline(section, arming.t[i], false, armed ? "Armed" : "Disarmed", arming.source);
        wasArmed = armed;
      }
    }
  }

  section.severity = Severity::Info;
  if (!ctx.hasFlightWindow())
  {
    section.summary = "No airborne interval identified. Statistics use the full log.";
    return;
  }
  flightComparison(ctx, section);
  addMetric(section, "Airborne", ctx.airborneSeconds(), 2, "s");
  addMetric(section, "Outside flight intervals", ctx.duration() - ctx.airborneSeconds(), 2, "s");
  section.summary = QString("%1 airborne intervals totaling %2 s (%3).")
                        .arg(ctx.flights().size()).arg(ctx.airborneSeconds(), 0, 'f', 2)
                        .arg(landedFlag ? "land detector" : "estimated from output activity");
}

void analyzeReturn(Context& ctx, Section& section)
{
  const Signal mode = ctx.signal({ { "vehicle_status", "/nav_state" }, { "MODE", "/Mode" } });
  noteSource(section, mode);
  if (!mode.valid() || !ctx.hasFlightWindow())
  {
    section.summary = "Airborne RTL requires both mode and flight interval data.";
    return;
  }

  const Signal lat = ctx.signal({ { "vehicle_global_position", "/lat" } });
  const Signal lon = ctx.signal({ { "vehicle_global_position", "/lon" } });
  const Signal homeLat = ctx.signal({ { "home_position", "/lat" } });
  const Signal homeLon = ctx.signal({ { "home_position", "/lon" } });
  const Signal valid = ctx.signal({ { "home_position", "/valid_hpos" } });
  for (const Signal* signal : { &lat, &lon, &homeLat, &homeLon, &valid }) noteSource(section, *signal);
  const bool ordered = std::is_sorted(lat.t.begin(), lat.t.end()) && std::is_sorted(homeLat.t.begin(), homeLat.t.end());
  const auto distance = [&](double time) -> double {
    if (!ordered) return NAN;
    // Never borrow a future home fix or carry a stale vehicle estimate.
    const auto pos = std::upper_bound(lat.t.begin(), lat.t.end(), time);
    const auto home = std::upper_bound(homeLat.t.begin(), homeLat.t.end(), time);
    if (pos == lat.t.begin() || home == homeLat.t.begin()) return NAN;
    const size_t i = pos - lat.t.begin() - 1;
    const size_t h = home - homeLat.t.begin() - 1;
    if (i >= lon.size() || h >= homeLon.size() || h >= valid.size() || valid.v[h] != 1 ||
        time - lat.t[i] > 1.0 || lat.t[i] != lon.t[i] || homeLat.t[h] != homeLon.t[h] ||
        homeLat.t[h] != valid.t[h]) return NAN;
    const auto usable = [](double a, double b) {
      return std::abs(a) <= 90 && std::abs(b) <= 180 && (a != 0 || b != 0);
    };
    if (!usable(lat.v[i], lon.v[i]) || !usable(homeLat.v[h], homeLon.v[h])) return NAN;
    const double north = lat.v[i] - homeLat.v[h];
    const double east = std::remainder(lon.v[i] - homeLon.v[h], 360.0) *
                        std::cos((lat.v[i] + homeLat.v[h]) * PI / 360.0);
    return 6371000.0 * PI / 180.0 * std::hypot(north, east);
  };
  AnalysisTable table{
    "RTL interval review",
    { "RTL", "Flight", "Start (s)", "End (s)", "Time (s)", "Home in (m)", "Home out (m)", "Exit observation" },
    { 6, 8, 11, 11, 10, 13, 14, 27 }, {},
    "Distances use the latest valid horizontal home state and vehicle position at each boundary (position age up to 1 s). "
    "Home may change. A mode transition alone does not establish the trigger, target or landing accuracy."
  };
  AnalysisTable approaches{
    "Home approach by RTL interval",
    { "RTL", "Start (m)", "Closest (m)", "At +s", "To 5 m (s)", "To 2 m (s)", "Exit (m)", "Observation" },
    { 6, 11, 13, 9, 12, 12, 10, 27 }, {},
    "Distances use horizontal position fixes during RTL. Times are seconds from entry to the first recorded fix "
    "inside each radius. The 5 m and 2 m radii are descriptive only. N/A means no qualifying fix. "
    "A change to the recorded home reference prevents a direct comparison."
  };
  int outside = 0, reached = 0, inside = 0, uncertain = 0;
  QStringList missed;
  constexpr double nearRadius = 5.0;
  constexpr double innerRadius = 2.0;
  int segments = 0;
  int landings = 0;
  double duration = 0;
  // Count only the overlap with each airborne interval. A mode switch
  // describes what followed RTL, without attributing a reason for it.
  for (size_t i = 0; i < mode.size(); )
  {
    size_t j = i + 1;
    while (j < mode.size() && mode.v[j] == mode.v[i]) ++j;
    if (std::isfinite(mode.v[i]) && flightModeName(int(mode.v[i]), ctx.isDataflash()) == "RTL")
    {
      const double until = j < mode.size() ? mode.t[j] : mode.t.back();
      for (int k = 0; k < ctx.flights().size(); ++k)
      {
        const auto& f = ctx.flights()[k];
        const double begin = std::max(mode.t[i], f.start);
        const double end = std::min(until, f.end);
        if (end <= begin) continue;
        duration += end - begin;
        QString exit = "last observation";
        if (end == f.end && f.landingObserved)
        {
          exit = "landing in RTL";
          ++landings;
        }
        else if (end < f.end && j < mode.size() && std::isfinite(mode.v[j]))
        {
          exit = "next mode: " + flightModeName(int(mode.v[j]), ctx.isDataflash());
        }
        const double entry = distance(begin);
        const double departure = distance(end);
        table.rows.append(QStringList{ QString::number(++segments), QString::number(k + 1), number(begin),
                                       number(end), number(end - begin), number(entry, 1), number(departure, 1), exit });
        if (!ordered || !lat.valid() || !homeLat.valid()) continue;
        const auto home = std::upper_bound(homeLat.t.begin(), homeLat.t.end(), begin);
        bool changed = false;
        for (auto it = home; it != homeLat.t.end() && *it <= end; ++it)
        {
          const size_t h = it - homeLat.t.begin();
          if (h == 0 || h >= homeLon.size() || h >= valid.size() || valid.v[h] != 1 ||
              homeLat.v[h] != homeLat.v[h - 1] || homeLon.v[h] != homeLon.v[h - 1]) changed = true;
        }
        double closest = NAN, closestTime = NAN, nearTime = NAN, innerTime = NAN;
        double last = begin, maxGap = 0;
        int fixes = 0;
        for (auto it = std::lower_bound(lat.t.begin(), lat.t.end(), begin); it != lat.t.end() && *it < end; ++it)
        {
          const double r = distance(*it);
          if (!std::isfinite(r)) continue;
          ++fixes;
          maxGap = std::max(maxGap, *it - last);
          last = *it;
          if (!std::isfinite(closest) || r < closest)
          {
            closest = r;
            closestTime = *it - begin;
          }
          if (!std::isfinite(nearTime) && r <= nearRadius) nearTime = *it - begin;
          if (!std::isfinite(innerTime) && r <= innerRadius) innerTime = *it - begin;
        }
        maxGap = std::max(maxGap, end - last);
        QString state;
        if (changed || !std::isfinite(entry) || fixes < 2 || maxGap > 1.0)
        {
          ++uncertain;
          state = changed ? "Home changed" : "Limited coverage";
          closest = closestTime = nearTime = innerTime = NAN;
        }
        else if (entry <= nearRadius)
        {
          ++inside;
          state = "Started within 5 m";
        }
        else
        {
          ++outside;
          if (std::isfinite(nearTime))
          {
            ++reached;
            state = "Entered 5 m";
          }
          else
          {
            missed << QString::number(segments);
            state = "No fix within 5 m";
          }
        }
        approaches.rows.append(QStringList{ QString::number(segments), number(entry, 1), number(closest, 1),
          number(closestTime), number(nearTime), number(innerTime), number(departure, 1), state });
      }
    }
    i = j;
  }
  section.severity = Severity::Info;
  section.summary = QString("%1 airborne RTL segments, %2 s total, landings observed in RTL: %3.")
                        .arg(segments).arg(duration, 0, 'f', 2).arg(landings);
  if (!approaches.rows.isEmpty())
  {
    section.summary += QString(" Of %1 approaches starting beyond 5 m, %2 entered that radius. "
                               "%3 started inside. %4 had insufficient coverage or a changed reference.")
                           .arg(outside).arg(reached).arg(inside).arg(uncertain);
    if (!missed.isEmpty()) section.summary += " No fix within 5 m during RTL " + missed.join(", ") + ".";
    approaches.note += " At least two fixes and a maximum 1 s gap are required.";
    section.tables.append(table);
    section.tables.append(approaches);
  }
  else if (segments)
  {
    section.tables.append(table);
  }

}

void analyzeFlightMode(Context& ctx, Section& section)
{
  const Signal mode = ctx.signal({ { "vehicle_status", "/nav_state", 1.0 }, { "MODE", "/Mode", 1.0 } });
  noteSource(section, mode);
  if (!mode.valid())
  {
    section.summary = "No flight-mode topic in this log.";
    return;
  }

  const bool dataflash = ctx.isDataflash();
  QVector<QPair<QString, double>> timeInMode;
  int changes = 0;
  double previousValue = -1.0;
  QString previousName;
  double previousTime = mode.t.empty() ? 0.0 : mode.t.front();

  const auto accumulate = [&timeInMode](const QString& name, double seconds) {
    for (auto& entry : timeInMode)
    {
      if (entry.first == name)
      {
        entry.second += seconds;
        return;
      }
    }
    timeInMode.append({ name, seconds });
  };

  for (size_t i = 0; i < mode.v.size(); ++i)
  {
    const double value = mode.v[i];
    if (!std::isfinite(value) || value == previousValue)
    {
      continue;
    }
    const QString name = flightModeName(static_cast<int>(value), dataflash);
    addTimeline(section, mode.t[i], false, "Mode: " + name, mode.source);
    if (!previousName.isEmpty())
    {
      accumulate(previousName, mode.t[i] - previousTime);
      ++changes;
    }
    previousName = name;
    previousTime = mode.t[i];
    previousValue = value;
  }
  if (!previousName.isEmpty())
  {
    accumulate(previousName, (mode.t.empty() ? 0.0 : mode.t.back()) - previousTime);
  }

  std::sort(timeInMode.begin(), timeInMode.end(),
            [](const QPair<QString, double>& a, const QPair<QString, double>& b) { return a.second > b.second; });
  for (const auto& entry : timeInMode)
  {
    addMetric(section, entry.first, entry.second, 1, "s", "whole mode record");
  }
  addMetric(section, "Mode changes", changes, 0);

  section.severity = Severity::Info;
  section.summary = timeInMode.isEmpty() ? QString() : QString("Mostly %1; %2 mode changes.").arg(timeInMode.first().first).arg(changes);
}

void analyzeMission(Context& ctx, Section& section)
{
  const Signal commands = ctx.signal({ { "CMD", "/CNum", 1.0 }, { "mission", "/instance_count", 1.0 } });
  noteSource(section, commands);
  if (!commands.valid())
  {
    const Signal total = ctx.signal({ { "mission_result", "/seq_total" } });
    noteSource(section, total);
    if (total.valid())
    {
      section.severity = Severity::Info;
      section.summary = QString("Maximum reported mission length: %1 items. See mission execution for progress.")
                            .arg(statsOf(total.v).max);
      return;
    }
    section.summary = "No mission item metadata available.";
    return;
  }
  addMetric(section, "Mission items logged", static_cast<double>(commands.v.size()), 0);
  const Stats stats = statsOf(commands.v);
  addMetric(section, "Highest item index", stats.max, 0);
  section.severity = Severity::Info;
  section.summary = QString("%1 mission records.").arg(commands.v.size());
}

// ---------------------------------------------------------------------
// 08-12  state
// ---------------------------------------------------------------------

void analyzeGps(Context& ctx, Section& section)
{
  const Signal sats = ctx.signal({ { "vehicle_gps_position", "/satellites_used", 1.0 }, { "GPS[0]", "/NSats", 1.0 },
                                    { "GPS", "/NSats", 1.0 } });
  const Signal fix = ctx.signal({ { "vehicle_gps_position", "/fix_type", 1.0 }, { "GPS[0]", "/Status", 1.0 },
                                  { "GPS", "/Status", 1.0 } });
  const Signal hdop = ctx.signal({ { "vehicle_gps_position", "/hdop", 1.0 }, { "GPS[0]", "/HDop", 1.0 },
                                    { "GPS", "/HDop", 1.0 } });
  noteSource(section, sats);
  noteSource(section, fix);
  noteSource(section, hdop);

  if (!fix.valid() && !sats.valid())
  {
    section.summary = "No GPS topic in this log.";
    return;
  }

  Severity outcome = Severity::Ok;
  QStringList evidence;

  if (fix.valid())
  {
    const std::vector<double> inFlight = ctx.inFlight(fix);
    size_t noFix = 0;
    for (double v : inFlight)
    {
      if (v < 3.0)
      {
        ++noFix;
      }
    }
    const double dropoutRate = inFlight.empty() ? 0.0 : 100.0 * static_cast<double>(noFix) / static_cast<double>(inFlight.size());
    addMetric(section, "3D fix dropout rate", dropoutRate, 2, "%", "share of in-flight samples below fix type 3");
    evidence << QString("fix dropout %1%").arg(dropoutRate, 0, 'f', 2);

    const Severity fixOutcome = gradeAbove(dropoutRate, 1.0, 10.0);
    outcome = worse(outcome, fixOutcome);
    if (fixOutcome != Severity::Ok)
    {
      addFinding(section, fixOutcome, "GPS anomaly",
                  QString("The receiver was below a 3D fix for %1% of the flight.").arg(dropoutRate, 0, 'f', 2),
                  QString("fix dropout rate %1%").arg(dropoutRate, 0, 'f', 2), { "EKF", "Navigation", "Failsafe" },
                  "Check antenna placement and interference from power wiring or video transmitters; the "
                  "estimator loses its position aiding whenever the fix drops.");
    }
  }

  if (sats.valid())
  {
    const std::vector<double> inFlight = ctx.inFlight(sats);
    const Stats stats = statsOf(inFlight);
    addMetric(section, "Satellites (min)", stats.min, 0);
    addMetric(section, "Satellites (mean)", stats.mean, 1);
    evidence << QString("min sats %1").arg(stats.min, 0, 'f', 0);

    const Severity satOutcome = gradeBelow(stats.min, 8.0, 6.0);
    outcome = worse(outcome, satOutcome);
    if (satOutcome != Severity::Ok)
    {
      addFinding(section, satOutcome, "GPS anomaly",
                  QString("Satellite count fell to %1 in flight.").arg(stats.min, 0, 'f', 0),
                  QString("minimum %1 satellites, mean %2").arg(stats.min, 0, 'f', 0).arg(stats.mean, 0, 'f', 1),
                  { "EKF", "Navigation" },
                  "Fewer than 8 satellites leaves little margin; move the GPS away from noise sources or "
                  "fit a ground plane.");
    }
  }

  if (hdop.valid())
  {
    const Stats stats = statsOf(ctx.inFlight(hdop));
    addMetric(section, "HDOP (max)", stats.max, 2);
    addMetric(section, "HDOP (mean)", stats.mean, 2);
    evidence << QString("max HDOP %1").arg(stats.max, 0, 'f', 2);
    const Severity hdopOutcome = gradeAbove(stats.max, 2.0, 4.0);
    outcome = worse(outcome, hdopOutcome);
    if (hdopOutcome != Severity::Ok)
    {
      addFinding(section, hdopOutcome, "GPS anomaly",
                  QString("HDOP peaked at %1, so the horizontal solution was weak.").arg(stats.max, 0, 'f', 2),
                  QString("max HDOP %1").arg(stats.max, 0, 'f', 2), { "EKF", "Position" },
                  "Fly with a clearer view of the sky, or wait for a better constellation before arming.");
    }
  }

  addChart(section, "GPS reception", "count / fix type",
            { seriesFrom("satellites", sats), seriesFrom("fix type", fix) });
  addChart(section, "Horizontal dilution of precision", "HDOP", { seriesFrom("HDOP", hdop) }, { 2.0 });
  addMatrix(section, "GPS", "satellites, fix type, HDOP", "dropout rate, minimum satellites", "threshold", "EKF, Navigation",
            "GPS anomaly", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = evidence.join(", ");
}

void analyzePosition(Context& ctx, Section& section)
{
  const Signal north = ctx.signal({ { "vehicle_local_position", "/x", 1.0 }, { "XKF1[0]", "/PN", 1.0 } });
  const Signal east = ctx.signal({ { "vehicle_local_position", "/y", 1.0 }, { "XKF1[0]", "/PE", 1.0 } });
  const Signal down = ctx.signal({ { "vehicle_local_position", "/z", 1.0 }, { "XKF1[0]", "/PD", 1.0 } });
  noteSource(section, north);
  noteSource(section, east);
  noteSource(section, down);

  if (!north.valid() || !east.valid())
  {
    section.summary = "No local position estimate in this log.";
    return;
  }

  const Stats northStats = statsOf(ctx.inFlight(north));
  const Stats eastStats = statsOf(ctx.inFlight(east));
  addMetric(section, "North extent", northStats.max - northStats.min, 1, "m");
  addMetric(section, "East extent", eastStats.max - eastStats.min, 1, "m");
  if (down.valid())
  {
    const Stats downStats = statsOf(ctx.inFlight(down));
    // Local frame is NED, so "down" is negative when climbing.
    addMetric(section, "Maximum height above origin", -downStats.min, 1, "m");
  }
  section.severity = Severity::Info;
  section.summary = QString("Flew a %1 x %2 m box.")
                        .arg(northStats.max - northStats.min, 0, 'f', 0)
                        .arg(eastStats.max - eastStats.min, 0, 'f', 0);
}

void analyzeVelocity(Context& ctx, Section& section)
{
  const Signal vn = ctx.signal({ { "vehicle_local_position", "/vx", 1.0 }, { "XKF1[0]", "/VN", 1.0 } });
  const Signal ve = ctx.signal({ { "vehicle_local_position", "/vy", 1.0 }, { "XKF1[0]", "/VE", 1.0 } });
  const Signal vd = ctx.signal({ { "vehicle_local_position", "/vz", 1.0 }, { "XKF1[0]", "/VD", 1.0 } });
  noteSource(section, vn);
  noteSource(section, ve);
  noteSource(section, vd);
  if (!vn.valid() || !ve.valid())
  {
    section.summary = "No velocity estimate in this log.";
    return;
  }

  double maxGround = 0.0;
  const size_t count = std::min(vn.v.size(), ve.v.size());
  for (size_t i = 0; i < count; ++i)
  {
    if (ctx.includeTime(vn.t[i])) maxGround = std::max(maxGround, std::hypot(vn.v[i], ve.v[i]));
  }
  addMetric(section, "Maximum ground speed", maxGround, 1, "m/s");
  if (vd.valid())
  {
    const Stats stats = statsOf(ctx.inFlight(vd));
    addMetric(section, "Maximum climb rate", -stats.min, 1, "m/s");
    addMetric(section, "Maximum descent rate", stats.max, 1, "m/s");
  }
  section.severity = Severity::Info;
  section.summary = QString("Peak ground speed %1 m/s.").arg(maxGround, 0, 'f', 1);
}

void analyzeAttitude(Context& ctx, Section& section)
{
  const Signal roll = ctx.signal({ { "vehicle_attitude", "/q_euler/roll_deg", 1.0 }, { "ATT", "/Roll", 1.0 } });
  const Signal pitch = ctx.signal({ { "vehicle_attitude", "/q_euler/pitch_deg", 1.0 }, { "ATT", "/Pitch", 1.0 } });
  noteSource(section, roll);
  noteSource(section, pitch);
  if (!roll.valid() || !pitch.valid())
  {
    section.summary = "No attitude estimate in this log.";
    return;
  }

  const Stats rollStats = statsOf(ctx.inFlight(roll));
  const Stats pitchStats = statsOf(ctx.inFlight(pitch));
  const double maxLean = std::max({ std::abs(rollStats.min), std::abs(rollStats.max), std::abs(pitchStats.min),
                                    std::abs(pitchStats.max) });
  addMetric(section, "Maximum roll", std::max(std::abs(rollStats.min), std::abs(rollStats.max)), 1, "deg");
  addMetric(section, "Maximum pitch", std::max(std::abs(pitchStats.min), std::abs(pitchStats.max)), 1, "deg");

  // Past ~60 degrees a multirotor has lost most of its vertical thrust
  // component; past 80 it is on its way to inverted.
  const Severity outcome = gradeAbove(maxLean, 60.0, 80.0);
  if (outcome != Severity::Ok)
  {
    addFinding(section, outcome, "Attitude excursion",
                QString("The vehicle reached %1 deg of lean.").arg(maxLean, 0, 'f', 0),
                QString("max lean %1 deg").arg(maxLean, 0, 'f', 1), { "Attitude Control", "Motor", "EKF" },
                "Check whether the controller commanded that lean or lost the vehicle - compare with the "
                "setpoint tracking in section 21.");
  }
  addChart(section, "Attitude", "deg", { seriesFrom("roll", roll), seriesFrom("pitch", pitch) });
  addMatrix(section, "Attitude", "roll / pitch estimate", "maximum lean angle", "threshold 60 / 80 deg",
            "Attitude Control, Motor", "Attitude excursion", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = QString("Peak lean %1 deg.").arg(maxLean, 0, 'f', 1);
}

void analyzeAngularRate(Context& ctx, Section& section)
{
  const Signal rollRate = ctx.signal({ { "vehicle_angular_velocity", "/xyz.00", kRadToDeg }, { "RATE", "/R", 1.0 } });
  const Signal pitchRate = ctx.signal({ { "vehicle_angular_velocity", "/xyz.01", kRadToDeg }, { "RATE", "/P", 1.0 } });
  const Signal yawRate = ctx.signal({ { "vehicle_angular_velocity", "/xyz.02", kRadToDeg }, { "RATE", "/Y", 1.0 } });
  noteSource(section, rollRate);
  noteSource(section, pitchRate);
  noteSource(section, yawRate);
  if (!rollRate.valid())
  {
    section.summary = "No body-rate topic in this log.";
    return;
  }

  const Stats rollStats = statsOf(ctx.inFlight(rollRate));
  const Stats pitchStats = statsOf(ctx.inFlight(pitchRate));
  const Stats yawStats = statsOf(ctx.inFlight(yawRate));
  addMetric(section, "Roll rate (peak)", std::max(std::abs(rollStats.min), std::abs(rollStats.max)), 1, "deg/s");
  addMetric(section, "Pitch rate (peak)", std::max(std::abs(pitchStats.min), std::abs(pitchStats.max)), 1, "deg/s");
  addMetric(section, "Yaw rate (peak)", std::max(std::abs(yawStats.min), std::abs(yawStats.max)), 1, "deg/s");
  addMetric(section, "Roll rate RMS", rollStats.rms, 1, "deg/s");
  addChart(section, "Body rates", "deg/s",
            { seriesFrom("roll rate", rollRate), seriesFrom("pitch rate", pitchRate),
              seriesFrom("yaw rate", yawRate) });
  section.severity = Severity::Info;
  section.summary = QString("Peak body rates %1 deg/s.")
                        .arg(std::max({ std::abs(rollStats.min), std::abs(rollStats.max), std::abs(pitchStats.min),
                                        std::abs(pitchStats.max) }),
                              0, 'f', 0);
}

// ---------------------------------------------------------------------
// 13-19  sensors
// ---------------------------------------------------------------------

void analyzeImu(Context& ctx, Section& section)
{
  const Signal gyroX = ctx.signal({ { "sensor_combined", "/gyro_rad.00", kRadToDeg }, { "IMU[0]", "/GyrX", kRadToDeg } });
  const Signal accelZ =
      ctx.signal({ { "sensor_combined", "/accelerometer_m_s2.02", 1.0 }, { "IMU[0]", "/AccZ", 1.0 } });
  noteSource(section, gyroX);
  noteSource(section, accelZ);
  if (!gyroX.valid() && !accelZ.valid())
  {
    section.summary = "No IMU topic in this log.";
    return;
  }

  Severity outcome = Severity::Ok;
  if (gyroX.valid())
  {
    const Stats stats = statsOf(ctx.inFlight(gyroX));
    addMetric(section, "Gyro X RMS", stats.rms, 2, "deg/s");
    addMetric(section, "Gyro X peak", std::max(std::abs(stats.min), std::abs(stats.max)), 1, "deg/s");
  }
  if (accelZ.valid())
  {
    const std::vector<double> inFlight = ctx.inFlight(accelZ);
    const Stats stats = statsOf(inFlight);
    addMetric(section, "Accel Z mean", stats.mean, 2, "m/s2", "should sit near -9.8 in level flight");
    addMetric(section, "Accel Z spread", stats.max - stats.min, 1, "m/s2");
  }

  // Clipping is the unambiguous failure: the sensor ran out of range.
  const Signal clip = ctx.signal({ { "VIBE[0]", "/Clip", 1.0 }, { "vehicle_imu_status", "/accel_clipping.00", 1.0 } });
  noteSource(section, clip);
  if (clip.valid())
  {
    const Stats stats = statsOf(clip.v);
    const double events = stats.max - stats.min;  // the counter is cumulative
    addMetric(section, "Accelerometer clipping events", events, 0);
    const Severity clipOutcome = gradeAbove(events, 1.0, 100.0);
    outcome = worse(outcome, clipOutcome);
    if (clipOutcome != Severity::Ok)
    {
      addFinding(section, clipOutcome, "Accelerometer clipping",
                  QString("%1 clipping events - the accelerometer hit its measurement range.").arg(events, 0, 'f', 0),
                  QString("%1 clip events on %2").arg(events, 0, 'f', 0).arg(clip.source), { "Vibration", "EKF" },
                  "Clipped samples are unrecoverable data loss for the estimator. Improve the flight "
                  "controller's vibration isolation before the next flight.");
    }
  }
  addMatrix(section, "IMU", "gyro / accel", "RMS, clipping count", "threshold", "EKF, Vibration",
            "IMU saturation", outcome);
  section.severity = worse(section.severity, outcome);
  if (section.summary.isEmpty())
  {
    section.summary = "IMU statistics over the flight window.";
  }
}

// One spectrum per IMU axis, each on its own chart: six axes on one set
// of shared scales would hide the small ones, and the whole point is to
// see which axis carries which tone.
Severity analyseVibrationSpectra(Context& ctx, Section& section)
{
  struct Channel
  {
    const char* label;
    SignalRef px4;
    SignalRef dataflash;
    const char* unit;
    double warn;
    double critical;
  };

  // Peak-amplitude limits are per tone, not overall level: a single
  // sinusoid this big is either an unbalanced prop or a resonance, both of
  // which the estimator sees as noise long before the total vibration
  // metric moves.
  const Channel channels[] = {
    { "Accel X", { "sensor_combined", "/accelerometer_m_s2.00", 1.0 }, { "IMU[0]", "/AccX", 1.0 }, "m/s2", 3.0, 8.0 },
    { "Accel Y", { "sensor_combined", "/accelerometer_m_s2.01", 1.0 }, { "IMU[0]", "/AccY", 1.0 }, "m/s2", 3.0, 8.0 },
    { "Accel Z", { "sensor_combined", "/accelerometer_m_s2.02", 1.0 }, { "IMU[0]", "/AccZ", 1.0 }, "m/s2", 3.0, 8.0 },
    { "Gyro X", { "sensor_combined", "/gyro_rad.00", kRadToDeg }, { "IMU[0]", "/GyrX", kRadToDeg }, "deg/s", 20.0, 50.0 },
    { "Gyro Y", { "sensor_combined", "/gyro_rad.01", kRadToDeg }, { "IMU[0]", "/GyrY", kRadToDeg }, "deg/s", 20.0, 50.0 },
    { "Gyro Z", { "sensor_combined", "/gyro_rad.02", kRadToDeg }, { "IMU[0]", "/GyrZ", kRadToDeg }, "deg/s", 20.0, 50.0 },
  };

  // Below this the logged IMU stream cannot reach the frequencies that
  // matter, so no spectrum is produced at all.
  constexpr double kMinSpectrumRate = 100.0;

  Severity outcome = Severity::Ok;
  bool any = false;
  bool nearNyquist = false;
  double slowRate = 0.0;
  double sampleRate = 0.0;
  QString worstLabel;
  double worstFrequency = 0.0;
  double worstRatio = 0.0;
  for (const Channel& channel : channels)
  {
    const Signal raw = ctx.signal({ channel.px4, channel.dataflash });
    if (!raw.valid())
    {
      continue;
    }
    // Keep an FFT within a continuous flight, never interpolate across landings.
    FlightInterval longest{0, 0, false};
    for (const auto& flight : ctx.flights())
    {
      if (flight.end - flight.start > longest.end - longest.start) longest = flight;
    }
    const Spectrum spectrum = computeSpectrum(raw, longest.start, longest.end);
    if (!spectrum.valid())
    {
      continue;
    }
    // Airframe vibration lives between the motor rate and its blade
    // harmonics - tens to hundreds of hertz. A stream logged too slowly
    // to reach that band cannot answer the question, and a spectrum of it
    // would only invite the wrong notch filter. ArduPilot's own FFT/ISBH
    // logging is the route to a real spectrum there.
    if (spectrum.sampleRate < kMinSpectrumRate)
    {
      slowRate = spectrum.sampleRate;
      continue;
    }
    noteSource(section, raw);
    any = true;
    sampleRate = spectrum.sampleRate;

    ChartSeries series;
    series.name = channel.label;
    series.x = spectrum.frequency;
    series.y = spectrum.amplitude;
    addChart(section, QString("%1 spectrum").arg(channel.label), channel.unit, { series }, {}, "frequency (Hz)");

    addMetric(section, QString("%1 peak frequency").arg(channel.label), spectrum.peakFrequency, 1, "Hz",
              "strongest tone above 3 Hz");
    addMetric(section, QString("%1 peak amplitude").arg(channel.label), spectrum.peakAmplitude, 2, channel.unit);

    // How far the tone stands above the broadband floor. A peak only
    // slightly above it is noise; one many times above it is a source.
    const double ratio = spectrum.noiseFloor > 0.0 ? spectrum.peakAmplitude / spectrum.noiseFloor : 0.0;
    if (ratio > worstRatio)
    {
      worstRatio = ratio;
      worstLabel = channel.label;
      worstFrequency = spectrum.peakFrequency;
    }

    // A peak jammed against the top of the band is usually not really
    // there: the logged stream is decimated, so anything faster than half
    // its rate folds back down into it. Worth reporting, not worth
    // naming a frequency for.
    const bool foldedDown = spectrum.peakFrequency > 0.45 * spectrum.sampleRate;
    nearNyquist = nearNyquist || foldedDown;

    const Severity peakOutcome = gradeAbove(spectrum.peakAmplitude, channel.warn, channel.critical);
    if (peakOutcome != Severity::Ok && ratio > 4.0)
    {
      outcome = worse(outcome, peakOutcome);
      addFinding(section, peakOutcome, "Vibration resonance",
                  QString("%1 carries a %2 Hz tone of %3 %4.")
                      .arg(channel.label)
                      .arg(spectrum.peakFrequency, 0, 'f', 1)
                      .arg(spectrum.peakAmplitude, 0, 'f', 2)
                      .arg(channel.unit),
                  QString("peak %1 %2 at %3 Hz, %4x the broadband floor (%5 %2)")
                      .arg(spectrum.peakAmplitude, 0, 'f', 2)
                      .arg(channel.unit)
                      .arg(spectrum.peakFrequency, 0, 'f', 1)
                      .arg(ratio, 0, 'f', 1)
                      .arg(spectrum.noiseFloor, 0, 'f', 3),
                  { "IMU", "Motor", "Airframe", "EKF" },
                  QString(foldedDown ? "This peak sits at the top of the logged band, so the real vibration is "
                                        "probably faster than it and has aliased down - log the raw IMU at a "
                                        "higher rate before tuning a filter to this frequency. "
                                      : "") +
                  "Divide the tone by the number of blades to get the rotation rate it implies: at the "
                  "motor rate it is prop or motor balance, at a blade harmonic it is the propellers, and a "
                  "frequency that does not move with throttle is the frame or the mount resonating. Set the "
                  "notch filter to whichever it turns out to be rather than filtering blind.");
    }
  }

  if (!any)
  {
    if (slowRate > 0.0)
    {
      addText(section, "Spectrum", QString("not computed - the IMU is logged at %1 Hz, which only reaches %2 Hz "
                                            "and cannot show the frequencies airframe vibration lives at")
                                        .arg(slowRate, 0, 'f', 0)
                                        .arg(slowRate / 2.0, 0, 'f', 0));
    }
    return Severity::NoData;
  }

  addText(section, "Spectrum sample rate", QString("%1 Hz (usable to %2 Hz)")
                                                .arg(sampleRate, 0, 'f', 0)
                                                .arg(sampleRate / 2.0, 0, 'f', 0),
          "Welch spectrum, 1024-point Hann segments averaged over the flight");
  if (nearNyquist)
  {
    addText(section, "Spectrum caveat",
            QString("The strongest tones sit close to %1 Hz, the highest frequency this log can represent. "
                    "Vibration faster than that folds down into the band, so the peak frequency is a lower "
                    "bound rather than the source's real frequency.")
                .arg(sampleRate / 2.0, 0, 'f', 0));
  }
  if (!worstLabel.isEmpty())
  {
    addText(section, "Strongest tone",
            QString("%1 at %2 Hz, %3x the broadband floor")
                .arg(worstLabel)
                .arg(worstFrequency, 0, 'f', 1)
                .arg(worstRatio, 0, 'f', 1));
  }
  addMatrix(section, "IMU spectrum", "raw accelerometer and gyro samples",
            "per-axis amplitude spectrum, peak tone and its margin over the noise floor",
            "peak 3 / 8 m/s2, 20 / 50 deg/s, 4x floor", "IMU, Motor, Airframe, EKF", "Vibration resonance",
            outcome);
  return outcome;
}

void analyzeVibration(Context& ctx, Section& section)
{
  const Signal x = ctx.signal({ { "VIBE[0]", "/VibeX", 1.0 }, { "estimator_status", "/vibe.00", 1.0 } });
  const Signal y = ctx.signal({ { "VIBE[0]", "/VibeY", 1.0 }, { "estimator_status", "/vibe.01", 1.0 } });
  const Signal z = ctx.signal({ { "VIBE[0]", "/VibeZ", 1.0 }, { "estimator_status", "/vibe.02", 1.0 } });
  const Signal metric =
      ctx.signal({ { "vehicle_imu_status", "/accel_vibration_metric", 1.0 } });
  noteSource(section, x);
  noteSource(section, y);
  noteSource(section, z);
  noteSource(section, metric);

  if (!x.valid() && !metric.valid())
  {
    section.summary = "No vibration topic in this log.";
    return;
  }

  Severity outcome = Severity::Ok;
  QString evidence;

  if (x.valid() && y.valid() && z.valid())
  {
    // ArduPilot's own guidance: below 30 m/s/s is healthy, above 60 the
    // estimator is in trouble. The vertical axis is the one that matters.
    const Stats xs = statsOf(ctx.inFlight(x));
    const Stats ys = statsOf(ctx.inFlight(y));
    const Stats zs = statsOf(ctx.inFlight(z));
    addMetric(section, "Vibe X (mean)", xs.mean, 2, "m/s2");
    addMetric(section, "Vibe Y (mean)", ys.mean, 2, "m/s2");
    addMetric(section, "Vibe Z (mean)", zs.mean, 2, "m/s2");
    addMetric(section, "Vibe Z (95th pct)", percentile(ctx.inFlight(z), 0.95), 2, "m/s2");
    const double worstAxis = std::max({ xs.mean, ys.mean, zs.mean });
    evidence = QString("worst axis mean %1 m/s2, Z 95th pct %2 m/s2")
                    .arg(worstAxis, 0, 'f', 2)
                    .arg(percentile(ctx.inFlight(z), 0.95), 0, 'f', 2);
    outcome = gradeAbove(worstAxis, 30.0, 60.0);
  }
  else if (metric.valid())
  {
    const Stats stats = statsOf(ctx.inFlight(metric));
    addMetric(section, "Accel vibration metric (mean)", stats.mean, 2, "m/s2");
    addMetric(section, "Accel vibration metric (max)", stats.max, 2, "m/s2");
    evidence = QString("vibration metric mean %1, max %2").arg(stats.mean, 0, 'f', 2).arg(stats.max, 0, 'f', 2);
    outcome = gradeAbove(stats.mean, 30.0, 60.0);
  }

  if (outcome != Severity::Ok)
  {
    addFinding(section, outcome, "Excessive vibration",
                "Airframe vibration is above the level the estimator tolerates.", evidence,
                { "IMU", "EKF", "Motor" },
                "Balance the propellers and motors, check for a cracked arm or loose flight-controller "
                "mount, and re-check with the same flight profile.");
  }
  addChart(section, "Vibration", "m/s2",
            { seriesFrom("X", x), seriesFrom("Y", y), seriesFrom("Z", z), seriesFrom("metric", metric) },
            { 30.0, 60.0 });
  addMatrix(section, "IMU / airframe", "accel vibration levels", "per-axis mean and 95th percentile",
            "threshold 30 / 60 m/s2", "EKF, IMU, Motor", "Excessive vibration", outcome);

  outcome = worse(outcome, analyseVibrationSpectra(ctx, section));
  section.severity = worse(section.severity, outcome);
  section.summary = evidence;
}

void analyzeCompass(Context& ctx, Section& section)
{
  // PX4 logs Gauss, ArduPilot milligauss; normalise to milligauss.
  const Signal x = ctx.signal({ { "MAG[0]", "/MagX", 1.0 }, { "vehicle_magnetometer", "/magnetometer_ga.00", 1000.0 } });
  const Signal y = ctx.signal({ { "MAG[0]", "/MagY", 1.0 }, { "vehicle_magnetometer", "/magnetometer_ga.01", 1000.0 } });
  const Signal z = ctx.signal({ { "MAG[0]", "/MagZ", 1.0 }, { "vehicle_magnetometer", "/magnetometer_ga.02", 1000.0 } });
  noteSource(section, x);
  if (!x.valid() || !y.valid() || !z.valid())
  {
    section.summary = "No magnetometer topic in this log.";
    return;
  }

  std::vector<double> magnitude;
  const size_t count = std::min({ x.v.size(), y.v.size(), z.v.size() });
  magnitude.reserve(count);
  for (size_t i = 0; i < count; ++i)
  {
    magnitude.push_back(std::sqrt(x.v[i] * x.v[i] + y.v[i] * y.v[i] + z.v[i] * z.v[i]));
  }
  Signal field;
  field.t.assign(x.t.begin(), x.t.begin() + count);
  field.v = magnitude;
  const Stats stats = statsOf(ctx.inFlight(field));
  addMetric(section, "Field magnitude (mean)", stats.mean, 0, "mGauss");
  addMetric(section, "Field magnitude (spread)", stats.max - stats.min, 0, "mGauss");

  // Keep the full record for visual comparison with the airborne statistics.
  addChart(section, "Magnetic field magnitude", "mGauss", { seriesFrom("|B|", field) });

  if (!stats.valid() || stats.mean <= 1.0)
  {
    section.summary = "No valid magnetic field magnitude for relative variation.";
    return;
  }
  const double variation = 100.0 * (stats.max - stats.min) / stats.mean;
  addMetric(section, "Magnitude variation", variation, 1, "%", "relative to the mean field");
  const Severity outcome = gradeAbove(variation, 30.0, 60.0);
  if (outcome != Severity::Ok)
  {
    addFinding(section, outcome, "Magnetic field variation",
                QString("The measured field magnitude varied by %1% over the flight.").arg(variation, 0, 'f', 0),
                QString("mean %1 mGauss, spread %2 mGauss, limits 30 / 60%").arg(stats.mean, 0, 'f', 0).arg(stats.max - stats.min, 0, 'f', 0),
                { "EKF", "Yaw", "Power System" },
                "Compare field magnitude with current, heading and EKF innovations to check for interference.");
  }
  addMatrix(section, "Compass", "magnetometer XYZ", "field magnitude variation", "threshold 30 / 60 %",
            "EKF, Yaw", "Magnetic field variation", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = QString("Field %1 mGauss, varying %2%.").arg(stats.mean, 0, 'f', 0).arg(variation, 0, 'f', 0);
}

void analyzeBarometer(Context& ctx, Section& section)
{
  const Signal alt = ctx.signal({ { "BARO[0]", "/Alt", 1.0 }, { "vehicle_air_data", "/baro_alt_meter", 1.0 } });
  const Signal temp = ctx.signal({ { "BARO[0]", "/Temp", 1.0 }, { "vehicle_air_data", "/baro_temp_celcius", 1.0 } });
  noteSource(section, alt);
  noteSource(section, temp);
  if (!alt.valid())
  {
    section.summary = "No barometer topic in this log.";
    return;
  }

  const Stats altStats = statsOf(ctx.inFlight(alt));
  addMetric(section, "Barometric altitude range", altStats.max - altStats.min, 1, "m");
  addChart(section, "Barometric altitude", "m", { seriesFrom("altitude", alt) });
  if (temp.valid())
  {
    const Stats tempStats = statsOf(temp.v);
    addMetric(section, "Sensor temperature", tempStats.mean, 1, "degC");
    addMetric(section, "Temperature rise", tempStats.max - tempStats.min, 1, "degC");
    // A baro that heats up during the flight drifts, and the drift looks
    // like altitude.
    // Flight controllers with a heated IMU deck warm the barometer with
    // them, so the limits allow for a normal warm-up.
    const Severity outcome = gradeAbove(tempStats.max - tempStats.min, 25.0, 40.0);
    if (outcome != Severity::Ok)
    {
      addFinding(section, outcome, "Barometer temperature drift",
                  QString("The barometer warmed by %1 degC during the flight.").arg(tempStats.max - tempStats.min, 0, 'f', 1),
                  QString("temperature %1 to %2 degC").arg(tempStats.min, 0, 'f', 1).arg(tempStats.max, 0, 'f', 1),
                  { "Altitude", "EKF" },
                  "Shield the barometer from airflow and direct sun; temperature drift shows up directly "
                  "as altitude drift.");
    }
    addMatrix(section, "Barometer", "pressure altitude, sensor temperature", "temperature rise",
              "threshold 25 / 40 degC", "Altitude, EKF", "Barometer drift", outcome);
    section.severity = worse(section.severity, outcome);
  }
  section.summary = QString("Altitude band %1 m.").arg(altStats.max - altStats.min, 0, 'f', 1);
}

void analyzeAirspeed(Context& ctx, Section& section)
{
  const Signal airspeed = ctx.signal({ { "ARSP", "/Airspeed", 1.0 }, { "airspeed", "/true_airspeed_m_s", 1.0 } });
  noteSource(section, airspeed);
  if (!airspeed.valid())
  {
    section.summary = "No airspeed sensor in this log (expected on a multirotor).";
    return;
  }
  const Stats stats = statsOf(ctx.inFlight(airspeed));
  addMetric(section, "Airspeed (mean)", stats.mean, 1, "m/s");
  addMetric(section, "Airspeed (max)", stats.max, 1, "m/s");
  section.severity = Severity::Info;
  section.summary = QString("Mean %1 m/s.").arg(stats.mean, 0, 'f', 1);
}

void analyzeRangefinder(Context& ctx, Section& section)
{
  const Signal range = ctx.signal({ { "RFND[0]", "/Dist", 1.0 }, { "RFND", "/Dist", 1.0 },
                                    { "distance_sensor", "/current_distance", 1.0 } });
  noteSource(section, range);
  if (!range.valid())
  {
    section.summary = "No rangefinder in this log.";
    return;
  }
  const Stats stats = statsOf(ctx.inFlight(range));
  addMetric(section, "Range (min)", stats.min, 2, "m");
  addMetric(section, "Range (max)", stats.max, 2, "m");
  section.severity = Severity::Info;
  section.summary = QString("Reported %1 to %2 m.").arg(stats.min, 0, 'f', 2).arg(stats.max, 0, 'f', 2);
}

void analyzeOpticalFlow(Context& ctx, Section& section)
{
  const Signal quality = ctx.signal({ { "OF", "/Qual", 1.0 }, { "optical_flow", "/quality", 1.0 } });
  noteSource(section, quality);
  if (!quality.valid())
  {
    section.summary = "No optical flow sensor in this log.";
    return;
  }
  const Stats stats = statsOf(ctx.inFlight(quality));
  addMetric(section, "Flow quality (mean)", stats.mean, 0);
  const Severity outcome = gradeBelow(stats.mean, 100.0, 50.0);
  if (outcome != Severity::Ok)
  {
    addFinding(section, outcome, "Weak optical flow",
                QString("Mean flow quality %1.").arg(stats.mean, 0, 'f', 0),
                QString("mean quality %1").arg(stats.mean, 0, 'f', 0), { "EKF", "Position" },
                "Optical flow needs texture and light; check the lens and the surface being flown over.");
  }
  addMatrix(section, "Optical flow", "flow quality", "mean quality", "threshold 100 / 50", "EKF, Position",
            "Weak optical flow", outcome);
  section.severity = worse(section.severity, outcome);
}

// ---------------------------------------------------------------------
// 20-24  estimation and control
// ---------------------------------------------------------------------

void analyzeEkf(Context& ctx, Section& section)
{
  struct Ratio
  {
    const char* label;
    SignalRef dataflash;
    SignalRef ulog;
  };
  // Innovation test ratios: the filter's own measure of how well each
  // sensor agrees with its prediction. 1.0 is the rejection threshold.
  static const Ratio kRatios[] = {
    { "Velocity", { "XKF4[0]", "/SV", 1.0 }, { "estimator_status", "/vel_test_ratio", 1.0 } },
    { "Position", { "XKF4[0]", "/SP", 1.0 }, { "estimator_status", "/pos_test_ratio", 1.0 } },
    { "Height", { "XKF4[0]", "/SH", 1.0 }, { "estimator_status", "/hgt_test_ratio", 1.0 } },
    { "Magnetometer", { "XKF4[0]", "/SM", 1.0 }, { "estimator_status", "/mag_test_ratio", 1.0 } },
  };

  Severity outcome = Severity::Ok;
  QStringList evidence;
  QVector<ChartSeries> chartSeries;
  bool any = false;
  for (const Ratio& ratio : kRatios)
  {
    const Signal signal = ctx.signal({ ratio.dataflash, ratio.ulog });
    if (!signal.valid())
    {
      continue;
    }
    any = true;
    noteSource(section, signal);
    const std::vector<double> inFlight = ctx.inFlight(signal);
    const Stats stats = statsOf(inFlight);
    const double p95 = percentile(inFlight, 0.95);
    addMetric(section, QString("%1 test ratio (mean)").arg(ratio.label), stats.mean, 3);
    addMetric(section, QString("%1 test ratio (95th pct)").arg(ratio.label), p95, 3);

    // Sustained ratios near 1.0 mean the filter is about to start
    // rejecting that sensor.
    chartSeries.append(seriesFrom(QString(ratio.label).toLower(), signal));
    const Severity ratioOutcome = gradeAbove(p95, 0.5, 1.0);
    outcome = worse(outcome, ratioOutcome);
    if (ratioOutcome != Severity::Ok)
    {
      evidence << QString("%1 95th pct %2").arg(ratio.label).arg(p95, 0, 'f', 2);
      addFinding(section, ratioOutcome, "Estimation anomaly",
                  QString("The %1 innovation test ratio reached %2 (1.0 is rejection).")
                      .arg(QString(ratio.label).toLower())
                      .arg(p95, 0, 'f', 2),
                  QString("%1 test ratio: mean %2, 95th pct %3")
                      .arg(ratio.label)
                      .arg(stats.mean, 0, 'f', 3)
                      .arg(p95, 0, 'f', 3),
                  { "GPS", "IMU", "Vibration" },
                  "Work back to the aiding sensor: check GPS quality and vibration first, since both "
                  "inflate innovations before the filter rejects anything.");
    }
  }

  if (!any)
  {
    section.summary = "No estimator status topic in this log.";
    return;
  }
  // 1.0 is where the filter starts rejecting a measurement outright.
  addChart(section, "EKF innovation test ratios", "ratio", chartSeries, { 1.0 });

  // --- health, beyond the innovations themselves --------------------

  // Consistency: how much of the flight the filter spent actually
  // rejecting a measurement rather than merely straining.
  {
    const Signal worst = ctx.signal({ { "XKF4[0]", "/SV", 1.0 }, { "estimator_status", "/vel_test_ratio", 1.0 } });
    const std::vector<double> inFlight = ctx.inFlight(worst);
    size_t rejected = 0;
    for (double v : inFlight)
    {
      if (v >= 1.0)
      {
        ++rejected;
      }
    }
    const double share = inFlight.empty() ? 0.0 : 100.0 * static_cast<double>(rejected) / static_cast<double>(inFlight.size());
    addMetric(section, "Innovations above the rejection limit", share, 2, "%");
    const Severity consistency = gradeAbove(share, 1.0, 10.0);
    outcome = worse(outcome, consistency);
    if (consistency != Severity::Ok)
    {
      addFinding(section, consistency, "Estimation anomaly",
                  QString("The filter was rejecting velocity measurements for %1% of the flight.")
                      .arg(share, 0, 'f', 2),
                  QString("%1% of in-flight samples with a test ratio at or above 1.0").arg(share, 0, 'f', 2),
                  { "GPS", "IMU", "Vibration" },
                  "A filter that rejects its aiding source is dead-reckoning through those moments; find "
                  "the sensor at fault before trusting the position estimate.");
    }
  }

  // Covariance: the filter's own stated accuracy. PX4 logs it directly;
  // ArduPilot does not, so this is one of the places the two formats do
  // not carry the same information.
  {
    const Signal horizontal = ctx.signal({ { "estimator_status", "/pos_horiz_accuracy", 1.0 } });
    const Signal vertical = ctx.signal({ { "estimator_status", "/pos_vert_accuracy", 1.0 } });
    if (horizontal.valid())
    {
      noteSource(section, horizontal);
      const Stats stats = statsOf(ctx.inFlight(horizontal));
      addMetric(section, "Horizontal position accuracy (mean)", stats.mean, 2, "m", "the filter's own estimate");
      addMetric(section, "Horizontal position accuracy (worst)", stats.max, 2, "m");
      if (vertical.valid())
      {
        addMetric(section, "Vertical position accuracy (worst)", statsOf(ctx.inFlight(vertical)).max, 2, "m");
      }
      const Severity covariance = gradeAbove(stats.max, 5.0, 15.0);
      outcome = worse(outcome, covariance);
      if (covariance != Severity::Ok)
      {
        addFinding(section, covariance, "Estimator confidence degraded",
                    QString("The filter's own horizontal accuracy fell to %1 m.").arg(stats.max, 0, 'f', 1),
                    QString("worst %1 m, mean %2 m").arg(stats.max, 0, 'f', 2).arg(stats.mean, 0, 'f', 2),
                    { "GPS", "Position" },
                    "Growing covariance means the filter is losing confidence in its own position - check "
                    "what its aiding sensors were doing at that point.");
      }
    }
  }

  // Lane switching: the autopilot moving to a different EKF instance is
  // its own verdict on the one it left.
  {
    const Signal lane = ctx.signal({ { "estimator_selector_status", "/instance_changed_count", 1.0 },
                                      { "XKF4[0]", "/PI", 1.0 } });
    if (lane.valid())
    {
      noteSource(section, lane);
      int switches = 0;
      if (lane.source.contains("instance_changed_count"))
      {
        const Stats stats = statsOf(lane.v);
        switches = static_cast<int>(stats.max - stats.min);  // a running counter
      }
      else
      {
        for (size_t i = 1; i < lane.v.size(); ++i)  // the primary core's index
        {
          if (lane.v[i] != lane.v[i - 1])
          {
            ++switches;
          }
        }
      }
      addMetric(section, "EKF lane switches", switches, 0);
      const Severity laneOutcome = gradeAbove(switches, 1.0, 3.0);
      outcome = worse(outcome, laneOutcome);
      if (laneOutcome != Severity::Ok)
      {
        addFinding(section, laneOutcome, "EKF lane switching",
                    QString("The autopilot changed its primary estimator %1 times.").arg(switches),
                    QString("%1 switches on %2").arg(switches).arg(lane.source), { "IMU", "Compass", "GPS" },
                    "Lane changes mean one instance was healthier than another: compare the per-sensor "
                    "instances (IMU, compass) to find which hardware the filter was rejecting.");
      }
    }
  }

  // GPS fusion quality: what the estimator makes of its position aiding.
  {
    const Signal drift = ctx.signal({ { "ekf_gps_drift", "/hpos_drift_rate", 1.0 } });
    const Signal blocked = ctx.signal({ { "ekf_gps_drift", "/blocked", 1.0 } });
    const Signal checks = ctx.signal({ { "XKF4[0]", "/GPS", 1.0 } });
    if (drift.valid())
    {
      noteSource(section, drift);
      const Stats stats = statsOf(drift.v);
      addMetric(section, "GPS horizontal drift rate (worst)", stats.max, 3, "m/s",
                "estimator's own measure of GPS position drift");
      if (blocked.valid())
      {
        const Stats blockedStats = statsOf(blocked.v);
        noteSource(section, blocked);
        addMetric(section, "Drift topic blocked flag", blockedStats.mean * 100.0, 1, "%",
                  QString("%1 samples, whole log. GPS fusion state unverified.").arg(blockedStats.count));
      }
      const Severity fusion = gradeAbove(stats.max, 0.5, 1.0);
      outcome = worse(outcome, fusion);
      if (fusion != Severity::Ok)
      {
        addFinding(section, fusion, "GPS fusion quality",
                    QString("GPS position drifted at up to %1 m/s relative to the filter.").arg(stats.max, 0, 'f', 2),
                    QString("worst drift %1 m/s").arg(stats.max, 0, 'f', 3), { "GPS", "Position" },
                    "Drift at this rate is what triggers the estimator's GPS checks; look at satellite "
                    "count and multipath at that point in the flight.");
      }
    }
    else if (checks.valid())
    {
      noteSource(section, checks);
      size_t failing = 0;
      const auto airborneChecks = ctx.inFlight(checks);
      for (double v : airborneChecks)
      {
        if (v != 0.0)  // a bitmask of the GPS checks currently failing
        {
          ++failing;
        }
      }
      const double share = airborneChecks.empty() ? 0.0 : 100.0 * static_cast<double>(failing) / static_cast<double>(airborneChecks.size());
      addMetric(section, "GPS checks failing", share, 1, "%", "share of the flight with a failing EKF GPS check");
      const Severity fusion = gradeAbove(share, 5.0, 25.0);
      outcome = worse(outcome, fusion);
      if (fusion != Severity::Ok)
      {
        addFinding(section, fusion, "GPS fusion quality",
                    QString("An EKF GPS check was failing for %1% of the flight.").arg(share, 0, 'f', 1),
                    QString("%1% of samples with a non-zero GPS check mask").arg(share, 0, 'f', 1),
                    { "GPS", "Position" },
                    "The estimator was not fully trusting GPS; check satellite count, HDOP and the "
                    "receiver's mounting.");
      }
    }
  }

  addText(section, "Estimator health",
          outcome == Severity::Ok
              ? QString("Within evaluated limits")
              : (outcome == Severity::Critical ? QString("Unreliable") : QString("Degraded")));
  addMatrix(section, "EKF", "innovation test ratios", "95th percentile per sensor", "threshold 0.5 / 1.0",
            "GPS, IMU, Vibration", "Estimation anomaly", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = evidence.isEmpty() ? "No exceedance detected in the evaluated innovation statistics."
                                        : evidence.join(", ");
}

namespace
{
// A loop's verdict, in the terms an engineer would write in a report.
QString controlVerdict(Severity severity)
{
  switch (severity)
  {
    case Severity::Ok: return "Good";
    case Severity::Warning: return "Marginal";
    case Severity::Critical: return "Insufficient";
    default: return "Not assessed";
  }
}

// The metrics every control loop gets, beyond the tracking error itself.
void addControlMetrics(Section& section, const QString& prefix, const TrackingStats& stats, const QString& unit)
{
  addMetric(section, prefix + " tracking RMSE", stats.rmse, 2, unit, QString("%1 paired samples").arg(stats.paired));
  addMetric(section, prefix + " peak error", stats.peak, 1, unit, QString("at %1 s").arg(stats.peakTime, 0, 'f', 3));
  addMetric(section, prefix + " response lag", stats.lagSec * 1000.0, 0, "ms",
            "cross-correlation of response against command");
  addMetric(section, prefix + " oscillation frequency", stats.oscillationHz, 2, "Hz",
            "estimated from mean crossings, not a spectral peak");
  addMetric(section, prefix + " oscillation amplitude", stats.oscillationAmplitude, 2, unit);
  if (stats.steps > 0)
  {
    addMetric(section, prefix + " overshoot", stats.overshootPercent, 0, "%",
              QString("median over %1 setpoint steps").arg(stats.steps));
  }
}

// Oscillation, overshoot and lag each get their own judgement, because
// they point at different things: ringing is usually too much gain, lag
// too little authority or too much filtering.
Severity gradeControlBehaviour(Section& section, const QString& loop, const TrackingStats& stats,
                                double oscillationLimit, const QString& unit)
{
  Severity outcome = Severity::Ok;

  // Sustained ringing: frequent crossings with real amplitude behind them.
  if (stats.oscillationHz > 1.0 && stats.oscillationAmplitude > oscillationLimit)
  {
    const Severity severity =
        stats.oscillationAmplitude > oscillationLimit * 2.0 ? Severity::Critical : Severity::Warning;
    outcome = worse(outcome, severity);
    addFinding(section, severity, "Control oscillation",
                QString("The %1 error has a zero-crossing estimate of %2 Hz and %3 %4 RMS variation.")
                    .arg(loop)
                    .arg(stats.oscillationHz, 0, 'f', 1)
                    .arg(stats.oscillationAmplitude, 0, 'f', 2)
                    .arg(unit),
                QString("%1 Hz, amplitude %2 %3, limit %4")
                    .arg(stats.oscillationHz, 0, 'f', 2)
                    .arg(stats.oscillationAmplitude, 0, 'f', 2)
                    .arg(unit)
                    .arg(oscillationLimit, 0, 'f', 2),
                { "Motor", "Vibration", "PID tuning" },
                "Review steady-command intervals and compare the error spectrum with vibration before attributing a cause.");
  }

  // Overshoot on a step: too much gain, or an integrator winding up.
  if (stats.steps >= 3 && stats.overshootPercent > 25.0)
  {
    const Severity severity = stats.overshootPercent > 50.0 ? Severity::Warning : Severity::Info;
    outcome = worse(outcome, severity);
    addFinding(section, severity, "Control overshoot",
                QString("The %1 loop overshoots a step command by %2% (median).")
                    .arg(loop)
                    .arg(stats.overshootPercent, 0, 'f', 0),
                QString("%1% median overshoot over %2 steps").arg(stats.overshootPercent, 0, 'f', 0).arg(stats.steps),
                { "PID tuning" },
                "Check the detected steps for steady commands and repeatability across flights.");
  }

  // Lag: the response arriving late is a margin problem, not a gain one.
  if (stats.lagSec > 0.12)
  {
    const Severity severity = stats.lagSec > 0.25 ? Severity::Warning : Severity::Info;
    outcome = worse(outcome, severity);
    addFinding(section, severity, "Control lag",
                QString("The %1 loop answers its command %2 ms late.").arg(loop).arg(stats.lagSec * 1000.0, 0, 'f', 0),
                QString("best correlation at %1 ms").arg(stats.lagSec * 1000.0, 0, 'f', 0),
                { "Motor", "ESC", "Filtering" },
                "Review clock alignment, actuator response and filtering against command history.");
  }
  return outcome;
}
}  // namespace

void analyzeAttitudeControl(Context& ctx, Section& section)
{
  const Signal roll = ctx.signal({ { "vehicle_attitude", "/q_euler/roll_deg", 1.0 }, { "ATT", "/Roll", 1.0 } });
  const Signal rollSp =
      ctx.signal({ { "vehicle_attitude_setpoint", "/roll_body", kRadToDeg }, { "ATT", "/DesRoll", 1.0 } });
  const Signal pitch = ctx.signal({ { "vehicle_attitude", "/q_euler/pitch_deg", 1.0 }, { "ATT", "/Pitch", 1.0 } });
  const Signal pitchSp =
      ctx.signal({ { "vehicle_attitude_setpoint", "/pitch_body", kRadToDeg }, { "ATT", "/DesPitch", 1.0 } });
  noteSource(section, rollSp);
  noteSource(section, pitchSp);

  const TrackingStats rollStats = analyseTracking(roll, rollSp, ctx, false, 5.0);
  const TrackingStats pitchStats = analyseTracking(pitch, pitchSp, ctx, false, 5.0);
  if (!rollStats.valid && !pitchStats.valid)
  {
    section.summary = "No attitude setpoint to compare against.";
    return;
  }

  if (rollStats.valid)
  {
    addControlMetrics(section, "Roll", rollStats, "deg");
  }
  if (pitchStats.valid)
  {
    addControlMetrics(section, "Pitch", pitchStats, "deg");
  }
  addChart(section, "Roll tracking", "deg",
            { seriesFrom("roll", roll), seriesFrom("roll setpoint", rollSp, ChartStyle::Dashed) });
  addChart(section, "Pitch tracking", "deg",
            { seriesFrom("pitch", pitch), seriesFrom("pitch setpoint", pitchSp, ChartStyle::Dashed) });

  const double worstRmse = std::max(rollStats.rmse, pitchStats.rmse);
  Severity outcome = gradeAbove(worstRmse, 5.0, 12.0);
  if (outcome != Severity::Ok)
  {
    addFinding(section, outcome, "Control anomaly",
                QString("The vehicle tracked its attitude setpoint with %1 deg RMS error.").arg(worstRmse, 0, 'f', 1),
                QString("roll RMSE %1 deg (peak %2), pitch RMSE %3 deg (peak %4), limits 5 / 12 deg")
                    .arg(rollStats.rmse, 0, 'f', 2)
                    .arg(rollStats.peak, 0, 'f', 1)
                    .arg(pitchStats.rmse, 0, 'f', 2)
                    .arg(pitchStats.peak, 0, 'f', 1),
                { "Motor", "Rate Control", "Vibration" },
                "Compare peak tracking errors with command steps, rate response and actuator demand.");
  }
  outcome = worse(outcome, gradeControlBehaviour(section, "attitude", rollStats.valid ? rollStats : pitchStats,
                                                  15.0, "deg"));

  addText(section, "Attitude loop assessment", controlVerdict(outcome));
  addMatrix(section, "Attitude", "actual vs setpoint", "RMSE, overshoot, lag, oscillation",
            "tracking 5 / 12 deg, ringing, overshoot, lag", "Motor, Rate Control", "Control anomaly", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = QString("%1: RMSE %2 deg, lag %3 ms, overshoot %4%.")
                        .arg(controlVerdict(outcome))
                        .arg(worstRmse, 0, 'f', 2)
                        .arg(std::max(rollStats.lagSec, pitchStats.lagSec) * 1000.0, 0, 'f', 0)
                        .arg(rollStats.overshootPercent, 0, 'f', 0);
}

void analyzeRateControl(Context& ctx, Section& section)
{
  const Signal roll = ctx.signal({ { "vehicle_angular_velocity", "/xyz.00", kRadToDeg }, { "RATE", "/R", 1.0 } });
  const Signal rollSp = ctx.signal({ { "vehicle_rates_setpoint", "/roll", kRadToDeg }, { "RATE", "/RDes", 1.0 } });
  const Signal pitch = ctx.signal({ { "vehicle_angular_velocity", "/xyz.01", kRadToDeg }, { "RATE", "/P", 1.0 } });
  const Signal pitchSp = ctx.signal({ { "vehicle_rates_setpoint", "/pitch", kRadToDeg }, { "RATE", "/PDes", 1.0 } });
  noteSource(section, rollSp);

  const TrackingStats rollStats = analyseTracking(roll, rollSp, ctx, false, 20.0);
  const TrackingStats pitchStats = analyseTracking(pitch, pitchSp, ctx, false, 20.0);
  if (!rollStats.valid)
  {
    section.summary = "No rate setpoint to compare against.";
    return;
  }

  addControlMetrics(section, "Roll rate", rollStats, "deg/s");
  if (pitchStats.valid)
  {
    addControlMetrics(section, "Pitch rate", pitchStats, "deg/s");
  }
  addChart(section, "Roll rate tracking", "deg/s",
            { seriesFrom("roll rate", roll), seriesFrom("setpoint", rollSp, ChartStyle::Dashed) });

  // Control margin: how much of the loop's authority was left. ArduPilot
  // logs the mixer's demand per axis (-1..1); PX4 the same as actuator
  // controls.
  const Signal rollOut = ctx.signal({ { "RATE", "/ROut", 1.0 }, { "actuator_controls_0", "/control.00", 1.0 } });
  double saturatedShare = 0.0;
  if (rollOut.valid())
  {
    noteSource(section, rollOut);
    const std::vector<double> inFlight = ctx.inFlight(rollOut);
    size_t saturated = 0;
    for (double v : inFlight)
    {
      if (std::abs(v) > 0.95)
      {
        ++saturated;
      }
    }
    saturatedShare = inFlight.empty() ? 0.0 : 100.0 * static_cast<double>(saturated) / static_cast<double>(inFlight.size());
    addMetric(section, "Roll demand at saturation", saturatedShare, 2, "%",
              "share of the flight with the axis demanding full authority");
  }

  Severity outcome = gradeAbove(rollStats.rmse, 15.0, 40.0);
  if (outcome != Severity::Ok)
  {
    addFinding(section, outcome, "Rate control anomaly",
                QString("Roll rate tracking RMS error was %1 deg/s.").arg(rollStats.rmse, 0, 'f', 1),
                QString("RMSE %1 deg/s, peak %2 deg/s, lag %3 ms")
                    .arg(rollStats.rmse, 0, 'f', 2)
                    .arg(rollStats.peak, 0, 'f', 1)
                    .arg(rollStats.lagSec * 1000.0, 0, 'f', 0),
                { "Motor", "Vibration", "Attitude Control", "Battery" },
                "Retune the rate loop only after ruling out the alternatives: vibration corrupting the rate "
                "estimate, motors already saturated, or voltage sag taking away the thrust the loop is "
                "asking for.");
  }
  outcome = worse(outcome, gradeControlBehaviour(section, "rate", rollStats, 8.0, "deg/s"));

  const Severity marginOutcome = gradeAbove(saturatedShare, 2.0, 10.0);
  outcome = worse(outcome, marginOutcome);
  if (marginOutcome != Severity::Ok)
  {
    addFinding(section, marginOutcome, "No control margin",
                QString("The roll axis was demanding full authority for %1% of the flight.")
                    .arg(saturatedShare, 0, 'f', 1),
                QString("%1% of in-flight samples at |demand| > 0.95").arg(saturatedShare, 0, 'f', 2),
                { "Motor", "Battery", "Airframe" },
                "A loop with no margin cannot answer a disturbance. Reduce weight, fit more capable "
                "propulsion, or check whether voltage sag is limiting available thrust.");
  }

  addText(section, "Rate loop assessment", controlVerdict(outcome));
  addMatrix(section, "Rate", "body rate vs setpoint, mixer demand", "RMSE, overshoot, lag, saturation share",
            "tracking 15 / 40 deg/s, margin 2 / 10 %", "Motor, Vibration, Battery", "Rate control anomaly",
            outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = QString("%1: RMSE %2 deg/s, lag %3 ms, crossing estimate %4 Hz.")
                        .arg(controlVerdict(outcome))
                        .arg(rollStats.rmse, 0, 'f', 2)
                        .arg(rollStats.lagSec * 1000.0, 0, 'f', 0)
                        .arg(rollStats.oscillationHz, 0, 'f', 1);
}

void analyzePositionControl(Context& ctx, Section& section)
{
  const Signal alt = ctx.signal({ { "CTUN", "/Alt", 1.0 }, { "vehicle_local_position", "/z", -1.0 } });
  const Signal altSp = ctx.signal({ { "CTUN", "/DAlt", 1.0 }, { "vehicle_local_position_setpoint", "/z", -1.0 } });
  noteSource(section, alt);
  noteSource(section, altSp);

  double rmse = 0.0;
  double peak = 0.0;
  if (!trackingError(alt, altSp, ctx, false, &rmse, &peak))
  {
    section.summary = "No altitude setpoint to compare against.";
    return;
  }
  addMetric(section, "Altitude tracking RMSE", rmse, 2, "m");
  addMetric(section, "Altitude peak error", peak, 2, "m");

  const Severity outcome = gradeAbove(rmse, 1.0, 3.0);
  if (outcome != Severity::Ok)
  {
    addFinding(section, outcome, "Position control anomaly",
                QString("Altitude tracking RMS error was %1 m.").arg(rmse, 0, 'f', 2),
                QString("RMSE %1 m, peak %2 m").arg(rmse, 0, 'f', 2).arg(peak, 0, 'f', 2),
                { "Barometer", "EKF", "Motor" },
                "Check the height source (baro drift, EKF height innovations) before touching the "
                "position gains.");
  }
  addChart(section, "Altitude tracking", "m",
            { seriesFrom("altitude", alt), seriesFrom("setpoint", altSp, ChartStyle::Dashed) });
  addMatrix(section, "Altitude", "altitude vs setpoint", "RMSE", "tracking performance 1 / 3 m",
            "Barometer, EKF", "Position control anomaly", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = QString("Altitude RMSE %1 m.").arg(rmse, 0, 'f', 2);
}

// PX4 logs a NaN on every axis of vehicle_local_position_setpoint it is
// not velocity-controlling that cycle, so the setpoint has to be filtered
// before anything can be compared against it - and the share that
// survives is itself the answer to "was the velocity loop even driving
// this flight".
// Typical spacing between a signal's samples, used to tell "the next
// sample has not arrived yet" from "this signal stopped".
double medianInterval(const Signal& signal)
{
  if (signal.t.size() < 3)
  {
    return 0.0;
  }
  std::vector<double> intervals;
  intervals.reserve(signal.t.size() - 1);
  for (size_t i = 1; i < signal.t.size(); ++i)
  {
    intervals.push_back(signal.t[i] - signal.t[i - 1]);
  }
  return percentile(intervals, 0.5);
}

Signal finiteSamples(const Signal& signal, double* validShare = nullptr)
{
  Signal filtered;
  filtered.source = signal.source;
  for (size_t i = 0; i < signal.v.size(); ++i)
  {
    if (std::isfinite(signal.v[i]))
    {
      filtered.t.push_back(signal.t[i]);
      filtered.v.push_back(signal.v[i]);
    }
  }
  if (validShare)
  {
    *validShare = signal.v.empty()
                      ? 0.0
                      : 100.0 * static_cast<double>(filtered.v.size()) / static_cast<double>(signal.v.size());
  }
  return filtered;
}

void analyzeVelocityControl(Context& ctx, Section& section)
{
  // The measured velocity is the estimator's, the commanded one the
  // controller's. ArduPilot logs both sides of each axis in one message
  // (PSCN/PSCE/PSCD), PX4 in two topics.
  const Signal north = ctx.signal({ { "vehicle_local_position", "/vx", 1.0 }, { "PSCN", "/VN", 1.0 } });
  const Signal east = ctx.signal({ { "vehicle_local_position", "/vy", 1.0 }, { "PSCE", "/VE", 1.0 } });
  const Signal down = ctx.signal({ { "vehicle_local_position", "/vz", 1.0 }, { "PSCD", "/VD", 1.0 } });
  const Signal northSpRaw = ctx.signal({ { "vehicle_local_position_setpoint", "/vx", 1.0 }, { "PSCN", "/TVN", 1.0 } });
  const Signal eastSpRaw = ctx.signal({ { "vehicle_local_position_setpoint", "/vy", 1.0 }, { "PSCE", "/TVE", 1.0 } });
  const Signal downSpRaw = ctx.signal({ { "vehicle_local_position_setpoint", "/vz", 1.0 }, { "PSCD", "/TVD", 1.0 } });
  noteSource(section, north);
  noteSource(section, northSpRaw);
  noteSource(section, eastSpRaw);
  noteSource(section, downSpRaw);

  if (!north.valid() || (!northSpRaw.valid() && !downSpRaw.valid()))
  {
    section.summary = "No velocity setpoint to compare against.";
    return;
  }

  double horizontalShare = 0.0;
  double verticalShare = 0.0;
  const Signal northSp = finiteSamples(northSpRaw, &horizontalShare);
  const Signal eastSp = finiteSamples(eastSpRaw);
  const Signal downSp = finiteSamples(downSpRaw, &verticalShare);

  // Compare only where a command was actually in force: a few sample
  // periods after the last one, the axis is being driven by something
  // else and the old value says nothing about the loop.
  const double horizontalHold = 4.0 * medianInterval(northSp);
  const double verticalHold = 4.0 * medianInterval(downSp);
  const TrackingStats northStats =
      analyseTracking(north, northSpRaw, ctx, false, 1.0, horizontalHold);
  const TrackingStats eastStats =
      analyseTracking(east, eastSpRaw, ctx, false, 1.0, 4.0 * medianInterval(eastSp));
  const TrackingStats downStats =
      analyseTracking(down, downSpRaw, ctx, false, 0.5, verticalHold);
  if (!northStats.valid && !eastStats.valid && !downStats.valid)
  {
    section.summary = "The velocity setpoint carries no commanded axis in this log.";
    return;
  }

  addMetric(section, "Horizontal velocity commanded", horizontalShare, 1, "%",
            "share of setpoint samples carrying a horizontal velocity command");
  addMetric(section, "Vertical velocity commanded", verticalShare, 1, "%",
            "share of setpoint samples carrying a vertical velocity command");

  Severity outcome = Severity::Ok;
  double horizontalRmse = 0.0;
  if (northStats.valid)
  {
    addControlMetrics(section, "North velocity", northStats, "m/s");
  }
  if (eastStats.valid)
  {
    addControlMetrics(section, "East velocity", eastStats, "m/s");
  }
  if (northStats.valid || eastStats.valid)
  {
    // The two axes are independent errors, so their RMS values combine
    // into the RMS of the horizontal error vector.
    horizontalRmse = std::hypot(northStats.rmse, eastStats.rmse);
    addMetric(section, "Horizontal velocity RMSE", horizontalRmse, 2, "m/s",
              "north and east tracking errors combined");

    const Severity horizontalOutcome = gradeAbove(horizontalRmse, 0.5, 1.5);
    outcome = worse(outcome, horizontalOutcome);
    if (horizontalOutcome != Severity::Ok)
    {
      addFinding(section, horizontalOutcome, "Velocity control anomaly",
                  QString("Horizontal velocity tracking RMS error was %1 m/s.").arg(horizontalRmse, 0, 'f', 2),
                  QString("north RMSE %1 m/s (peak %2), east RMSE %3 m/s (peak %4), lag %5 ms, limits 0.5 / 1.5 m/s")
                      .arg(northStats.rmse, 0, 'f', 2)
                      .arg(northStats.peak, 0, 'f', 1)
                      .arg(eastStats.rmse, 0, 'f', 2)
                      .arg(eastStats.peak, 0, 'f', 1)
                      .arg(std::max(northStats.lagSec, eastStats.lagSec) * 1000.0, 0, 'f', 0),
                  { "Position Control", "Attitude Control", "EKF", "Wind" },
                  "Compare velocity innovations with commanded and measured attitude during peak "
                  "horizontal tracking errors.");
    }
  }
  if (downStats.valid)
  {
    addControlMetrics(section, "Vertical velocity", downStats, "m/s");
    const Severity verticalOutcome = gradeAbove(downStats.rmse, 0.4, 1.0);
    outcome = worse(outcome, verticalOutcome);
    if (verticalOutcome != Severity::Ok)
    {
      addFinding(section, verticalOutcome, "Vertical velocity control anomaly",
                  QString("Climb-rate tracking RMS error was %1 m/s.").arg(downStats.rmse, 0, 'f', 2),
                  QString("RMSE %1 m/s, peak %2 m/s, lag %3 ms")
                      .arg(downStats.rmse, 0, 'f', 2)
                      .arg(downStats.peak, 0, 'f', 1)
                      .arg(downStats.lagSec * 1000.0, 0, 'f', 0),
                  { "Motor", "Battery", "Barometer", "EKF" },
                  "A climb rate that will not follow its command is usually thrust, not tuning - check "
                  "motor saturation and voltage sag before the vertical velocity gains.");
    }
  }
  outcome = worse(outcome, gradeControlBehaviour(section, "velocity", northStats.valid ? northStats : downStats, 0.3,
                                                  "m/s"));

  if (northStats.valid)
  {
    addChart(section, "North velocity tracking", "m/s",
              { seriesFrom("vx", north), seriesFrom("setpoint", northSp, ChartStyle::Dashed) });
  }
  if (downStats.valid)
  {
    addChart(section, "Vertical velocity tracking", "m/s",
              { seriesFrom("vz", down), seriesFrom("setpoint", downSp, ChartStyle::Dashed) });
  }

  addText(section, "Velocity loop assessment", controlVerdict(outcome));
  addMatrix(section, "Velocity", "vx / vy / vz vs their setpoints",
            "RMSE, overshoot, lag, oscillation, commanded share",
            "horizontal 0.5 / 1.5 m/s, vertical 0.4 / 1.0 m/s", "Position Control, Attitude Control, EKF",
            "Velocity control anomaly", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = QString("%1: horizontal RMSE %2 m/s, vertical RMSE %3 m/s.")
                        .arg(controlVerdict(outcome))
                        .arg(horizontalRmse, 0, 'f', 2)
                        .arg(downStats.rmse, 0, 'f', 2);
}

// ---------------------------------------------------------------------
// 25-29  propulsion and power
// ---------------------------------------------------------------------

void analyzeMotor(Context& ctx, Section& section)
{
  const QVector<Signal> outputs = motorOutputs(ctx);
  if (outputs.isEmpty())
  {
    section.summary = "No motor output topic in this log.";
    return;
  }
  for (const Signal& out : outputs)
  {
    noteSource(section, out);
  }

  // Imbalance: how far the average output of the most-worked motor sits
  // from the least-worked one. On a trimmed airframe they are equal.
  double lowestMean = 1e9;
  double highestMean = -1e9;
  double overallMax = -1e9;
  for (const Signal& out : outputs)
  {
    const Stats stats = statsOf(ctx.inFlight(out));
    lowestMean = std::min(lowestMean, stats.mean);
    highestMean = std::max(highestMean, stats.mean);
    overallMax = std::max(overallMax, stats.max);
    addMetric(section, out.source + " mean", stats.mean, 0, "us");
  }
  const double imbalance = highestMean - lowestMean;
  addMetric(section, "Output imbalance", imbalance, 0, "us", "highest minus lowest average output");
  addMetric(section, "Motors", static_cast<double>(outputs.size()), 0);

  const Severity imbalanceOutcome = gradeAbove(imbalance, 100.0, 200.0);
  Severity outcome = imbalanceOutcome;

  // Thrust distribution: each motor's average as a share of the output
  // range, and how far it sits from the group. On a trimmed airframe they
  // are equal; a motor consistently above the others is carrying the
  // vehicle's asymmetry, and one below it may be losing thrust.
  double rangeLow = 1e9;
  double rangeHigh = -1e9;
  for (const Signal& out : outputs)
  {
    const Stats stats = statsOf(ctx.inFlight(out));
    rangeLow = std::min(rangeLow, stats.min);
    rangeHigh = std::max(rangeHigh, stats.max);
  }
  const double range = std::max(1.0, rangeHigh - rangeLow);

  QVector<double> percentages;
  for (const Signal& out : outputs)
  {
    percentages.append(100.0 * (statsOf(ctx.inFlight(out)).mean - rangeLow) / range);
  }
  const Stats groupStats = statsOf(std::vector<double>(percentages.begin(), percentages.end()));
  for (int i = 0; i < percentages.size(); ++i)
  {
    addMetric(section, QString("Motor %1 output").arg(i + 1), percentages[i], 1, "%",
              QString("%1 points from the group average").arg(percentages[i] - groupStats.mean, 0, 'f', 1));
  }
  addMetric(section, "Thrust spread", groupStats.max - groupStats.min, 1, "%",
            "hardest-working motor minus easiest");

  {
    // One motor away from the pack matters more than the overall spread:
    // it names the corner of the airframe to look at.
    int worstMotor = 0;
    double worstDeviation = 0.0;
    for (int i = 0; i < percentages.size(); ++i)
    {
      const double deviation = percentages[i] - groupStats.mean;
      if (std::abs(deviation) > std::abs(worstDeviation))
      {
        worstDeviation = deviation;
        worstMotor = i;
      }
    }
    const Severity consistency = gradeAbove(std::abs(worstDeviation), 5.0, 10.0);
    if (consistency != Severity::Ok)
    {
      addFinding(section, consistency, "Motor imbalance",
                  QString("Motor %1 output was %2 percentage points %3 the group mean (%4% vs %5%).")
                      .arg(worstMotor + 1)
                      .arg(std::abs(worstDeviation), 0, 'f', 1)
                      .arg(worstDeviation > 0 ? "above" : "below")
                      .arg(percentages[worstMotor], 0, 'f', 1)
                      .arg(groupStats.mean, 0, 'f', 1),
                  QString("deviation limits 5 / 10 points, outputs %1")
                      .arg([&percentages]() {
                        QStringList parts;
                        for (int i = 0; i < percentages.size(); ++i)
                        {
                          parts << QString("M%1 %2%").arg(i + 1).arg(percentages[i], 0, 'f', 0);
                        }
                        return parts.join(", ");
                      }()),
                  { "Airframe", "Attitude", "ESC" },
                  "Compare normalized outputs in steady hover. Verify channel assignment and load distribution.");
      outcome = worse(outcome, consistency);
    }
  }

  if (imbalanceOutcome != Severity::Ok)
  {
    addFinding(section, imbalanceOutcome, "Motor imbalance",
                QString("The hardest-working motor averaged %1 us more than the easiest.").arg(imbalance, 0, 'f', 0),
                QString("imbalance %1 us across %2 motors").arg(imbalance, 0, 'f', 0).arg(outputs.size()),
                { "Attitude", "Airframe" },
                "Check for a bent arm, a twisted motor mount, a damaged propeller, or a centre-of-gravity "
                "offset - the mixer is holding the vehicle level with asymmetric thrust.");
  }

  // Saturation: time spent at the top of the output range, where the
  // controller has nothing left to give.
  double saturatedFraction = 0.0;
  {
    size_t saturated = 0;
    size_t total = 0;
    for (const Signal& out : outputs)
    {
      const std::vector<double> inFlight = ctx.inFlight(out);
      for (double v : inFlight)
      {
        if (v >= overallMax - 5.0)
        {
          ++saturated;
        }
        ++total;
      }
    }
    saturatedFraction = total > 0 ? 100.0 * static_cast<double>(saturated) / static_cast<double>(total) : 0.0;
  }
  addMetric(section, "Time at maximum output", saturatedFraction, 2, "%");
  const Severity saturationOutcome = gradeAbove(saturatedFraction, 1.0, 5.0);
  outcome = worse(outcome, saturationOutcome);
  if (saturationOutcome != Severity::Ok)
  {
    addFinding(section, saturationOutcome, "Propulsion anomaly",
                QString("A motor sat at its maximum output for %1% of the flight.").arg(saturatedFraction, 0, 'f', 2),
                QString("%1% of in-flight samples at the output ceiling").arg(saturatedFraction, 0, 'f', 2),
                { "Attitude Control", "Battery", "Airframe" },
                "A saturated motor cannot answer the controller. Reduce weight, fit more capable "
                "propulsion, or check whether voltage sag is limiting available thrust.");
  }

  {
    QVector<ChartSeries> chartSeries;
    for (int i = 0; i < outputs.size(); ++i)
    {
      chartSeries.append(seriesFrom(QString("motor %1").arg(i + 1), outputs[i]));
    }
    addChart(section, "Motor outputs", "us", chartSeries);
  }
  addMatrix(section, "Motor", "per-motor output", "imbalance, saturation share", "threshold / saturation",
            "Attitude, Battery", "Propulsion anomaly", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = QString("%1 motors, imbalance %2 us.").arg(outputs.size()).arg(imbalance, 0, 'f', 0);
}

void analyzeEsc(Context& ctx, Section& section)
{
  // ArduPilot logs one message per ESC (ESC[n], or plain ESC on older
  // firmware); PX4 packs them all into esc_status as nested per-ESC
  // fields. Same quantities either way, including the commanded value -
  // esc_setpoint_raw on PX4 - which is what makes "commanded but not
  // turning" detectable.
  struct Esc
  {
    int instance = 0;
    Signal rpm;
    Signal setpoint;
    Signal voltage;
    Signal current;
    Signal temperature;
    Signal errors;
  };

  // esc_status always carries eight slots; only the first esc_count of
  // them are wired up, and the rest are zeroes that would otherwise read
  // as four dead motors.
  const Signal escCount = ctx.signal({ { "esc_status", "/esc_count", 1.0 } });
  const int reported = escCount.valid() ? static_cast<int>(statsOf(escCount.v).max) : 0;
  const int limit = reported > 0 ? std::min(8, reported) : 8;

  QVector<Esc> escs;
  for (int instance = 0; instance < limit; ++instance)
  {
    const QString dataflash = QString("ESC[%1]").arg(instance);
    const QString px4 = QString("/esc.%1/").arg(instance, 2, 10, QChar('0'));

    Esc esc;
    esc.instance = instance;
    esc.rpm = ctx.signal({ { qPrintable(dataflash), "/RPM", 1.0 },
                            { "esc_status", qPrintable(px4 + "esc_rpm"), 1.0 } });
    if (!esc.rpm.valid())
    {
      continue;
    }
    esc.setpoint = ctx.signal({ { "esc_status", qPrintable(px4 + "esc_setpoint_raw"), 1.0 } });
    esc.voltage = ctx.signal({ { qPrintable(dataflash), "/Volt", 1.0 },
                                { "esc_status", qPrintable(px4 + "esc_voltage"), 1.0 } });
    esc.current = ctx.signal({ { qPrintable(dataflash), "/Curr", 1.0 },
                                { "esc_status", qPrintable(px4 + "esc_current"), 1.0 } });
    esc.temperature = ctx.signal({ { qPrintable(dataflash), "/Temp", 1.0 },
                                    { "esc_status", qPrintable(px4 + "esc_temperature"), 1.0 } });
    esc.errors = ctx.signal({ { qPrintable(dataflash), "/Err", 1.0 },
                              { "esc_status", qPrintable(px4 + "esc_errorcount"), 1.0 } });

    // Where the log says how many ESCs are fitted, believe it: an ESC
    // that has died reports zeros exactly like an empty slot, and that is
    // the case worth catching. Without esc_count, fall back to "reports
    // nothing on any channel, so is not connected".
    if (reported <= 0)
    {
      const bool anyData = statsOf(esc.rpm.v).max > 0.0 || statsOf(esc.voltage.v).max > 0.0 ||
                            statsOf(esc.current.v).max > 0.0 || statsOf(esc.temperature.v).max > 0.0;
      if (!anyData)
      {
        continue;
      }
    }
    escs.append(esc);
  }

  if (escs.isEmpty())
  {
    section.summary = "No ESC telemetry in this log.";
    return;
  }

  Severity outcome = Severity::Ok;
  QVector<ChartSeries> rpmSeries;
  QVector<ChartSeries> setpointSeries;
  QVector<double> meanRpm;
  bool anyRpm = false;

  for (const Esc& esc : escs)
  {
    const QString name = QString("ESC %1").arg(esc.instance + 1);
    noteSource(section, esc.rpm);

    const Stats rpmStats = statsOf(ctx.inFlight(esc.rpm));
    addMetric(section, name + " RPM (mean)", rpmStats.mean, 0);
    addMetric(section, name + " RPM (max)", rpmStats.max, 0);
    meanRpm.append(rpmStats.mean);
    anyRpm = anyRpm || rpmStats.max > 0.0;
    rpmSeries.append(seriesFrom(name, esc.rpm));

    if (esc.setpoint.valid())
    {
      noteSource(section, esc.setpoint);
      setpointSeries.append(seriesFrom(name, esc.setpoint));

      // An ESC that is being commanded but is not turning has either lost
      // its telemetry link or stopped driving the motor; both matter, and
      // the log cannot tell them apart.
      //
      // esc_setpoint_raw is the raw PWM-scale command, and below about
      // 1200 us the ESC is at or under its idle threshold: zero RPM there
      // is the correct report, not a stall. A setpoint that never reaches
      // 1200 is not on the PWM scale at all, and the only floor that can
      // be trusted for it is "commanded at all".
      constexpr double kIdleSetpoint = 1200.0;
      const bool pwmScale = statsOf(ctx.inFlight(esc.setpoint)).max > kIdleSetpoint;
      const double commandFloor = pwmScale ? kIdleSetpoint : 0.0;

      const size_t count = std::min(esc.rpm.v.size(), esc.setpoint.v.size());
      size_t commanded = 0;
      size_t stalled = 0;
      for (size_t i = 0; i < count; ++i)
      {
        if (!ctx.includeTime(esc.rpm.t[i]))
        {
          continue;
        }
        if (esc.setpoint.v[i] <= 0.0 || esc.setpoint.v[i] < commandFloor)
        {
          continue;
        }
        ++commanded;
        if (esc.rpm.v[i] <= 0.0)
        {
          ++stalled;
        }
      }
      const double stalledShare =
          commanded > 0 ? 100.0 * static_cast<double>(stalled) / static_cast<double>(commanded) : 0.0;
      addMetric(section, name + " commanded but not turning", stalledShare, 1, "%",
                pwmScale ? QString("of samples commanded above %1 us; below that the ESC is idling and zero "
                                    "RPM is normal")
                              .arg(kIdleSetpoint, 0, 'f', 0)
                          : QString("of samples with any command; the setpoint is not on the PWM scale"));
      const Severity stallOutcome = gradeAbove(stalledShare, 5.0, 25.0);
      outcome = worse(outcome, stallOutcome);
      if (stallOutcome != Severity::Ok)
      {
        addFinding(section, stallOutcome, "ESC not responding",
                    QString("%1 reported zero RPM for %2% of the samples where it was being commanded.")
                        .arg(name)
                        .arg(stalledShare, 0, 'f', 1),
                    QString("%1 of %2 samples commanded above %3 at zero RPM (%4)")
                        .arg(stalled)
                        .arg(commanded)
                        .arg(pwmScale ? QString("%1 us").arg(kIdleSetpoint, 0, 'f', 0) : QString("zero"))
                        .arg(esc.rpm.source),
                    { "Motor", "Attitude Control" },
                    "Check the ESC's telemetry wiring and the motor itself - a genuinely stopped motor is a "
                    "loss of thrust the controller has to fight.");
      }
    }

    if (esc.temperature.valid())
    {
      const std::vector<double> inFlight = ctx.inFlight(esc.temperature);
      const Stats tempStats = statsOf(inFlight);
      if (tempStats.max > 0.0)
      {
        // Thermal behaviour, not just the peak: how hot it ran, how fast
        // it got there, and whether it had stopped climbing by the end.
        constexpr double kEscLimit = 90.0;  // typical MOSFET-limited ESC rating
        const double start = inFlight.empty() ? tempStats.min : inFlight.front();
        const double rise = tempStats.max - start;
        const double minutes = std::max(1.0 / 60.0, (ctx.hasFlightWindow() ? ctx.airborneSeconds() : ctx.duration()) / 60.0);

        // Slope over the last fifth of the flight: still climbing there
        // means the flight ended before the ESC found its equilibrium.
        double tailSlope = 0.0;
        if (inFlight.size() > 10)
        {
          const size_t tail = inFlight.size() / 5;
          const double tailStart = inFlight[inFlight.size() - tail];
          tailSlope = (tempStats.max > 0.0) ? (inFlight.back() - tailStart) / (minutes / 5.0) : 0.0;
        }

        addMetric(section, name + " temperature (start)", start, 0, "degC");
        addMetric(section, name + " temperature (max)", tempStats.max, 0, "degC");
        addMetric(section, name + " temperature rise", rise, 0, "degC");
        addMetric(section, name + " rise rate", rise / minutes, 2, "degC/min", "averaged over the flight");
        addMetric(section, name + " margin to limit", kEscLimit - tempStats.max, 0, "degC",
                  QString("against a %1 degC rating").arg(kEscLimit, 0, 'f', 0));

        const Severity tempOutcome = gradeAbove(tempStats.max, 80.0, 100.0);
        outcome = worse(outcome, tempOutcome);
        if (tempOutcome != Severity::Ok)
        {
          addFinding(section, tempOutcome, "ESC overheating",
                      QString("%1 reached %2 degC, %3 degC from its rating, rising %4 degC/min.")
                          .arg(name)
                          .arg(tempStats.max, 0, 'f', 0)
                          .arg(kEscLimit - tempStats.max, 0, 'f', 0)
                          .arg(rise / minutes, 0, 'f', 1),
                      QString("start %1 degC, max %2 degC, rise %3 degC over %4 min (%5)")
                          .arg(start, 0, 'f', 0)
                          .arg(tempStats.max, 0, 'f', 0)
                          .arg(rise, 0, 'f', 0)
                          .arg(minutes, 0, 'f', 1)
                          .arg(esc.temperature.source),
                      { "Motor", "Airframe", "Battery" },
                      "Improve cooling airflow over the ESCs or reduce the load; a hot ESC de-rates, and "
                      "sustained thermal stress shortens its life well before it cuts out.");
        }
        else if (tailSlope > 2.0 && tempStats.max > 60.0)
        {
          addFinding(section, Severity::Info, "ESC still heating at landing",
                      QString("%1 was still climbing at %2 degC/min when the flight ended, at %3 degC.")
                          .arg(name)
                          .arg(tailSlope, 0, 'f', 1)
                          .arg(tempStats.max, 0, 'f', 0),
                      QString("tail slope %1 degC/min, max %2 degC").arg(tailSlope, 0, 'f', 1).arg(tempStats.max, 0, 'f', 0),
                      { "Motor", "Airframe" },
                      "It had not reached equilibrium: a longer flight of the same kind would have ended "
                      "hotter than this one did.");
        }
      }
    }
    if (esc.current.valid())
    {
      const Stats currentStats = statsOf(ctx.inFlight(esc.current));
      if (currentStats.max > 0.0)
      {
        // The uORB field is documented in amps, but ESC firmwares
        // routinely report a scaled integer (centi-amps is common). A
        // hovering multirotor does not draw a thousand amps, so anything
        // that large is reported as the raw value it is.
        const bool physical = currentStats.max < 500.0;
        addMetric(section, name + (physical ? " current (mean)" : " current (mean, raw)"), currentStats.mean, 1,
                  physical ? "A" : QString(),
                  physical ? QString() : QString("ESC reports a scaled value, not amps"));
      }
    }
    if (esc.errors.valid())
    {
      // The two formats mean different things by "error": ArduPilot's
      // ESC.Err is an error *rate* in percent, PX4's esc_errorcount is a
      // cumulative count.
      const Stats errorStats = statsOf(esc.errors.v);
      const bool isRate = esc.errors.source.endsWith("/Err");
      const double value = isRate ? errorStats.mean : errorStats.max - errorStats.min;
      const double warnAt = isRate ? 1.0 : 0.5;
      if (value > warnAt)
      {
        addMetric(section, name + (isRate ? " error rate" : " error count"), value, isRate ? 2 : 0,
                  isRate ? "%" : QString());
        addFinding(section, Severity::Warning, "ESC errors",
                    isRate ? QString("%1 reported a %2% error rate.").arg(name).arg(value, 0, 'f', 2)
                            : QString("%1 counted %2 errors during the flight.").arg(name).arg(value, 0, 'f', 0),
                    QString("%1 on %2").arg(value, 0, 'f', 2).arg(esc.errors.source), { "Motor" },
                    "Recurring ESC errors point at the signal wiring or a failing ESC; replace it before it "
                    "cuts out in flight.");
        outcome = worse(outcome, Severity::Warning);
      }
    }
  }

  // Imbalance across the group: on a trimmed airframe every motor turns
  // at roughly the same speed to hold level.
  Severity balanceOutcome = Severity::Ok;
  if (anyRpm && meanRpm.size() > 1)
  {
    const Stats groupStats = statsOf(std::vector<double>(meanRpm.begin(), meanRpm.end()));
    const double spread = groupStats.mean > 1.0 ? 100.0 * (groupStats.max - groupStats.min) / groupStats.mean : 0.0;
    addMetric(section, "RPM spread across ESCs", spread, 1, "%", "highest minus lowest average, over the mean");
    // A quad trims yaw with its diagonal pairs, so some spread is normal.
    balanceOutcome = gradeAbove(spread, 15.0, 30.0);
    outcome = worse(outcome, balanceOutcome);
    if (balanceOutcome != Severity::Ok)
    {
      addFinding(section, balanceOutcome, "Motor imbalance",
                  QString("The fastest and slowest motors differ by %1% in average RPM.").arg(spread, 0, 'f', 1),
                  QString("mean RPM %1 to %2 across %3 ESCs, limits 15 / 30%")
                      .arg(groupStats.min, 0, 'f', 0)
                      .arg(groupStats.max, 0, 'f', 0)
                      .arg(meanRpm.size()),
                  { "Airframe", "Attitude" },
                  "Compare ESC speeds with command and attitude during steady hover. Verify channel mapping.");
    }
  }

  addChart(section, "ESC RPM", "rpm", rpmSeries);
  addChart(section, "ESC setpoint (raw)", "setpoint", setpointSeries);

  addMatrix(section, "ESC", "RPM, setpoint, temperature, errors", "per-ESC maxima, RPM spread, stalled share",
            "threshold 80 / 100 degC, spread 15 / 30 %", "Motor, Attitude Control", "ESC anomaly", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = QString("%1 ESCs reporting%2.")
                        .arg(escs.size())
                        .arg(anyRpm ? QString() : QString(", none reporting RPM"));
}

void analyzeBattery(Context& ctx, Section& section)
{
  // A vehicle can carry more than one pack, and both formats log each as
  // its own instance. Every pack is checked; the report names them only
  // when there is more than one, so a single-battery aircraft reads the
  // way it always did.
  struct Pack
  {
    int instance = 0;
    Signal voltage;
    Signal current;
    Signal consumed;
  };

  QVector<Pack> packs;
  for (int instance = 0; instance < 4; ++instance)
  {
    const QString dataflash = QString("BAT[%1]").arg(instance);
    const QString ulog =
        instance == 0 ? QString("battery_status") : QString("battery_status.%1").arg(instance, 2, 10, QChar('0'));

    Pack pack;
    pack.instance = instance;
    pack.voltage = ctx.signal({ { qPrintable(dataflash), "/Volt", 1.0 },
                                { qPrintable(ulog), "/voltage_filtered_v", 1.0 },
                                { qPrintable(ulog), "/voltage_v", 1.0 } });
    if (!pack.voltage.valid())
    {
      continue;
    }
    pack.current = ctx.signal({ { qPrintable(dataflash), "/Curr", 1.0 },
                                { qPrintable(ulog), "/current_filtered_a", 1.0 },
                                { qPrintable(ulog), "/current_a", 1.0 } });
    pack.consumed = ctx.signal(
        { { qPrintable(dataflash), "/CurrTot", 1.0 }, { qPrintable(ulog), "/discharged_mah", 1.0 } });
    pack.voltage = finiteSamples(pack.voltage);
    pack.current = finiteSamples(pack.current);
    if (pack.voltage.valid()) packs.append(pack);
  }

  // Weight each consecutive timestamp once for means, but never discard
  // individual extremes from plots, peak readings or threshold checks.
  const auto sampleMean = [&](const Signal& signal) {
    std::vector<double> values;
    size_t i = 0;
    while (i < signal.size())
    {
      size_t j = i + 1;
      double sum = signal.v[i];
      while (j < signal.size() && signal.t[j] == signal.t[i]) sum += signal.v[j++];
      if (ctx.includeTime(signal.t[i])) values.push_back(sum / double(j - i));
      i = j;
    }
    return statsOf(values);
  };

  if (packs.isEmpty())
  {
    section.summary = "No battery topic in this log.";
    return;
  }

  const bool multiple = packs.size() > 1;
  Severity outcome = Severity::Ok;
  QStringList summaries;
  QVector<ChartSeries> voltageSeries;
  QVector<ChartSeries> currentSeries;

  for (const Pack& pack : packs)
  {
    const QString prefix = multiple ? QString("Battery %1 ").arg(pack.instance + 1) : QString();
    const QString name = multiple ? QString("battery %1").arg(pack.instance + 1) : QString("the battery");
    noteSource(section, pack.voltage);
    noteSource(section, pack.current);

    const std::vector<double> inFlight = ctx.inFlight(pack.voltage);
    const Stats stats = statsOf(inFlight);
    const Stats meanVoltage = sampleMean(pack.voltage);
    if (!meanVoltage.valid()) continue;
    addMetric(section, prefix + "voltage (start)", inFlight.empty() ? 0.0 : inFlight.front(), 2, "V");
    addMetric(section, prefix + "voltage (minimum)", stats.min, 2, "V");
    addMetric(section, prefix + "voltage (mean)", meanVoltage.mean, 2, "V",
              QString("%1 time groups. Minima retain all samples.").arg(meanVoltage.count));

    // A start-to-minimum change includes normal discharge and load effects.
    const double resting = inFlight.empty() ? stats.max : inFlight.front();
    double sag = resting - stats.min;
    if (ctx.hasFlightWindow())
    {
      int previousFlight = -1;
      double initial = 0;
      sag = 0;
      for (size_t i = 0; i < pack.voltage.size(); ++i)
      {
        const int flight = ctx.flightIndex(pack.voltage.t[i]);
        if (flight < 0) continue;
        if (previousFlight != flight) initial = pack.voltage.v[i];
        previousFlight = flight;
        sag = std::max(sag, initial - pack.voltage.v[i]);
      }
    }
    addMetric(section, prefix + "max voltage drop", sag, 2, "V", "start to minimum within one interval");

    // Per-cell terms, so the limits do not depend on the pack size.
    const QString cellKey = QString("BAT%1_N_CELLS").arg(pack.instance + 1);
    const double configured = ctx.parameter(qPrintable(cellKey), pack.instance == 0 ? ctx.parameter("BAT_N_CELLS") : 0);
    const bool known = configured >= 1 && configured <= 100 && configured == std::floor(configured);
    const int cells = known ? int(configured) : int(std::max(1.0, std::round(resting / 3.9)));
    const double sagPerCell = sag / cells;
    const double minPerCell = stats.min / cells;
    addMetric(section, prefix + (known ? "configured cells" : "estimated cells"), cells, 0, "S", known ? "battery parameter" : "first voltage / 3.9, rounded");
    addMetric(section, prefix + "sag per cell", sagPerCell, 3, "V");
    addMetric(section, prefix + "minimum per cell", minPerCell, 3, "V");

    const Severity sagOutcome = gradeAbove(sagPerCell, 0.5, 0.8);
    outcome = worse(outcome, sagOutcome);
    if (sagOutcome != Severity::Ok)
    {
      addFinding(section, sagOutcome, "Voltage sag",
                  QString("%1 sagged %2 V (%3 V per cell) under load.")
                      .arg(multiple ? QString("Battery %1").arg(pack.instance + 1) : QString("The pack"))
                      .arg(sag, 0, 'f', 2)
                      .arg(sagPerCell, 0, 'f', 2),
                  QString("%1: first %2 V, overall minimum %3 V, %4S pack")
                      .arg(pack.voltage.source)
                      .arg(resting, 0, 'f', 2)
                      .arg(stats.min, 0, 'f', 2)
                      .arg(cells),
                  { "Motor", "Power System" },
                  "Compare the voltage change with current and discharge history before attributing it to internal resistance.");
    }

    const Severity depthOutcome = gradeBelow(minPerCell, 3.5, 3.3);
    outcome = worse(outcome, depthOutcome);
    if (depthOutcome != Severity::Ok)
    {
      addFinding(section, depthOutcome, "Battery depleted",
                  QString("Cell voltage on %1 fell to %2 V.").arg(name).arg(minPerCell, 0, 'f', 2),
                  QString("%1: minimum %2 V per cell across %3 cells")
                      .arg(pack.voltage.source)
                      .arg(minPerCell, 0, 'f', 2)
                      .arg(cells),
                  { "Power System", "Failsafe" },
                  "Land earlier: taking cells below 3.3 V under load shortens pack life and risks a "
                  "brownout on the next current spike.");
    }

    if (pack.current.valid())
    {
      const Stats currentStats = statsOf(ctx.inFlight(pack.current));
      const Stats meanCurrent = sampleMean(pack.current);
      if (meanCurrent.valid())
      {
        addMetric(section, prefix + "current (mean)", meanCurrent.mean, 1, "A",
                  QString("%1 time groups").arg(meanCurrent.count));
        addMetric(section, prefix + "current (peak)", currentStats.max, 1, "A");
      }
      currentSeries.append(seriesFrom(multiple ? QString("battery %1").arg(pack.instance + 1) : QString("current"),
                                      pack.current));
    }
    if (pack.consumed.valid())
    {
      addMetric(section, prefix + "consumed", statsOf(pack.consumed.v).max, 0, "mAh");
    }
    voltageSeries.append(
        seriesFrom(multiple ? QString("battery %1").arg(pack.instance + 1) : QString("voltage"), pack.voltage));

    summaries << QString("%1%2S, max interval drop %3 V, minimum %4 V")
                      .arg(multiple ? QString("battery %1: ").arg(pack.instance + 1) : QString())
                      .arg(cells)
                      .arg(sag, 0, 'f', 2)
                      .arg(stats.min, 0, 'f', 2);
  }

  if (summaries.isEmpty())
  {
    section.summary = "No finite voltage sample in the analysis window.";
    return;
  }
  addChart(section, "Battery voltage", "V", voltageSeries);
  addChart(section, "Battery current", "A", currentSeries);
  addMetric(section, "Packs logged", static_cast<double>(packs.size()), 0);

  addMatrix(section, "Battery", "voltage, current", "voltage sag per cell", "threshold 0.5 / 0.8 V", "Motor, Failsafe",
            "Power system anomaly", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = summaries.join("; ") + ".";
}

void analyzePowerSystem(Context& ctx, Section& section)
{
  const Signal rail = ctx.signal({ { "POWR", "/Vcc", 1.0 }, { "system_power", "/voltage5v_v", 1.0 } });
  const Signal servo = ctx.signal({ { "POWR", "/VServo", 1.0 } });
  noteSource(section, rail);
  noteSource(section, servo);
  if (!rail.valid())
  {
    section.summary = "No board power topic in this log.";
    return;
  }

  const Stats stats = statsOf(rail.v);
  addMetric(section, "5V rail (min)", stats.min, 2, "V");
  addMetric(section, "5V rail (mean)", stats.mean, 2, "V");
  addMetric(section, "5V rail (max)", stats.max, 2, "V");

  // The autopilot's own supply: below 4.7 V peripherals start browning
  // out, and the flight controller is next.
  const Severity outcome = gradeBelow(stats.min, 4.7, 4.5);
  if (outcome != Severity::Ok)
  {
    addFinding(section, outcome, "Board supply anomaly",
                QString("The 5 V rail dipped to %1 V.").arg(stats.min, 0, 'f', 2),
                QString("rail minimum %1 V, mean %2 V").arg(stats.min, 0, 'f', 2).arg(stats.mean, 0, 'f', 2),
                { "System Status", "Sensors" },
                "Check the BEC and its wiring; a sagging 5 V rail resets peripherals and can reboot the "
                "autopilot in flight.");
  }
  addMatrix(section, "Power system", "board 5V rail", "minimum rail voltage", "threshold 4.7 / 4.5 V",
            "System, Sensors", "Board supply anomaly", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = QString("5V rail %1 to %2 V.").arg(stats.min, 0, 'f', 2).arg(stats.max, 0, 'f', 2);
}

// ---------------------------------------------------------------------
// 30-32  links
// ---------------------------------------------------------------------

void analyzeRc(Context& ctx, Section& section)
{
  const Signal rssi = ctx.signal({ { "input_rc", "/rssi", 1.0 }, { "RSSI", "/RXRSSI", 1.0 } });
  const Signal channel = ctx.signal({ { "RCIN", "/C1", 1.0 }, { "input_rc", "/values.00", 1.0 } });
  const Signal lostFrames = ctx.signal({ { "input_rc", "/rc_lost_frame_count", 1.0 } });
  noteSource(section, rssi);
  noteSource(section, channel);
  noteSource(section, lostFrames);

  Severity outcome = Severity::Ok;
  QStringList evidence;

  if (rssi.valid())
  {
    const Stats stats = statsOf(ctx.inFlight(rssi));
    addMetric(section, "RSSI (min)", stats.min, 0);
    addMetric(section, "RSSI (mean)", stats.mean, 0);
    evidence << QString("min RSSI %1").arg(stats.min, 0, 'f', 0);
    // Both formats report RSSI as 0-100 or 0-255; normalise to a percent.
    const double scale = stats.max > 120.0 ? 100.0 / 255.0 : 1.0;
    const Severity rssiOutcome = gradeBelow(stats.min * scale, 40.0, 20.0);
    outcome = worse(outcome, rssiOutcome);
    if (rssiOutcome != Severity::Ok)
    {
      addFinding(section, rssiOutcome, "RC link anomaly",
                  QString("RC signal strength fell to %1.").arg(stats.min, 0, 'f', 0),
                  QString("minimum RSSI %1, mean %2").arg(stats.min, 0, 'f', 0).arg(stats.mean, 0, 'f', 0),
                  { "Failsafe", "Telemetry" },
                  "Check antenna orientation and range; a weak link is what triggers an RC failsafe far "
                  "from home.");
    }
  }

  const Signal loss = ctx.signal({ { "vehicle_status", "/rc_signal_lost" } });
  noteSource(section, loss);
  for (size_t i = 0; i < loss.size(); ++i)
  {
    if (loss.v[i] > 0.5 && ctx.flightIndex(loss.t[i]) >= 0)
    {
      outcome = worse(outcome, Severity::Warning);
      addFinding(section, Severity::Warning, "RC loss flag",
                 QString("Airborne RC loss flag observed at %1 s.").arg(loss.t[i], 0, 'f', 3),
                 loss.source, { "Failsafe" }, "Compare the mode history, receiver status and failsafe flag.");
      break;
    }
  }
  if (channel.size() > 1)
  {
    // Compare the largest recording gap with an independent status signal.
    double gap = 0;
    double gapStart = 0;
    for (size_t i = 1; i < channel.size(); ++i)
    {
      if (channel.t[i] - channel.t[i - 1] > gap)
      {
        gapStart = channel.t[i - 1];
        gap = channel.t[i] - gapStart;
      }
    }
    const int flight = ctx.flightIndex(gapStart + gap / 2);
    const QString phase = !ctx.hasFlightWindow() ? "unknown phase" :
                          flight < 0 ? "outside flight" : QString("flight %1").arg(flight + 1);
    int observed = 0;
    int asserted = 0;
    for (size_t i = 0; i < loss.size(); ++i)
    {
      if (loss.t[i] >= gapStart && loss.t[i] <= gapStart + gap && std::isfinite(loss.v[i]))
      {
        ++observed;
        if (loss.v[i] > 0.5) ++asserted;
      }
    }
    const QString corroboration = observed ? QString("RC loss flag set in %1/%2 status samples").arg(asserted).arg(observed)
                                           : "No corresponding RC status samples";
    addText(section, "During longest RC gap", corroboration, QString("from %1 s").arg(gapStart, 0, 'f', 3));
    addMetric(section, "Longest RC gap", gap, 2, "s");
    evidence << QString("longest gap %1 s").arg(gap, 0, 'f', 2);
    const double nominal = medianInterval(channel);
    addMetric(section, "Median RC sampling interval", nominal, 3, "s");
    // At low logging rates the absolute timeout can be one ordinary sample.
    // Preserve the observation but require two nominal intervals for a warning.
    const Severity absolute = gradeAbove(gap, 0.5, 1.0);
    const Severity gapOutcome = absolute != Severity::Ok && asserted == 0 && nominal > 0 && gap < 2 * nominal
                                    ? Severity::Info : absolute;
    outcome = worse(outcome, gapOutcome);
    if (gapOutcome != Severity::Ok)
    {
      addFinding(section, gapOutcome, "RC sample gap",
                  QString("RC samples are %1 s apart at %2 s (%3).").arg(gap, 0, 'f', 2).arg(gapStart, 0, 'f', 2).arg(phase),
                  QString("Median %1 s, ratio %2. %3").arg(nominal, 0, 'f', 3)
                      .arg(nominal > 0 ? number(gap / nominal) : "N/A").arg(corroboration), { "Failsafe" },
                  "Compare receiver loss flags and logger gaps. A sample gap alone cannot establish radio loss.");
    }
  }

  if (lostFrames.valid())
  {
    const Stats stats = statsOf(lostFrames.v);
    addMetric(section, "Lost frames", stats.max - stats.min, 0);
  }

  if (evidence.isEmpty() && section.findings.isEmpty())
  {
    section.summary = "Insufficient RC signal data.";
    return;
  }
  addMatrix(section, "RC", "RSSI, channel stream", "minimum RSSI, loss/gap",
            "0.5 / 1 s and >= 2 median intervals when known, or loss flag", "Failsafe",
            "RC link anomaly", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = evidence.isEmpty() ? section.findings.first().detail : evidence.join(", ");
}

void analyzeTelemetry(Context& ctx, Section& section)
{
  // Two different records live under "telemetry". ArduPilot logs the SiK
  // radio's own view (RAD: RSSI, noise, receive errors); PX4 logs
  // telemetry_status, one instance per MAVLink channel, whose tx_rate_avg /
  // rx_rate_avg are the throughput the autopilot actually measured on that
  // link in bytes per second. Both are reported when present.
  struct Link
  {
    int instance = 0;
    Signal tx;
    Signal rx;
  };

  QVector<Link> links;
  for (int instance = 0; instance < 4; ++instance)
  {
    // Instance 0 is logged as either "telemetry_status" or
    // "telemetry_status.00" depending on whether the log carries more than
    // one instance; Context::signal resolves both spellings.
    const QString topic = QString("telemetry_status.%1").arg(instance, 2, 10, QChar('0'));

    Link link;
    link.instance = instance;
    link.tx = ctx.signal({ { qPrintable(topic), "/tx_rate_avg", 1.0 } });
    link.rx = ctx.signal({ { qPrintable(topic), "/rx_rate_avg", 1.0 } });
    if (link.tx.valid() || link.rx.valid())
    {
      links.append(link);
    }
  }

  Severity outcome = Severity::NoData;
  QStringList summaries;

  if (!links.isEmpty())
  {
    outcome = Severity::Ok;
    QVector<ChartSeries> txSeries;
    QVector<ChartSeries> rxSeries;

    for (const Link& link : links)
    {
      const QString name = QString("Link %1").arg(link.instance + 1);
      noteSource(section, link.tx);
      noteSource(section, link.rx);

      const Stats txStats = statsOf(ctx.inFlight(link.tx));
      const Stats rxStats = statsOf(ctx.inFlight(link.rx));
      if (txStats.valid())
      {
        addMetric(section, name + " tx rate (mean)", txStats.mean, 0, "B/s");
        addMetric(section, name + " tx rate (peak)", txStats.max, 0, "B/s");
        txSeries.append(seriesFrom(name, link.tx));
      }
      if (rxStats.valid())
      {
        addMetric(section, name + " rx rate (mean)", rxStats.mean, 0, "B/s");
        addMetric(section, name + " rx rate (peak)", rxStats.max, 0, "B/s");
        rxSeries.append(seriesFrom(name, link.rx));
      }

      // A link that carried traffic and then went silent in both directions
      // is a dropout, which is what actually matters here - the absolute
      // rate depends entirely on how the streams were configured, so it is
      // reported but not graded. Samples before the link first came up are
      // not counted against it: a channel that is only opened mid-flight
      // (a GCS connecting late) is not a fault.
      const size_t count = std::min(link.tx.v.size(), link.rx.v.size());
      size_t considered = 0;
      size_t silent = 0;
      bool seenTraffic = false;
      for (size_t i = 0; i < count; ++i)
      {
        const double time = link.tx.t[i];
        if (!ctx.includeTime(time))
        {
          continue;
        }
        const bool idle = link.tx.v[i] <= 0.0 && link.rx.v[i] <= 0.0;
        if (!idle)
        {
          seenTraffic = true;
        }
        if (!seenTraffic)
        {
          continue;  // link not up yet
        }
        ++considered;
        if (idle)
        {
          ++silent;
        }
      }

      const double silentPercent =
          considered > 0 ? (100.0 * static_cast<double>(silent)) / static_cast<double>(considered) : 0.0;
      if (considered > 0)
      {
        addMetric(section, name + " silent", silentPercent, 1, "%", "no traffic in either direction");
      }

      const Severity linkOutcome = considered > 0 ? gradeAbove(silentPercent, 5.0, 20.0) : Severity::Ok;
      outcome = worse(outcome, linkOutcome);
      if (linkOutcome != Severity::Ok)
      {
        addFinding(section, linkOutcome, "Telemetry link dropout",
                    QString("%1 carried no traffic for %2% of the flight after it came up.")
                        .arg(name)
                        .arg(silentPercent, 0, 'f', 1),
                    QString("%1: %2 of %3 samples with tx and rx both zero")
                        .arg(link.tx.valid() ? link.tx.source : link.rx.source)
                        .arg(silent)
                        .arg(considered),
                    { "Telemetry", "RC" },
                    "Check the radio link budget, antenna placement and the serial port's baudrate: a link "
                    "that stops carrying data takes the GCS view and any offboard command with it.");
      }

      summaries << QString("link %1: tx %2 B/s, rx %3 B/s")
                       .arg(link.instance + 1)
                       .arg(txStats.mean, 0, 'f', 0)
                       .arg(rxStats.mean, 0, 'f', 0);
    }

    addChart(section, "Telemetry transmit rate", "B/s", txSeries);
    addChart(section, "Telemetry receive rate", "B/s", rxSeries);
    addMetric(section, "Links logged", static_cast<double>(links.size()), 0);
    addMatrix(section, "Telemetry", "tx/rx rate per link", "mean and peak throughput, silent fraction",
              "silent > 5 / 20 % of flight", "Telemetry, RC", "Telemetry link dropout", outcome);
  }

  const Signal rssi = ctx.signal({ { "RAD", "/RSSI", 1.0 }, { "telemetry_status.00", "/rssi", 1.0 } });
  const Signal noise = ctx.signal({ { "RAD", "/Noise", 1.0 } });
  const Signal errors = ctx.signal({ { "RAD", "/RxErrors", 1.0 } });
  if (rssi.valid())
  {
    noteSource(section, rssi);
    const Stats stats = statsOf(rssi.v);
    addMetric(section, "Radio RSSI (min)", stats.min, 0);
    addMetric(section, "Radio RSSI (mean)", stats.mean, 0);
    if (noise.valid())
    {
      addMetric(section, "Noise floor (mean)", statsOf(noise.v).mean, 0);
    }
    if (errors.valid())
    {
      const Stats errorStats = statsOf(errors.v);
      addMetric(section, "Receive errors", errorStats.max - errorStats.min, 0);
    }
    outcome = worse(outcome, Severity::Info);
    summaries << QString("RSSI %1 to %2").arg(stats.min, 0, 'f', 0).arg(stats.max, 0, 'f', 0);
  }

  if (summaries.isEmpty())
  {
    section.summary = "No telemetry radio topic in this log.";
    return;
  }
  section.severity = worse(section.severity, outcome);
  section.summary = summaries.join("; ") + ".";
}

// ---------------------------------------------------------------------
// 33-38  the autopilot itself
// ---------------------------------------------------------------------

void analyzeCpu(Context& ctx, Section& section)
{
  // ArduPilot logs the scheduler's view (load and long-loop counters);
  // PX4 logs a 0-1 load figure.
  const Signal px4Load = ctx.signal({ { "cpuload", "/load", 100.0 } });
  const Signal apLoad = ctx.signal({ { "PM", "/Load", 0.1 } });  // tenths of a percent
  const Signal signal = px4Load.valid() ? px4Load : apLoad;
  noteSource(section, signal);
  if (!signal.valid())
  {
    section.summary = "No CPU load topic in this log.";
    return;
  }

  const Stats stats = statsOf(signal.v);
  if (!stats.valid())
  {
    section.summary = "No finite CPU load samples.";
    return;
  }
  std::vector<double> airborne;
  double peakTime = 0;
  int high = 0;
  for (size_t i = 0; i < signal.size(); ++i)
  {
    const double value = signal.v[i];
    if (!std::isfinite(value)) continue;
    if (ctx.flightIndex(signal.t[i]) >= 0) airborne.push_back(value);
    if (value == stats.max) peakTime = signal.t[i];
    if (value >= 85) ++high;
  }
  addMetric(section, "Whole log mean", stats.mean, 1, "%");
  addMetric(section, "Whole log peak", stats.max, 1, "%", QString("at %1 s").arg(peakTime, 0, 'f', 2));
  addText(section, "Samples at or above 85%", QString("%1 / %2").arg(high).arg(stats.count));
  const Stats flying = statsOf(airborne);
  if (flying.valid())
  {
    addMetric(section, "Airborne P95", percentile(airborne, 0.95), 1, "%");
    addMetric(section, "Airborne peak", flying.max, 1, "%", QString("%1 samples").arg(flying.count));
  }
  const double peak = flying.valid() ? flying.max : stats.max;
  const QString scope = flying.valid() ? "Airborne" : "Whole log";
  Severity outcome = gradeAbove(peak, 85.0, 95.0);
  if (flying.valid() && stats.max >= 85 && stats.max > peak)
  {
    addFinding(section, Severity::Info, "CPU peak outside flight",
               QString("%1% at %2 s").arg(stats.max, 0, 'f', 1).arg(peakTime, 0, 'f', 2),
               "Retained separately from airborne grading.", { "Scheduler" }, {});
  }
  if (outcome != Severity::Ok)
  {
    addFinding(section, outcome, "CPU load", QString("%1 peak %2%.").arg(scope).arg(peak, 0, 'f', 1),
               "Warning >= 85%, critical >= 95%", { "Scheduler", "Logging" },
               "Check load duration and scheduler overruns. Peak load alone cannot confirm missed deadlines.");
  }
  addChart(section, "CPU load / whole log", "%", { seriesFrom("load", signal) }, { 85.0, 95.0 });
  addMatrix(section, "CPU", signal.source, scope + " peak", "threshold 85 / 95 %", "Scheduler", "CPU load", outcome);
  section.severity = outcome;
  section.summary = QString("%1 peak %2% used for grading. Whole log peak %3% at %4 s.")
                        .arg(scope).arg(peak, 0, 'f', 1).arg(stats.max, 0, 'f', 1).arg(peakTime, 0, 'f', 2);
}

void analyzeMemory(Context& ctx, Section& section)
{
  const Signal free = ctx.signal({ { "PM", "/Mem", 1.0 } });
  const Signal ram = ctx.signal({ { "cpuload", "/ram_usage", 100.0 } });
  if (free.valid())
  {
    noteSource(section, free);
    const Stats stats = statsOf(free.v);
    addMetric(section, "Free memory (min)", stats.min, 0, "bytes");
    const Severity outcome = gradeBelow(stats.min, 8192.0, 2048.0);
    if (outcome != Severity::Ok)
    {
      addFinding(section, outcome, "Low memory",
                  QString("Free memory fell to %1 bytes.").arg(stats.min, 0, 'f', 0),
                  QString("minimum free %1 bytes").arg(stats.min, 0, 'f', 0), { "System Status" },
                  "Disable unused features; allocation failures in flight can take out drivers.");
    }
    addMatrix(section, "Memory", "free heap", "minimum free", "threshold 8192 / 2048 bytes", "System",
              "Low memory", outcome);
    section.severity = worse(section.severity, outcome);
    section.summary = QString("Minimum free %1 bytes.").arg(stats.min, 0, 'f', 0);
    return;
  }
  if (ram.valid())
  {
    noteSource(section, ram);
    const Stats stats = statsOf(ram.v);
    addMetric(section, "RAM usage (max)", stats.max, 1, "%");
    section.severity = Severity::Info;
    section.summary = QString("Peak RAM usage %1%.").arg(stats.max, 0, 'f', 1);
    return;
  }
  section.summary = "No memory topic in this log.";
}

void analyzeScheduler(Context& ctx, Section& section)
{
  const Signal longLoops = ctx.signal({ { "PM", "/NLon", 1.0 } });
  const Signal maxTime = ctx.signal({ { "PM", "/MaxT", 1.0 } });
  noteSource(section, longLoops);
  noteSource(section, maxTime);
  if (!longLoops.valid())
  {
    section.summary = "No scheduler statistics in this log.";
    return;
  }

  const Stats loopStats = statsOf(longLoops.v);
  double totalLongLoops = 0.0;
  for (double v : longLoops.v)
  {
    totalLongLoops += v;  // the counter is per logging interval, not cumulative
  }
  addMetric(section, "Long loops (total)", totalLongLoops, 0, "", "loops that overran their slot");
  addMetric(section, "Long loops (worst interval)", loopStats.max, 0);
  if (maxTime.valid())
  {
    addMetric(section, "Longest loop", statsOf(maxTime.v).max, 0, "us");
  }
  const Severity outcome = gradeAbove(loopStats.max, 20.0, 200.0);
  if (outcome != Severity::Ok)
  {
    addFinding(section, outcome, "Scheduler overruns",
                QString("%1 long loops, worst interval %2.").arg(totalLongLoops, 0, 'f', 0).arg(loopStats.max, 0, 'f', 0),
                QString("%1 long loops in total, longest %2 us")
                    .arg(totalLongLoops, 0, 'f', 0)
                    .arg(maxTime.valid() ? statsOf(maxTime.v).max : 0.0, 0, 'f', 0),
                { "CPU", "Logging" },
                "Long loops mean the control loop ran late; reduce the logging rate or the number of "
                "enabled drivers.");
  }
  addMatrix(section, "Scheduler", "long loop counter", "overruns per interval", "threshold 20 / 200", "CPU",
            "Scheduler overruns", outcome);
  section.severity = worse(section.severity, outcome);
  section.summary = QString("%1 long loops.").arg(totalLongLoops, 0, 'f', 0);
}

void analyzeSystemStatus(Context& ctx, Section& section)
{
  const Signal errors = ctx.signal({ { "PM", "/ErrC", 1.0 } });
  const Signal i2cErrors = ctx.signal({ { "PM", "/I2CI", 1.0 } });
  const Signal arming = ctx.signal({ { "vehicle_status", "/arming_state", 1.0 }, { "ARM", "/ArmState", 1.0 } });
  noteSource(section, arming);

  if (arming.valid())
  {
    const Stats stats = statsOf(arming.v);
    addMetric(section, "Arming state (max)", stats.max, 0, "", ctx.isDataflash() ? "1 = armed" : "2 = armed");
  }
  if (errors.valid())
  {
    const Stats stats = statsOf(errors.v);
    addMetric(section, "Internal error count", stats.max, 0);
    if (stats.max > 0.0)
    {
      addFinding(section, Severity::Warning, "Internal errors",
                  QString("The autopilot recorded %1 internal errors.").arg(stats.max, 0, 'f', 0),
                  QString("%1 internal errors").arg(stats.max, 0, 'f', 0), { "System Status" },
                  "Internal errors are firmware-level faults; capture the log and check the flight "
                  "controller's error code documentation.");
    }
  }
  if (i2cErrors.valid())
  {
    addMetric(section, "I2C errors", statsOf(i2cErrors.v).max, 0);
  }
  if (section.metrics.isEmpty())
  {
    section.summary = "No system status topic in this log.";
    return;
  }
  section.severity = worse(section.severity, Severity::Info);
  section.summary = "System counters as logged.";
}

void analyzeEvents(Context& ctx, Section& section)
{
  const Signal events = ctx.signal({ { "EV", "/Id", 1.0 } });
  noteSource(section, events);
  if (!events.valid())
  {
    section.summary = "No event topic in this log (PX4 events are not decoded by this parser).";
    return;
  }
  addMetric(section, "Events logged", static_cast<double>(events.v.size()), 0);
  for (size_t i = 0; i < events.v.size(); ++i)
  {
    addTimeline(section, events.t[i], true, QString("Event %1").arg(static_cast<int>(events.v[i])), events.source);
  }
  QSet<int> ids;
  for (double v : events.v)
  {
    ids.insert(static_cast<int>(v));
  }
  QStringList list;
  for (int id : ids)
  {
    list << QString::number(id);
  }
  list.sort();
  addText(section, "Distinct event ids", list.join(", "));
  section.severity = Severity::Info;
  section.summary = QString("%1 events, %2 distinct ids.").arg(events.v.size()).arg(ids.size());
}

void analyzeFailsafe(Context& ctx, Section& section)
{
  // Both the error log (ArduPilot ERR / PX4 status text) and the
  // failsafe flag, because either alone can miss a short event.
  const Signal failsafeFlag = ctx.signal({ { "vehicle_status", "/failsafe", 1.0 } });
  noteSource(section, failsafeFlag);

  int failsafeSamples = 0;
  if (failsafeFlag.valid())
  {
    bool active = false;
    for (size_t i = 0; i < failsafeFlag.size(); ++i)
    {
      if (!std::isfinite(failsafeFlag.v[i])) continue;
      const bool asserted = failsafeFlag.v[i] > 0.5;
      if (asserted) ++failsafeSamples;
      if (active != asserted)
      {
        addTimeline(section, failsafeFlag.t[i], true, asserted ? "Failsafe active" : "Failsafe cleared",
                    failsafeFlag.source, asserted ? Severity::Critical : Severity::Info);
        active = asserted;
      }
    }
    addMetric(section, "Failsafe samples", failsafeSamples, 0, "",
              QString("of %1").arg(failsafeFlag.v.size()));
  }

  const Signal errors = ctx.signal({ { "ERR", "/Subsys", 1.0 } });
  const Signal codes = ctx.signal({ { "ERR", "/ECode", 1.0 } });
  noteSource(section, errors);
  QStringList errorList;
  if (errors.valid())
  {
    for (size_t i = 0; i < errors.v.size(); ++i)
    {
      const int subsystem = static_cast<int>(errors.v[i]);
      const int code = (codes.valid() && i < codes.v.size()) ? static_cast<int>(codes.v[i]) : 0;
      if (code == 0)
      {
        continue;  // code 0 is "error cleared"
      }
      errorList << QString("%1 at %2 s: code %3")
                        .arg(errorSubsystemName(subsystem))
                        .arg(errors.t[i], 0, 'f', 1)
                        .arg(code);
      addTimeline(section, errors.t[i], true, errorSubsystemName(subsystem) + " error",
                  QString("code %1").arg(code), Severity::Critical);
    }
  }

  // Text messages are the other place a failsafe announces itself.
  QStringList messages;
  for (const LogSource::MessageLog& entry : ctx.log().logs())
  {
    const QString text = QString::fromStdString(entry.message);
    const bool warning = (entry.level >= '0' && entry.level <= '4') || entry.level == 'W' || entry.level == 'E';
    if (warning && (text.contains("failsafe", Qt::CaseInsensitive) || text.contains("EKF", Qt::CaseSensitive) ||
                    text.contains("error", Qt::CaseInsensitive) || text.contains("critical", Qt::CaseInsensitive)))
    {
      messages << QString("%1 s: %2").arg(ctx.toRelative(entry.timestamp), 0, 'f', 1).arg(text);
      addTimeline(section, ctx.toRelative(entry.timestamp), true, text, "text message", Severity::Warning);
    }
  }

  const int events = errorList.size() + (failsafeSamples > 0 ? 1 : 0);
  if (!statsOf(failsafeFlag.v).valid() && !errors.valid() && messages.isEmpty())
  {
    section.summary = "No explicit failsafe status or error record available.";
    return;
  }
  if (events == 0 && messages.isEmpty())
  {
    section.severity = Severity::Ok;
    section.summary = "No failsafe activation detected by the evaluated checks. Recorder message levels are assessed separately.";
    addMatrix(section, "Failsafe", "error log, failsafe flag", "event count", "any occurrence",
              "RC, Battery, EKF", "Failsafe triggered", Severity::Ok);
    return;
  }

  for (const QString& entry : errorList)
  {
    addText(section, "Error", entry);
  }
  for (const QString& message : messages)
  {
    addText(section, "Message", message);
  }

  const Severity outcome = errorList.isEmpty() && failsafeSamples == 0 ? Severity::Warning : Severity::Critical;
  const QString title = failsafeSamples ? "Failsafe flag asserted" :
                        !errorList.isEmpty() ? "Error record" : "Message review";
  section.summary = QString("Failsafe samples: %1. Error records: %2. Matching messages: %3.")
      .arg(failsafeFlag.valid() ? QString::number(failsafeSamples) : "N/A").arg(errorList.size()).arg(messages.size());
  addFinding(section, outcome, title, section.summary,
             failsafeSamples ? failsafeFlag.source : errorList.isEmpty() ? messages.first() : errorList.first(),
             { "RC", "Battery", "EKF" }, "Compare status transitions with the original messages and mode history.");
  addMatrix(section, "Failsafe", "error log, failsafe flag, text", "event count", "flag, error or text match",
            "RC, Battery, EKF", title, outcome);
  section.severity = outcome;
}

void analyzeParameters(Context& ctx, Section& section)
{
  const std::vector<LogSource::Parameter>& params = ctx.log().parameters();
  if (params.empty())
  {
    section.summary = "No parameters logged.";
    return;
  }
  addMetric(section, "Parameters logged", static_cast<double>(params.size()), 0);

  // Safety-relevant settings worth stating outright in a report.
  static const char* kNotable[] = { "BATT_LOW_VOLT",  "BATT_CRT_VOLT", "BATT_FS_LOW_ACT", "FS_THR_ENABLE",
                                    "FS_GCS_ENABL",   "FENCE_ENABLE",  "ARMING_CHECK",    "INS_LOG_BAT_MASK",
                                    "COM_LOW_BAT_ACT", "NAV_RCL_ACT",  "NAV_DLL_ACT",     "GF_ACTION",
                                    "CBRK_IO_SAFETY", "MOT_SPIN_ARM",  "MOT_THST_HOVER" };
  for (const char* name : kNotable)
  {
    if (ctx.hasParameter(name))
    {
      addMetric(section, name, ctx.parameter(name), 3);
    }
  }

  // Arming checks disabled is the single most common "why did it crash"
  // parameter, so it gets a finding of its own.
  if (ctx.hasParameter("ARMING_CHECK") && ctx.parameter("ARMING_CHECK") == 0.0)
  {
    addFinding(section, Severity::Warning, "Arming checks disabled",
                "ARMING_CHECK is 0, so the autopilot armed without validating its sensors.",
                "ARMING_CHECK = 0", { "System Status", "Failsafe" },
                "Re-enable arming checks; they exist to catch exactly the sensor faults a post-flight "
                "report has to reconstruct.");
  }
  section.severity = worse(section.severity, Severity::Info);
  section.summary = QString("%1 parameters recorded.").arg(params.size());
}

// ArduPilot dumps the whole plan to CMD when it is uploaded, so only the
// records logged while the vehicle was airborne describe what it flew.
Signal inFlightWindow(const Context& ctx, const Signal& signal)
{
  if (!ctx.hasFlightWindow())
  {
    return signal;
  }
  Signal windowed;
  windowed.source = signal.source;
  for (size_t i = 0; i < signal.v.size(); ++i)
  {
    if (ctx.includeTime(signal.t[i]))
    {
      windowed.t.push_back(signal.t[i]);
      windowed.v.push_back(signal.v[i]);
    }
  }
  return windowed;
}

// Section 7 covers the mission as planned; this one covers what the
// navigator actually did with it - which item it was flying, which ones
// it reached, and whether it ran to the end or stopped somewhere.
void analyzeMissionExecution(Context& ctx, Section& section)
{
  const Signal reached = ctx.signal({ { "mission_result", "/seq_reached", 1.0 } });
  const Signal current = ctx.signal({ { "mission_result", "/seq_current", 1.0 }, { "CMD", "/CNum", 1.0 } });
  const Signal total = ctx.signal({ { "mission_result", "/seq_total", 1.0 }, { "CMD", "/CTot", 1.0 } });
  const Signal finished = ctx.signal({ { "mission_result", "/finished", 1.0 } });
  const Signal failure = ctx.signal({ { "mission_result", "/failure", 1.0 } });
  const Signal warning = ctx.signal({ { "mission_result", "/warning", 1.0 } });
  const Signal valid = ctx.signal({ { "mission_result", "/valid", 1.0 } });
  const Signal planned = ctx.signal({ { "mission", "/count", 1.0 } });
  const Signal itemSeq = ctx.signal({ { "navigator_mission_item", "/sequence_current", 1.0 }, { "CMD", "/CNum", 1.0 } });
  const Signal itemCmd = ctx.signal({ { "navigator_mission_item", "/nav_cmd", 1.0 }, { "CMD", "/CId", 1.0 } });
  noteSource(section, current);
  noteSource(section, planned);
  noteSource(section, itemCmd);

  if (!current.valid() && !itemCmd.valid())
  {
    section.summary = "The navigator logged no mission execution in this file.";
    return;
  }

  // How big the mission was. mission/count is what was uploaded;
  // mission_result/seq_total is what the navigator was working through.
  double itemCount = 0.0;
  if (planned.valid() && !planned.v.empty())
  {
    itemCount = planned.v.back();
    addMetric(section, "Mission items uploaded", itemCount, 0);
  }
  if (total.valid())
  {
    itemCount = std::max(itemCount, statsOf(total.v).max);
    addMetric(section, "Mission items to fly", statsOf(total.v).max, 0);
  }

  // Progress. seq_reached is -1 whenever no item has been reached yet (a
  // fresh mission, or one that was reset), so those samples are skipped
  // rather than counted as item zero.
  double highestReached = -1.0;
  QVector<double> reachTimes;
  if (reached.valid())
  {
    noteSource(section, reached);
    double previous = -1.0;
    for (size_t i = 0; i < reached.v.size(); ++i)
    {
      const double seq = reached.v[i];
      if (seq < 0.0)
      {
        continue;
      }
      if (seq > previous)
      {
        reachTimes.append(reached.t[i]);
        addTimeline(section, reached.t[i], false, QString("Mission item %1 reached").arg(seq, 0, 'f', 0),
                    reached.source);
        previous = seq;
      }
      highestReached = std::max(highestReached, seq);
    }
    addMetric(section, "Items reached", static_cast<double>(reachTimes.size()), 0);
    if (highestReached >= 0) addMetric(section, "Highest item reached", highestReached, 0);
  }

  // ArduPilot has no "item reached" record, so there the furthest item
  // the navigator announced in flight is as far as the log can say the
  // mission got - a weaker claim, and worded as one.
  const Signal flownSeq = inFlightWindow(ctx, current);
  double highestStarted = -1.0;
  if (flownSeq.valid())
  {
    highestStarted = statsOf(flownSeq.v).max;
  }
  const bool haveReached = highestReached >= 0.0;
  const double furthest = haveReached ? highestReached : highestStarted;
  if (!haveReached && highestStarted >= 0.0)
  {
    addMetric(section, "Furthest item started", highestStarted, 0, "",
              "highest item the navigator announced while airborne");
  }

  double completion = 0.0;
  if (itemCount > 0.0 && furthest >= 0.0)
  {
    completion = 100.0 * (furthest + 1.0) / itemCount;
    addMetric(section, "Highest index + 1 / maximum length", completion, 1, "%",
              haveReached ? "index-based estimate across plans, not verified completion"
                          : "highest item started out of the mission length");
  }

  // Leg times: how long the vehicle took between one item and the next.
  // A leg far longer than the rest is where a mission stalled.
  if (reachTimes.size() >= 2)
  {
    std::vector<double> legs;
    legs.reserve(static_cast<size_t>(reachTimes.size()) - 1);
    for (int i = 1; i < reachTimes.size(); ++i)
    {
      legs.push_back(reachTimes[i] - reachTimes[i - 1]);
    }
    const Stats legStats = statsOf(legs);
    addMetric(section, "Mean leg time", legStats.mean, 1, "s", "time between consecutive items reached");
    addMetric(section, "Longest leg time", legStats.max, 1, "s");
  }

  // The items themselves, as the navigator announced them.
  Severity outcome = Severity::Info;
  if (itemCmd.valid() && itemSeq.valid())
  {
    const Signal flownCmd = inFlightWindow(ctx, itemCmd);
    const Signal flownItem = inFlightWindow(ctx, itemSeq);
    const size_t count = std::min(flownCmd.v.size(), flownItem.v.size());
    double previousSeq = -1.0;
    QStringList commands;
    // A long plan would swamp the section; the timeline below keeps every
    // item, so the list only has to be representative.
    const int kMaxListed = 20;
    int listed = 0;
    int skipped = 0;
    for (size_t i = 0; i < count; ++i)
    {
      if (flownItem.v[i] == previousSeq)
      {
        continue;  // re-announced on mode changes; one entry per item
      }
      previousSeq = flownItem.v[i];
      const QString name = missionCommandName(static_cast<int>(flownCmd.v[i]));
      if (listed < kMaxListed)
      {
        commands << QString("%1: %2").arg(flownItem.v[i], 0, 'f', 0).arg(name);
        ++listed;
      }
      else
      {
        ++skipped;
      }
      addTimeline(section, flownCmd.t[i], false,
                  QString("Mission item %1: %2").arg(flownItem.v[i], 0, 'f', 0).arg(name), flownCmd.source);
    }
    if (!commands.isEmpty())
    {
      if (skipped > 0)
      {
        commands << QString("... %1 more").arg(skipped);
      }
      addText(section, "Items flown", commands.join(", "));
    }
  }

  // Outcome flags. failure is the navigator giving up on the mission;
  // warning and valid=0 are it objecting to the plan it was handed.
  const bool everFinished = finished.valid() && statsOf(finished.v).max > 0.5;
  const bool everFailed = failure.valid() && statsOf(failure.v).max > 0.5;
  const bool everWarned = warning.valid() && statsOf(warning.v).max > 0.5;
  bool everInvalid = false;
  noteSource(section, valid);
  noteSource(section, total);
  for (size_t i = 0; i < valid.size(); ++i)
  {
    if (valid.v[i] < 0.5 && i < total.size() && total.t[i] == valid.t[i] && total.v[i] > 0)
    {
      everInvalid = true;
      addMetric(section, "First invalid nonempty mission", valid.t[i], 2, "s");
      break;
    }
  }
  if (finished.valid())
  {
    addText(section, "Mission finished", everFinished ? "yes" : "no");
  }

  if (everFailed)
  {
    outcome = worse(outcome, Severity::Critical);
    addFinding(section, Severity::Critical, "Mission failure",
                "The navigator reported a mission failure, which ends autonomous execution.",
                "mission_result.failure set", { "Navigation", "Failsafe", "GPS" },
                "Read the failsafe and message-log sections for the same instant: a mission failure is "
                "raised when the navigator cannot fly the plan it holds, not when the plan runs out.");
  }
  if (everInvalid)
  {
    outcome = worse(outcome, Severity::Warning);
    addFinding(section, Severity::Warning, "Invalid mission flag",
                "At least one nonempty plan was marked invalid. Check for subsequent plan changes.",
                "mission_result.valid = 0 with seq_total > 0", { "Navigation", "Ground Station" },
                "Re-upload the mission and check the items the autopilot rejected - usually an unsupported "
                "command or an item outside the geofence.");
  }
  if (everWarned)
  {
    outcome = worse(outcome, Severity::Warning);
    addFinding(section, Severity::Warning, "Mission warning",
                "The navigator raised a mission warning while executing the plan.",
                "mission_result.warning set", { "Navigation" },
                "Check the message log around that time; the warning carries the reason the plan could not "
                "be followed exactly.");
  }

  // Not finishing is not by itself a fault - a pilot taking over is the
  // normal way a mission ends - so it is reported, not graded.
  if (!everFinished && completion > 0.0 && completion < 100.0)
  {
    addText(section, "Execution note", "Completion unconfirmed. Sequence indices may reset when the plan changes.");
  }

  if (flownSeq.valid())
  {
    QVector<ChartSeries> series{ seriesFrom("current item", flownSeq) };
    if (reached.valid())
    {
      series.append(seriesFrom("reached", inFlightWindow(ctx, reached), ChartStyle::Dashed));
    }
    addChart(section, "Mission progress", "item index", series);
  }

  addMatrix(section, "Mission execution",
            section.sources.isEmpty() ? QString("mission, mission_result, navigator_mission_item")
                                      : section.sources.join(", "),
            "items reached, completion, leg times", "failure / warning / valid flags",
            "Navigation, Failsafe, GPS", everFailed ? "Mission failure" : "Mission execution", outcome);
  section.severity = worse(section.severity, outcome);
  if (everFailed)
  {
    section.summary = QString("Mission failed after item %1.").arg(std::max(furthest, 0.0), 0, 'f', 0);
  }
  else if (itemCount > 0.0 && furthest >= 0.0)
  {
    section.summary = QString("%1 index %2. Maximum plan length %3. Index-based progress %4%%5.")
                          .arg(haveReached ? "Highest reached" : "Highest started")
                          .arg(furthest, 0, 'f', 0)
                          .arg(itemCount, 0, 'f', 0)
                          .arg(completion, 0, 'f', 0)
                          .arg(everFinished ? "; mission finished"
                                            : (haveReached ? "; completion unconfirmed" : ""));
  }
  else
  {
    section.summary = "Mission executed; the navigator did not log its length.";
  }
}

void analyzeEnvironment(Context& ctx, Section& section)
{
  const Signal baroTemp = ctx.signal({ { "BARO[0]", "/GndTemp", 1.0 }, { "vehicle_air_data", "/baro_temp_celcius", 1.0 } });
  const Signal pressure = ctx.signal({ { "BARO[0]", "/Press", 1.0 }, { "vehicle_air_data", "/baro_pressure_pa", 1.0 } });
  noteSource(section, baroTemp);
  noteSource(section, pressure);
  if (!baroTemp.valid() && !pressure.valid())
  {
    section.summary = "Nothing in this log describes the environment.";
    return;
  }
  if (baroTemp.valid())
  {
    addMetric(section, "Ground temperature", statsOf(baroTemp.v).mean, 1, "degC");
  }
  if (pressure.valid())
  {
    const Stats stats = statsOf(pressure.v);
    addMetric(section, "Pressure (mean)", stats.mean / 100.0, 1, "hPa");
    // Density altitude drives available thrust; a rough field elevation
    // from the pressure is enough to flag a high-altitude site.
    const double approxAltitude = 44330.0 * (1.0 - std::pow(stats.mean / 101325.0, 0.1903));
    addMetric(section, "Pressure altitude", approxAltitude, 0, "m", "ISA, from mean pressure");
  }
  section.severity = Severity::Info;
  section.summary = "Ambient conditions from the barometer.";
}

void analyzeGpsTrack(Context& ctx, Section& section)
{
  const Signal lat =
      ctx.signal({ { "GPS[0]", "/Lat", 1.0 }, { "GPS", "/Lat", 1.0 }, { "vehicle_gps_position", "/lat", 1e-7 } });
  const Signal lon =
      ctx.signal({ { "GPS[0]", "/Lng", 1.0 }, { "GPS", "/Lng", 1.0 }, { "vehicle_gps_position", "/lon", 1e-7 } });
  const Signal alt =
      ctx.signal({ { "GPS[0]", "/Alt", 1.0 }, { "GPS", "/Alt", 1.0 }, { "vehicle_gps_position", "/alt", 1e-3 } });
  // Same fix-quality filter the map uses: a receiver still searching
  // reports positions hundreds of kilometres away, which would otherwise
  // dominate both the distance flown and the plot's scale.
  const Signal fix = ctx.signal({ { "GPS[0]", "/Status", 1.0 }, { "GPS", "/Status", 1.0 },
                                  { "vehicle_gps_position", "/fix_type", 1.0 } });
  noteSource(section, lat);
  noteSource(section, lon);
  if (!lat.valid() || !lon.valid())
  {
    section.summary = "No GPS position in this log.";
    return;
  }

  const size_t count = std::min(lat.v.size(), lon.v.size());
  const auto usable = [&](size_t i) {
    if (!std::isfinite(lat.v[i]) || !std::isfinite(lon.v[i]) || std::abs(lat.v[i]) > 90 || std::abs(lon.v[i]) > 180) return false;
    if (std::abs(lat.v[i]) < 1e-9 && std::abs(lon.v[i]) < 1e-9)
    {
      return false;  // null island: an uninitialised receiver
    }
    return !fix.valid() || i >= fix.v.size() || fix.v[i] >= 3.0;
  };
  double distanceKm = 0.0;
  double maxFromStart = 0.0;
  size_t previous = SIZE_MAX;
  size_t origin = SIZE_MAX;
  for (size_t i = 0; i < count; ++i)
  {
    if (!usable(i))
    {
      continue;
    }
    if (origin == SIZE_MAX)
    {
      origin = i;
    }
    if (!ctx.includeTime(lat.t[i])) continue;
    if (previous != SIZE_MAX && ctx.flightIndex(lat.t[i]) == ctx.flightIndex(lat.t[previous]))
    {
      // Equirectangular approximation - plenty for a flight-sized path.
      const double meanLat = (lat.v[i] + lat.v[previous]) / 2.0 * PI / 180.0;
      const double dLat = (lat.v[i] - lat.v[previous]) * PI / 180.0;
      const double dLon = (lon.v[i] - lon.v[previous]) * PI / 180.0 * std::cos(meanLat);
      distanceKm += 6371.0 * std::sqrt(dLat * dLat + dLon * dLon);
    }
    // Measured from the first fix, not the previous one.
    {
      const double meanLat = (lat.v[i] + lat.v[origin]) / 2.0 * PI / 180.0;
      const double dLat = (lat.v[i] - lat.v[origin]) * PI / 180.0;
      const double dLon = (lon.v[i] - lon.v[origin]) * PI / 180.0 * std::cos(meanLat);
      maxFromStart = std::max(maxFromStart, 6371000.0 * std::sqrt(dLat * dLat + dLon * dLon));
    }
    previous = i;
  }

  if (origin == SIZE_MAX || previous == SIZE_MAX)
  {
    section.summary = "No usable position fixes in the analysis window.";
    return;
  }

  // Ground track as a plan view, in metres relative to the first usable
  // fix - the one chart in the report that is not against time, and the
  // one the report opens with.
  {
    Chart track;
    track.title = "Ground track";
    track.xLabel = "east (m)";
    track.yLabel = "north (m)";
    track.equalAxes = true;

    ChartSeries path;
    path.name = "track";
    for (size_t i = 0; i < count; ++i)
    {
      if (!usable(i) || origin == SIZE_MAX)
      {
        continue;
      }
      constexpr double kMetresPerDegree = 111320.0;
      path.x.push_back((lon.v[i] - lon.v[origin]) * kMetresPerDegree * std::cos(lat.v[origin] * PI / 180.0));
      path.y.push_back((lat.v[i] - lat.v[origin]) * kMetresPerDegree);
    }
    if (path.x.size() > 1)
    {
      track.series.append(path);
      section.charts.append(track);
    }
  }

  addMetric(section, "Ground track", distanceKm, 3, "km");
  addMetric(section, "Maximum distance from first fix", maxFromStart, 0, "m");
  if (alt.valid())
  {
    const Stats stats = statsOf(ctx.inFlight(alt));
    addMetric(section, "GPS altitude range", stats.max - stats.min, 1, "m");
    addChart(section, "GPS altitude", "m", { seriesFrom("altitude", alt) });
  }
  section.severity = Severity::Info;
  section.summary = QString("%1 km flown, %2 m from the start point.")
                        .arg(distanceKm, 0, 'f', 2)
                        .arg(maxFromStart, 0, 'f', 0);
}
}  // namespace loganalysis
