#include "log_analyzers.h"

#include "flight_modes.h"
#include "math_constants.h"

#include <QMap>
#include <algorithm>
#include <cmath>
#include <limits>

namespace loganalysis
{
namespace
{
constexpr double missing = std::numeric_limits<double>::quiet_NaN();
constexpr double degrees = 180.0 / PI;

QString fmt(double v, int digits = 2)
{
  return std::isfinite(v) ? QString::number(v, 'f', digits) : "N/A";
}

Signal read(const Context& ctx, Section& section, std::initializer_list<SignalRef> refs)
{
  Signal s = ctx.signal(refs);
  if (!s.valid() || !std::is_sorted(s.t.begin(), s.t.end())) return {};
  section.sources.append(s.source);
  return s;
}

// Hold only past samples from the same flight. Preserve NaN setpoints as
// explicit interruptions. Bounded ages prevent comparisons across outages.
double sample(const Signal& s, double t, double minTime, double maxAge)
{
  auto it = std::upper_bound(s.t.begin(), s.t.end(), t);
  if (it == s.t.begin()) return missing;
  --it;
  if (*it < minTime || t - *it > maxAge) return missing;
  const double v = s.v[it - s.t.begin()];
  return std::isfinite(v) ? v : missing;
}

struct Point
{
  double time, actual, target, error;
  int flight;
  QString mode;
  size_t sampleIndex;
};

struct Bucket
{
  std::vector<double> errors;
  double squared = 0;
  double peak = -1;
  double peakTime = 0;
  void add(const Point& p)
  {
    errors.push_back(p.error);
    squared += p.error * p.error;
    if (p.error > peak)
    {
      peak = p.error;
      peakTime = p.time;
    }
  }
  double rms() const { return errors.empty() ? missing : std::sqrt(squared / errors.size()); }
};

QString modeAt(const Signal& modes, double time, bool dataflash)
{
  const double value = sample(modes, time, 0, dataflash ? std::numeric_limits<double>::infinity() : 1.5);
  return std::isfinite(value) && value >= 0 && value <= 255 ? flightModeName(int(value), dataflash) : "Unknown";
}

std::vector<Point> pitchPairs(const Context& ctx, const Signal& modes, Section& section)
{
  const Signal pitch = read(ctx, section, { { "vehicle_attitude", "/q_euler/pitch_deg" }, { "ATT", "/Pitch" } });
  const Signal target = read(ctx, section, { { "vehicle_attitude_setpoint", "/pitch_body", degrees }, { "ATT", "/DesPitch" } });
  std::vector<Point> pairs;
  for (size_t i = 0; i < pitch.size(); ++i)
  {
    const double t = pitch.t[i];
    const int f = ctx.flightIndex(t);
    if (f < 0 || !std::isfinite(pitch.v[i])) continue;
    const double command = sample(target, t, ctx.flights()[f].start, 0.25);
    if (!std::isfinite(command)) continue;
    pairs.push_back({ t, pitch.v[i], command, std::abs(pitch.v[i] - command), f,
                      modeAt(modes, t, ctx.isDataflash()), i });
  }
  return pairs;
}

void peakReview(const Context& ctx, Section& section, const std::vector<Point>& pairs)
{
  if (pairs.empty()) return;
  const Signal vx = read(ctx, section, { { "vehicle_local_position", "/vx" }, { "XKF1[0]", "/VN" } });
  const Signal vy = read(ctx, section, { { "vehicle_local_position", "/vy" }, { "XKF1[0]", "/VE" } });
  const Signal volts = read(ctx, section, { { "battery_status", "/voltage_filtered_v" },
                                            { "battery_status", "/voltage_v" }, { "BAT[0]", "/Volt" } });
  AnalysisTable peaks{
    "Largest pitch deviations in separate time windows",
    { "Flight", "Peak (s)", "Mode", "Cmd / actual", "Error", "Before", "After", "Speed", "Pack V", "Span (s)" },
    { 7, 11, 12, 15, 9, 9, 8, 10, 9, 10 }, {},
    "Angles in degrees. Before and after are mean absolute errors over 2 s on each side, excluding the peak "
    "(at least 5 samples). Speed in m/s and pack voltage use the last observation within 0.5 s. "
    "Span is the time between the first and last consecutive samples at or above half the peak error. "
    "Missing pairs and gaps over 250 ms break a span. A single sample has no measurable span."
  };
  std::vector<Point> selected;
  for (int n = 0; n < 5; ++n)
  {
    const Point* best = nullptr;
    for (const auto& p : pairs)
    {
      if (best && best->error >= p.error) continue;
      if (std::any_of(selected.begin(), selected.end(), [&](const Point& prior) {
        return prior.flight == p.flight && std::abs(prior.time - p.time) < 5;
      })) continue;
      best = &p;
    }
    if (!best) break;
    selected.push_back(*best);
    if (best->error == 0) break;
    // Measure the observed half-height span without interpolating threshold
    // crossings or bridging invalid commands, clock reversals or flights.
    const auto connected = [&](const Point& a, const Point& b) {
      return a.flight == b.flight && b.sampleIndex == a.sampleIndex + 1 &&
             b.time > a.time && b.time - a.time <= 0.25 &&
             std::min(a.error, b.error) >= best->error / 2;
    };
    auto left = best;
    auto right = best;
    while (left > pairs.data() && connected(left[-1], *left)) --left;
    while (right < &pairs.back() && connected(*right, right[1])) ++right;
    const double t = best->time;
    const double start = ctx.flights()[best->flight].start;
    std::vector<double> before, after;
    for (const auto& p : pairs)
    {
      if (p.flight != best->flight || std::abs(p.time - t) > 2 || p.time == t) continue;
      (p.time < t ? before : after).push_back(p.error);
    }
    const double speed = std::hypot(sample(vx, t, start, 0.5), sample(vy, t, start, 0.5));
    peaks.rows.append(QStringList{ QString::number(best->flight + 1), fmt(t, 3), best->mode,
        fmt(best->target, 1) + " / " + fmt(best->actual, 1), fmt(best->error, 1),
        before.size() >= 5 ? fmt(statsOf(before).mean) : "N/A", after.size() >= 5 ? fmt(statsOf(after).mean) : "N/A",
        fmt(speed), fmt(sample(volts, t, start, 0.5)),
        left == right ? "N/A" : fmt(right->time - left->time, 3) });
  }
  if (peaks.rows.isEmpty()) return;
  section.tables.append(peaks);

  const auto& peak = selected.front();
  Chart chart;
  chart.title = QString("Flight %1   /   Pitch tracking near %2 s   /   %3")
      .arg(peak.flight + 1).arg(fmt(peak.time, 3)).arg(peak.mode);
  chart.xLabel = "seconds relative to peak";
  chart.yLabel = "deg";
  ChartSeries measured, command;
  measured.name = "pitch";
  command.name = "command";
  command.style = ChartStyle::Dashed;
  for (const auto& p : pairs)
  {
    if (p.flight != peak.flight || std::abs(p.time - peak.time) > 5) continue;
    const double x = p.time - peak.time;
    if (!measured.x.empty() && x - measured.x.back() > 0.25)
    {
      measured.x.push_back(x);
      measured.y.push_back(missing);
      command.y.push_back(missing);
    }
    measured.x.push_back(x);
    measured.y.push_back(p.actual);
    command.y.push_back(p.target);
  }
  command.x = measured.x;
  if (measured.x.size() >= 5)
  {
    chart.series = { measured, command };
    section.charts.append(chart);
  }
}
}  // namespace

void analyzeTrackingReview(Context& ctx, Section& section)
{
  const auto modes = read(ctx, section, { { "vehicle_status", "/nav_state" }, { "MODE", "/Mode" } });
  const auto pairs = pitchPairs(ctx, modes, section);
  if (pairs.empty())
  {
    section.summary = "No airborne pitch and command pairs within the alignment window.";
    return;
  }
  QVector<Bucket> flights(ctx.flights().size());
  QMap<QString, Bucket> groups;
  double total = 0;
  for (const auto& p : pairs)
  {
    flights[p.flight].add(p);
    groups[p.mode].add(p);
    total += p.error * p.error;
  }
  AnalysisTable table{
    "Pitch tracking by flight and mode",
    { "Group", "Pairs", "RMS (deg)", "P95 (deg)", "Max (deg)", "Peak (s)", "Error share" },
    { 19, 10, 14, 14, 14, 14, 15 }, {},
    "Absolute error P95 and RMS use commands up to 250 ms old within the same flight. Share is the fraction "
    "of total squared pitch error. Flights and modes are two separate views of the same observations. "
    "Longer records have more influence. Compare sample counts before ranking."
  };
  const auto append = [&](const QString& label, const Bucket& bucket) {
    const bool any = !bucket.errors.empty();
    table.rows.append(QStringList{ label, QString::number(bucket.errors.size()), fmt(bucket.rms()),
      any ? fmt(percentile(bucket.errors, 0.95)) : "N/A", any ? fmt(bucket.peak) : "N/A",
      any ? fmt(bucket.peakTime, 3) : "N/A", total > 0 && any ? fmt(100 * bucket.squared / total, 1) + "%" : "N/A" });
  };
  for (int i = 0; i < flights.size(); ++i) append(QString("Flight %1").arg(i + 1), flights[i]);
  for (auto it = groups.cbegin(); it != groups.cend(); ++it) append(it.key(), it.value());
  section.tables.append(table);
  const auto top = std::max_element(flights.cbegin(), flights.cend(),
                                    [](const Bucket& a, const Bucket& b) { return a.squared < b.squared; });
  section.summary = total > 0 ? QString("Flight %1 contributed %2% of squared pitch error from %3% of the paired samples. "
                                       "Its peak deviation was %4 deg at %5 s.")
      .arg(top - flights.cbegin() + 1).arg(fmt(100 * top->squared / total, 1))
      .arg(fmt(100.0 * top->errors.size() / pairs.size(), 1)).arg(fmt(top->peak)).arg(fmt(top->peakTime, 3))
      : QString("All %1 paired pitch samples matched the command.").arg(pairs.size());
  section.severity = Severity::Info;
  // Compare per-sample error separately from the total error contribution.
  const Bucket* highest = nullptr;
  for (const auto& flight : flights)
    if (!flight.errors.empty() && (!highest || flight.rms() > highest->rms())) highest = &flight;
  if (highest && total > 0)
    section.tables[0].note.prepend(QString("Flight %1 had the highest RMS error (%2 deg across %3 pairs). ")
        .arg(highest - flights.constData() + 1).arg(fmt(highest->rms())).arg(highest->errors.size()));
  peakReview(ctx, section, pairs);
}

void analyzeEnergyReview(Context& ctx, Section& section)
{
  const auto volts = read(ctx, section, { { "battery_status", "/voltage_filtered_v" },
                                          { "battery_status", "/voltage_v" }, { "BAT[0]", "/Volt" } });
  const auto amps = read(ctx, section, { { "battery_status", "/current_filtered_a" },
                                         { "battery_status", "/current_a" }, { "BAT[0]", "/Curr" } });
  section.summary = "No continuous airborne voltage and current pairs on the first battery.";
  if (!ctx.hasFlightWindow() || !volts.valid() || volts.t != amps.t) return;
  const auto modes = read(ctx, section, { { "vehicle_status", "/nav_state" }, { "MODE", "/Mode" } });
  struct Usage
  {
    double seconds = 0, joules = 0, charge = 0, peak = -1, time = 0;
    double voltage = 0, current = 0;
  };
  QVector<Usage> flights(ctx.flights().size());
  // Integrate the mean of paired power samples at each distinct timestamp.
  // The time between flights and holes in telemetry carry no energy estimate.
  double previousTime = 0, previousPower = 0, previousAmps = 0;
  int previousFlight = -1;
  for (size_t i = 0; i < volts.size(); )
  {
    const double t = volts.t[i];
    const int flight = ctx.flightIndex(t);
    double watts = 0, current = 0, voltage = 0;
    int count = 0;
    do
    {
      const double v = volts.v[i], a = amps.v[i];
      if (v > 0 && a >= 0 && std::isfinite(v * a))
      {
        watts += v * a;
        voltage += v;
        current += a;
        ++count;
      }
      ++i;
    } while (i < volts.size() && volts.t[i] == t);
    if (flight < 0 || !count)
    {
      previousFlight = -1;
      continue;
    }
    watts /= count;
    current /= count;
    auto& u = flights[flight];
    if (watts > u.peak)
    {
      u.peak = watts;
      u.time = t;
      u.voltage = voltage / count;
      u.current = current;
    }
    const double dt = t - previousTime;
    if (flight == previousFlight && dt > 0 && dt <= 1)
    {
      u.seconds += dt;
      u.joules += dt * (watts + previousPower) / 2;
      u.charge += dt * (current + previousAmps) / 2;
    }
    previousTime = t;
    previousPower = watts;
    previousAmps = current;
    previousFlight = flight;
  }
  AnalysisTable table{
    "Electrical demand by flight",
    { "Flight", "Coverage", "Wh", "mAh", "Mean W", "Peak W", "Peak (s)", "Wh/min" },
    { 9, 14, 12, 13, 13, 13, 13, 13 }, {},
    "First pack only. Trapezoidal integration of nonnegative current and paired voltage. "
    "Duplicate timestamps are averaged. Intervals longer than 1 s and ground time are excluded. "
    "Coverage is integrated time divided by flight duration. Missing energy is not extrapolated."
  };
  AnalysisTable demand{
    "Peak electrical load and mode history",
    { "Flight", "Peak (s)", "Power (W)", "Pack V", "Current (A)", "Mode", "Previous mode", "Since change (s)" },
    { 8, 11, 12, 10, 13, 14, 16, 16 }, {},
    "Voltage, current and power are separate means for the peak timestamp. Mode is the last recorded state. "
    "Elapsed time is relative to the most recent observed mode transition in that flight. Timing alone cannot establish a cause."
  };
  QVector<QPair<double, QString>> transitions;
  QString priorMode;
  for (size_t i = 0; i < modes.size(); ++i)
  {
    const QString mode = modeAt(modes, modes.t[i], ctx.isDataflash());
    if (mode != priorMode) transitions.append({ modes.t[i], mode });
    priorMode = mode;
  }
  double seconds = 0, joules = 0, charge = 0;
  double highest = -1;
  QString peakNote;
  for (int i = 0; i < flights.size(); ++i)
  {
    const auto& u = flights[i];
    const auto& f = ctx.flights()[i];
    const double power = u.seconds ? u.joules / u.seconds : missing;
    if (u.seconds)
    {
      const QString mode = modeAt(modes, u.time, ctx.isDataflash());
      QString previous = "N/A", elapsed = "N/A";
      for (int j = transitions.size() - 1; j > 0 && mode != "Unknown"; --j)
      {
        if (transitions[j].first > u.time) continue;
        if (transitions[j].first >= f.start)
        {
          previous = transitions[j - 1].second;
          elapsed = fmt(u.time - transitions[j].first);
        }
        break;
      }
      if (u.peak > highest)
      {
        highest = u.peak;
        peakNote = QString(" Flight %1 had the highest sampled demand at %2 s (%3 W, %4 A).")
                       .arg(i + 1).arg(fmt(u.time, 3)).arg(fmt(u.peak, 1)).arg(fmt(u.current));
        if (elapsed != "N/A")
          peakNote += QString(" The %1 to %2 transition preceded it by %3 s.").arg(previous, mode, elapsed);
      }
      demand.rows.append(QStringList{ QString::number(i + 1), fmt(u.time, 3), fmt(u.peak, 1), fmt(u.voltage),
                                      fmt(u.current), mode, previous, elapsed });
    }
    seconds += u.seconds;
    joules += u.joules;
    charge += u.charge;
    table.rows.append(QStringList{ QString::number(i + 1), fmt(100 * u.seconds / (f.end - f.start), 1) + "%",
      u.seconds ? fmt(u.joules / 3600) : "N/A", u.seconds ? fmt(u.charge / 3.6, 1) : "N/A", fmt(power, 1),
      u.seconds ? fmt(u.peak, 1) : "N/A", u.seconds ? fmt(u.time) : "N/A", fmt(power / 60) });
  }
  if (!seconds) return;
  section.tables.append(table);
  section.tables.append(demand);
  section.severity = Severity::Info;
  section.summary = QString("Recorded airborne consumption was %1 Wh (%2 mAh) over %3 s, covering %4% of airborne time. "
                            "Mean electrical demand during observed intervals was %5 W.")
      .arg(fmt(joules / 3600)).arg(fmt(charge / 3.6, 0)).arg(fmt(seconds, 1))
      .arg(fmt(100 * seconds / ctx.airborneSeconds(), 1)).arg(fmt(joules / seconds, 1));
  section.summary += peakNote;
}

void analyzeRpmReview(Context& ctx, Section& section)
{
  section.summary = "No synchronized multi-ESC and velocity samples available for comparison.";
  if (!ctx.hasFlightWindow()) return;
  const auto count = read(ctx, section, { { "esc_status", "/esc_count" } });
  if (!count.valid()) return;
  const double reported = statsOf(count.v).max;
  if (reported < 2 || reported > 8 || reported != std::floor(reported)) return;
  const int n = int(reported);
  QVector<Signal> rpm;
  for (int i = 0; i < n; ++i)
  {
    const auto field = QString("/esc.%1/esc_rpm").arg(i, 2, 10, QChar('0'));
    auto stream = read(ctx, section, { { "esc_status", qPrintable(field) } });
    if (stream.t != count.t) return;
    rpm.append(std::move(stream));
  }
  const auto vx = read(ctx, section, { { "vehicle_local_position", "/vx" } });
  const auto vy = read(ctx, section, { { "vehicle_local_position", "/vy" } });
  const auto vz = read(ctx, section, { { "vehicle_local_position", "/vz" } });
  if (!vx.valid() || !vy.valid() || !vz.valid()) return;

  struct Group
  {
    int samples = 0;
    double sums[8]{};
    std::vector<double> spreads;
  };
  Group slow, moving;
  QVector<Group> byFlight(ctx.flights().size());
  for (size_t i = 0; i < count.size(); ++i)
  {
    const double t = count.t[i];
    const int flight = ctx.flightIndex(t);
    if (flight < 0 || count.v[i] != n) continue;
    const auto& f = ctx.flights()[flight];
    const double speed = std::hypot(sample(vx, t, f.start, 0.25), sample(vy, t, f.start, 0.25));
    const double vertical = sample(vz, t, f.start, 0.25);
    if (!std::isfinite(speed) || !std::isfinite(vertical)) continue;
    double low = std::numeric_limits<double>::infinity(), high = 0, sum = 0;
    for (const auto& channel : rpm)
    {
      const double v = channel.v[i];
      if (!std::isfinite(v) || v <= 0) { sum = 0; break; }
      low = std::min(low, v);
      high = std::max(high, v);
      sum += v;
    }
    if (sum <= 0) continue;
    const bool lowSpeed = speed <= 1.0 && std::abs(vertical) <= 0.5;
    const auto update = [&](Group& group) {
      ++group.samples;
      for (int j = 0; j < n; ++j) group.sums[j] += rpm[j].v[i];
      group.spreads.push_back(100 * n * (high - low) / sum);
    };
    if (lowSpeed)
    {
      update(slow);
      update(byFlight[flight]);
    }
    else update(moving);
  }
  AnalysisTable comparison{
    "RPM distribution under different motion conditions",
    { "Condition", "Samples", "Lowest mean", "Highest mean", "Mean spread", "Median", "P95" },
    { 21, 10, 17, 17, 14, 10, 11 }, {},
    "Low speed requires horizontal speed <= 1 m/s and absolute vertical speed <= 0.5 m/s. "
    "Only synchronized sets with positive RPM on all ESCs and velocity no older than 250 ms are used. "
    "Mean spread is the range of ESC means divided by their average. Median and P95 describe instantaneous spreads."
  };
  const auto append = [&](const QString& label, const Group& group) {
    if (!group.samples) return;
    const auto bounds = std::minmax_element(group.sums, group.sums + n);
    double sum = 0;
    for (int j = 0; j < n; ++j) sum += group.sums[j];
    const auto channel = [&](const double* value) {
      return QString("ESC %1 / %2").arg(value - group.sums + 1).arg(fmt(*value / group.samples, 0));
    };
    comparison.rows.append(QStringList{ label, QString::number(group.samples), channel(bounds.first), channel(bounds.second),
      fmt(100 * n * (*bounds.second - *bounds.first) / sum, 1) + "%",
      fmt(percentile(group.spreads, 0.5), 1) + "%", fmt(percentile(group.spreads, 0.95), 1) + "%" });
  };
  append("All low speed", slow);
  append("Other motion", moving);
  for (int i = 0; i < byFlight.size(); ++i) append(QString("Flight %1 low speed").arg(i + 1), byFlight[i]);
  if (comparison.rows.isEmpty()) return;
  section.tables.append(comparison);
  section.severity = Severity::Info;
  section.summary = QString("Compared %1 low-speed and %2 other airborne samples across %3 ESCs.")
                        .arg(slow.samples).arg(moving.samples).arg(n);
  if (slow.samples && moving.samples)
    section.summary += QString(" Mean RPM spread was %1 at low speed and %2 during other motion.")
                           .arg(comparison.rows[0][4], comparison.rows[1][4]);
  int matching = 0, eligible = 0;
  const auto rank = [n](const Group& group) {
    const auto bounds = std::minmax_element(group.sums, group.sums + n);
    return std::make_pair(int(bounds.first - group.sums), int(bounds.second - group.sums));
  };
  const auto baseline = rank(slow);
  for (const Group& group : byFlight)
  {
    if (group.samples < 20) continue;
    ++eligible;
    if (rank(group) == baseline && group.sums[baseline.first] < group.sums[baseline.second]) ++matching;
  }
  if (matching)
    section.summary += QString(" ESC %1 had the lowest and ESC %2 the highest mean in %3 of %4 flights with "
                               "at least 20 low-speed samples. Verify channel mapping and load distribution "
                               "before assigning a mechanical cause.")
                           .arg(baseline.first + 1).arg(baseline.second + 1).arg(matching).arg(eligible);
}
}  // namespace loganalysis
