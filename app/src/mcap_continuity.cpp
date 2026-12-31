#include "mcap_continuity.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QRegularExpression>
#include <QStringList>
#include <algorithm>
#include <cmath>
#include <numeric>

namespace continuity
{
namespace
{
qint64 integer(const QJsonValue& v, bool positive = false, bool wide = false)
{
  if (!v.isDouble())
    return -1;
  const double n = v.toDouble();
  if (n < (positive ? 1 : 0) || n != std::floor(n) || n >= (wide ? 0x1p63 : 0x1p32))
    return -1;
  return v.toVariant().toLongLong();
}

void vector3(const QJsonValue& v, double* out)
{
  if (v.isObject())
  {
    const auto xyz = v.toObject();
    out[0] = xyz["x"].toDouble(absent);
    out[1] = xyz["y"].toDouble(absent);
    out[2] = xyz["z"].toDouble(absent);
  }
  else if (v.isArray() && v.toArray().size() == 3)
  {
    for (int i = 0; i < 3; ++i)
      out[i] = v.toArray().at(i).toDouble(absent);
  }
  else
    std::fill_n(out, 3, absent);
}

double delta(quint64 a, quint64 b)
{
  return (b >= a ? double(b - a) : -double(a - b)) * 1e-6;
}

double percentile(const std::vector<double>& sorted, double fraction)
{
  if (sorted.empty())
    return absent;
  const double position = (sorted.size() - 1) * fraction;
  const auto i = size_t(position);
  return sorted[i] + (sorted[size_t(std::ceil(position))] - sorted[i]) * (position - i);
}

void analyze(Stream& s, const Settings& opt)
{
  auto& rows = s.samples;
  const int n = int(rows.size());
  for (const auto& row : rows)
  {
    s.monoCount += row.mono > 0;
    s.seqCount += row.seq >= 0;
  }
  s.clock = !s.monoCount ? "MCAP log time" : s.monoCount == n ? "mono_ns" : "mono_ns + log fallback";
  std::vector<double> intervals;
  intervals.reserve(rows.size());
  for (int i = 1; i < n; ++i)
  {
    const auto& a = rows[i - 1];
    auto& b = rows[i];
    // Both endpoints must use the same clock.
    b.dt = a.mono > 0 && b.mono > 0 ? delta(a.mono, b.mono) : delta(a.log, b.log);
    intervals.push_back(b.dt);
  }
  std::sort(intervals.begin(), intervals.end());
  s.p99 = percentile(intervals, .99);
  if (!intervals.empty())
  {
    s.maximum = intervals.back();
    if (intervals.front() > 0)
      s.rate = 1000. * intervals.size() / std::accumulate(intervals.begin(), intervals.end(), 0.);
  }
  intervals.erase(intervals.begin(), std::upper_bound(intervals.begin(), intervals.end(), 0.));
  s.period = s.imu ? percentile(intervals, .5) : 1000. / 30.;
  const double hz = s.imu ? opt.imuHz : opt.cameraHz;
  const double gap = s.imu ? opt.imuGap : opt.cameraGap;
  if (hz > 0)
    s.period = 1000. / hz;
  s.limit = gap > 0 ? gap : 1.5 * s.period;

  int frozenEnd = 0;
  for (int i = 0; i < n; ++i)
  {
    const auto& a = rows[std::max(i - 1, 0)];
    auto& b = rows[i];
    Event e{a.t, b.t, {}, b.dt, i ? a.seq : -1, b.seq};
    QStringList issues;
    if (b.dt > 0)
      e.estimated = 0;
    if (b.dt > s.limit)
    {
      ++s.gaps;
      const double periods = std::nearbyint(b.dt / s.period);
      if (periods < 0x1p63)
        e.estimated = std::max<qint64>(0, qint64(periods) - 1);
      else
        e.estimated = -1;
      if (s.estimated < 0 || e.estimated < 0 || e.estimated > std::numeric_limits<qint64>::max() - s.estimated)
        s.estimated = -1;
      else
        s.estimated += e.estimated;
      issues << "Time gap";
    }
    if (i && a.seq >= 0 && b.seq >= 0)
    {
      ++s.known;
      const bool wrap = s.counter != "pulse_id";
      const qint64 step = wrap ? qint64(quint32(b.seq - a.seq)) : b.seq - a.seq;
      if (wrap ? step >= (1LL << 31) : step < 0)
      {
        ++s.resets;
        issues << "Seq reset/reorder";
      }
      else
      {
        e.missing = std::max<qint64>(0, step - 1);
        if (step == 0)
        {
          ++s.duplicates;
          issues << "Duplicate seq";
        }
        if (step > 1)
        {
          ++s.seqGaps;
          if (s.missing < 0 || e.missing > std::numeric_limits<qint64>::max() - s.missing)
            s.missing = -1;
          else
            s.missing += e.missing;
          issues << "Seq gap";
        }
      }
    }
    if (b.dt <= 0 || b.log < a.log)
      ++s.faults;
    if (b.dt <= 0)
      issues << "Non-increasing time";
    if (b.log < a.log)
      issues << "Log time reversed";
    if (b.dt > 0 && b.dt < s.period / 2)
    {
      ++s.shortIntervals;
      issues << "Short interval";
    }
    if (s.monoCount && b.mono < 0)
      issues << "Missing mono_ns";
    if (s.imu)
    {
      const auto& axes = s.axes[i];
      bool valid = true, fill = true;
      for (int j = 0; j < 6; ++j)
      {
        const double pattern = j < 3 ? 0x6868 * 9.80665 / 2048 : 0x6868 / 16.4 * 0.017453292519943295;
        valid &= std::isfinite(axes[j]);
        fill &= std::abs(axes[j] - pattern) <= 1e-4;
      }
      if (!valid)
        issues << "Invalid axes";
      if (fill)
        issues << "0x6868 pattern";
      if (!i || axes != s.axes[i - 1])
      {
        int end = i + 1;
        while (end < n && axes == s.axes[end])
          ++end;
        if (end - i >= 40)
        {
          if (!i || frozenEnd != i)
            issues << "Frozen axes (40+)";
          frozenEnd = end;
        }
      }
      b.suspect = !valid || fill || i < frozenEnd;
      s.suspect += b.suspect;
    }
    if (s.seqCount && b.seq < 0)
      issues << "Missing seq";
    if (!issues.isEmpty())
    {
      e.kinds = issues.join(" + ");
      s.events.push_back(std::move(e));
    }
  }
}
}  // namespace

bool Event::gap() const
{
  return kinds.contains("Time gap") || kinds.contains("other cameras");
}

QString Stream::missingText() const
{
  if (!known || missing < 0)
    return "N/A";
  return QString::number(missing) + (known + 1 < int(samples.size()) ? " (partial)" : "");
}

void Report::channel(const QString& topic)
{
  static const QRegularExpression camera("^/cam([0-9]+)/image$");
  const auto match = camera.match(topic);
  if (topic != settings.imuTopic && !match.hasMatch())
    return;
  if (_limited)
    return;
  if (_streams.size() >= 256 && !observes(topic))
  {
    _limited = true;
    _streams.clear();
    _ids.clear();
    return;
  }
  auto& stream = _streams[topic];
  stream.topic = topic;
  stream.imu = topic == settings.imuTopic;
  stream.label = stream.imu ? "IMU" : "CSI" + match.captured(1);
  stream.counter = stream.imu ? "seq" : "unavailable";
}

void Report::message(const QString& topic, quint64 log, quint32 seq, const QJsonDocument& doc)
{
  _first = std::min(_first, log);
  _last = std::max(_last, log);
  auto it = _streams.find(topic);
  if (it == _streams.end() || _limited)
    return;
  if (++_count > 2000000)
  {
    _limited = true;
    _streams.clear();
    _ids.clear();
    return;
  }
  auto& s = it->second;
  const auto obj = doc.object();
  Sample sample;
  sample.log = log;
  sample.mono = integer(obj["mono_ns"], true, true);
  sample.seq = integer(obj["seq"]);
  if (s.imu)
  {
    s.invalidJson += !doc.isObject();
    std::array<double, 6> axes;
    vector3(obj.contains("accel_mps2") ? obj["accel_mps2"] : obj["linear_acceleration"], axes.data());
    vector3(obj.contains("gyro_rads") ? obj["gyro_rads"] : obj["angular_velocity"], axes.data() + 3);
    s.axes.push_back(axes);
  }
  else
  {
    auto dma = integer(obj["dma_fsync_seq"]);
    if (!dma && obj["dma_fsync_ns"].toDouble(-1) == 0)
      dma = -1;
    _ids[topic].push_back({dma, integer(obj["pulse_id"], true, true), sample.seq, seq});
  }
  s.samples.push_back(sample);
}

void Report::finish()
{
  if (_limited)
    return;
  double start = duration(), end = 0;
  bool any = false;
  for (auto& item : _streams)
  {
    auto& s = item.second;
    for (auto& row : s.samples)
    {
      row.t = seconds(row.log);
      if (!s.imu)
      {
        start = std::min(start, row.t);
        end = std::max(end, row.t);
        any = true;
      }
    }
    if (!s.imu)
    {
      const auto& ids = _ids[item.first];
      const char* names[] = {"dma_fsync_seq", "pulse_id", "seq", "MCAP seq"};
      for (int col = 0; col < 4; ++col)
      {
        if (!std::any_of(ids.begin(), ids.end(), [col](const auto& v) {
              return v[col] >= ((col == 0 || col == 3) ? 1 : 0);
            }))
          continue;
        s.counter = names[col];
        for (size_t i = 0; i < ids.size(); ++i)
          s.samples[i].seq = ids[i][col];
        break;
      }
    }
    analyze(s, settings);
  }
  _ids.clear();
  if (!any)
  {
    start = 0;
    end = duration();
  }
  for (auto& item : _streams)
  {
    auto& s = item.second;
    if (s.imu)
      continue;
    if (s.samples.size() < 2)
    {
      s.events.push_back({start, end, s.samples.empty() ? "No frames" : "Only one frame"});
      continue;
    }
    const auto bounds = std::minmax_element(s.samples.begin(), s.samples.end(),
                                            [](const Sample& a, const Sample& b) { return a.log < b.log; });
    const double first = bounds.first->t, last = bounds.second->t;
    if ((first - start) * 1000 > s.limit)
      s.events.push_back({start, first, "Late start vs other cameras", (first - start) * 1000});
    if ((end - last) * 1000 > s.limit)
      s.events.push_back({last, end, "Early end vs other cameras", (end - last) * 1000});
  }
}

QString csvRow(const Stream& stream, const Event& e, bool includeImuSource)
{
  QStringList fields;
  if (!stream.imu || includeImuSource)
    fields << stream.topic << stream.counter;
  fields << QString::number(e.start, 'f', 9) << QString::number(e.end, 'f', 9) << e.kinds
         << (std::isfinite(e.dt) ? QString::number(e.dt, 'f', 6) : QString());
  for (auto id : {e.before, e.after, e.missing, e.estimated})
    fields << (id < 0 ? QString() : QString::number(id));
  return fields.join(',') + '\n';
}
}  // namespace continuity
