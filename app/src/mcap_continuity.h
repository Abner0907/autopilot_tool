#pragma once

#include <QJsonDocument>
#include <QString>
#include <array>
#include <limits>
#include <map>
#include <vector>

namespace continuity
{
constexpr double absent = std::numeric_limits<double>::quiet_NaN();

struct Sample
{
  quint64 log = 0;
  qint64 mono = -1;
  qint64 seq = -1;
  double t = 0;
  double dt = absent;
  bool suspect = false;
};

struct Event
{
  double start, end;
  QString kinds;
  double dt = absent;
  qint64 before = -1, after = -1, missing = -1, estimated = -1;
  bool gap() const;
};

struct Stream
{
  QString topic, label, clock, counter;
  bool imu = false;
  std::vector<Sample> samples;
  std::vector<std::array<double, 6>> axes;
  std::vector<Event> events;
  double period = absent, limit = absent, rate = absent, p99 = absent, maximum = absent;
  int gaps = 0, shortIntervals = 0, faults = 0, duplicates = 0, resets = 0;
  int suspect = 0, invalidJson = 0, monoCount = 0, seqCount = 0, known = 0, seqGaps = 0;
  qint64 missing = 0, estimated = 0;
  QString missingText() const;
};

// File-order diagnostics use log time for the common axis, even when the
// plotter is using publish time or has imported only a subset of the topics.
struct Settings
{
  QString imuTopic = "/imu/data";
  double imuHz = 0, cameraHz = 0, imuGap = 0, cameraGap = 0;
};

class Report
{
public:
  Settings settings;
  void channel(const QString& topic);
  bool observes(const QString& topic) const { return _streams.count(topic) != 0; }
  void message(const QString& topic, quint64 log, quint32 seq, const QJsonDocument& doc);
  void finish();
  double duration() const { return seconds(_last); }
  const std::map<QString, Stream>& streams() const { return _streams; }
  bool limited() const { return _limited; }

private:
  double seconds(quint64 stamp) const { return (stamp - _first) * 1e-9; }
  quint64 _first = std::numeric_limits<quint64>::max(), _last = 0;
  size_t _count = 0;
  bool _limited = false;
  std::map<QString, Stream> _streams;
  // DMA, trigger, frame ID, recorder ID. Select one source for the entire stream.
  std::map<QString, std::vector<std::array<qint64, 4>>> _ids;
};

QString csvRow(const Stream& stream, const Event& event, bool includeImuSource = false);
}  // namespace continuity
