#include "vio_replay.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QProcess>
#include <QTimer>
#include <algorithm>
#include <iterator>
#include <array>
#include <cmath>
#include <limits>
#include <unordered_map>
#ifdef ATHENA_HAS_ZSTD
#include <zstd.h>
#endif

namespace
{
constexpr int blockSize = 128 * 1024;
constexpr double missing = std::numeric_limits<double>::quiet_NaN();
using Pose = std::array<double, 9>;
const char* const fields[] = {"x_m", "y_m", "z_m", "vx_mps", "vy_mps", "vz_mps", "roll_deg", "pitch_deg", "yaw_deg"};

// Optional measurements share a physical quantity but use different keys
// in Octopus MCAP and replay JSON. A missing measurement is never zero.
struct Diagnostic
{
  const char* name;
  const char* recorded;
  const char* replay;
  int axis = -1;
};
constexpr Diagnostic diagnostics[] = {
    {"gyro_bias_x_radps", "/gyro_bias[0]", "bg", 0},
    {"gyro_bias_y_radps", "/gyro_bias[1]", "bg", 1},
    {"gyro_bias_z_radps", "/gyro_bias[2]", "bg", 2},
    {"accel_bias_x_mps2", "/accel_bias[0]", "ba", 0},
    {"accel_bias_y_mps2", "/accel_bias[1]", "ba", 1},
    {"accel_bias_z_mps2", "/accel_bias[2]", "ba", 2},
    {"sigma_x_m", "/pos_std[0]", "pos_std", 0},
    {"sigma_y_m", "/pos_std[1]", "pos_std", 1},
    {"sigma_z_m", "/pos_std[2]", "pos_std", 2},
    {"health", "/health_score", "h"},
    {"MSCKF", "/msckf_accepted", "msckf"},
    {"landmarks", "/landmarks", "lm"},
    {"clones", "/clones", "clones"},
    {"ZUPT", "/zupt", "zupt"},
    {"control_valid", "/control_output_valid", "ctrl"},
};
using Measurements = std::array<double, std::size(diagnostics)>;

struct Pair
{
  uint64_t usec;
  Pose recorded, replay{};
  Measurements original{}, current{};
  bool matched = false;
};

// Qt 5 JSON and MCAP columns both store numbers as doubles. Never round
// nanosecond identifiers to the nearest representable *different* frame.
bool validStamp(double ns)
{
  return ns > 0 && ns < 9007199254740992. && std::floor(ns) == ns;
}

bool validPose(const Pose& pose)
{
  for (double v : pose)
    if (!std::isfinite(v))
      return false;
  return true;
}
} // namespace

struct VioReplay::State
{
  QProcess process;
  QFile file;
  QByteArray pending, messages;
  QJsonObject report;
  std::vector<Pair> pairs;
  std::unordered_map<qint64, size_t> byStamp;
  int frames = 0, matched = 0, summary = -1, percent = -1;
  bool done = false, eof = false, compressed = false;
#ifdef ATHENA_HAS_ZSTD
  std::unique_ptr<ZSTD_DStream, decltype(&ZSTD_freeDStream)> decoder{nullptr, ZSTD_freeDStream};
  QByteArray input;
  size_t pos = 0;
#endif

  QString index(const LogSource::Timeseries& odom)
  {
    auto column = [&](const std::string& name) -> const std::vector<double>* {
      for (const auto& field : odom.data)
        if (field.first == name && field.second.size() == odom.timestamps.size())
          return &field.second;
      return nullptr;
    };
    const auto* visual = column("/is_visual_posterior");
    const auto* stamp = column("/input_stamp_ns");
    const std::vector<double>* values[9];
    int k = 0;
    for (const char* group : {"/position", "/velocity", "/rpy_deg"})
      for (int i = 0; i < 3; ++i)
        values[k++] = column(std::string(group) + "[" + std::to_string(i) + "]");
    if (!visual || !stamp || std::find(std::begin(values), std::end(values), nullptr) != std::end(values))
      return "Expected Octopus /vio/odom visual poses, timestamps, position, velocity and RPY.";

    std::array<const std::vector<double>*, std::size(diagnostics)> optional;
    for (size_t j = 0; j < optional.size(); ++j)
      optional[j] = column(diagnostics[j].recorded);

    // MCAP log/publish time is for display. The engine uses monotonic
    // exposure time. Join only camera posteriors, never propagated IMU poses.
    for (size_t i = 0; i < odom.timestamps.size(); ++i)
    {
      if ((*visual)[i] != 1 || !validStamp((*stamp)[i]))
        continue;
      Pair pair{odom.timestamps[i], {}};
      for (size_t j = 0; j < pair.recorded.size(); ++j)
        pair.recorded[j] = (*values[j])[i];
      for (size_t j = 0; j < optional.size(); ++j)
        pair.original[j] = optional[j] ? (*optional[j])[i] : missing;
      if (!validPose(pair.recorded))
        continue;
      if (!byStamp.emplace(qint64((*stamp)[i]), pairs.size()).second)
        return "Ambiguous /vio/odom visual timestamps. Check for a clock reset.";
      pairs.push_back(pair);
    }
    return pairs.empty() ? "No valid visual posteriors in /vio/odom." : QString();
  }

  QString consume(const QByteArray& line)
  {
    // Octopus also writes startup diagnostics to stdout.
    if (!line.startsWith('{'))
    {
      if (!line.isEmpty())
        messages = line.left(500);
      return {};
    }
    const auto obj = QJsonDocument::fromJson(line).object();
    const QString type = obj["type"].toString();
    if (type.isEmpty() || summary >= 0)
      return "Invalid replay JSON output.";
    if (type == "summary")
    {
      summary = obj["frames_init"].toInt(-1);
      report = obj;
      return {};
    }
    if (type != "frame" || !obj["init"].toBool())
      return {};
    ++frames;
    const double ns = obj["stamp_ns"].toDouble();
    if (!validStamp(ns))
      return "Invalid replay frame timestamp.";
    const auto it = byStamp.find(qint64(ns));
    if (it == byStamp.end())
      return {};
    auto& pair = pairs[it->second];
    if (pair.matched)
      return "Duplicate replay frame timestamp.";
    size_t j = 0;
    for (const char* field : {"p", "v", "rpy"})
    {
      const auto a = obj[field].toArray();
      for (int i = 0; i < 3; ++i)
        pair.replay[j++] = a.at(i).toDouble(missing);
    }
    if (!validPose(pair.replay))
      return "Invalid replay position, velocity or RPY.";
    for (size_t i = 0; i < pair.current.size(); ++i)
    {
      const auto& field = diagnostics[i];
      auto value = obj[field.replay];
      const QJsonValue sample = field.axis < 0 ? value : value.toArray().at(field.axis);
      pair.current[i] = sample.isBool() ? double(sample.toBool()) : sample.toDouble(missing);
    }
    pair.matched = true;
    ++matched;
    return {};
  }
};

VioReplay::VioReplay(QObject* parent) : QObject(parent), s(new State)
{
  auto& p = s->process;
  connect(&p, &QProcess::started, this, &VioReplay::pump);
  connect(&p, &QProcess::bytesWritten, this, &VioReplay::pump);
  connect(&p, &QProcess::readyReadStandardOutput, this, &VioReplay::readOutput);
  connect(&p, &QProcess::readyReadStandardError, this, [this] {
    s->messages = (s->messages + s->process.readAllStandardError()).right(500);
  });
  connect(&p, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
    if (error == QProcess::FailedToStart || error == QProcess::ReadError || error == QProcess::WriteError)
      finish(s->process.errorString());
  });
  connect(&p, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
          [this](int code, QProcess::ExitStatus status) {
    readOutput();
    if (status != QProcess::NormalExit || code)
      finish(QString("Backend exited with code %1. %2").arg(code).arg(QString::fromUtf8(s->messages).trimmed()));
    else if (!s->eof || !s->pending.trimmed().isEmpty() || s->summary != s->frames)
      finish("Replay ended without a complete frame summary.");
    else if (s->matched < 2)
      finish("No usable overlap. Check that the MCAP, VOBS and rig belong to the same recording.");
    else
      finish({});
  });
}

VioReplay::~VioReplay()
{
  s->process.disconnect(this);
  if (s->process.state() != QProcess::NotRunning)
  {
    s->process.kill();
    s->process.waitForFinished(1000);
  }
}

void VioReplay::start(const QString& engine, const QString& recording, const LogSource::Timeseries& odom)
{
  const auto dir = QFileInfo(recording).absoluteDir();
  const QString rig = dir.filePath("octopus_rig.yaml");
  if (!QFileInfo(rig).isReadable() || !QFileInfo(dir.filePath("imu_calibration.yaml")).isReadable())
    return finish("Keep octopus_rig.yaml and imu_calibration.yaml next to the recording.");
#ifdef ATHENA_HAS_ZSTD
  s->compressed = dir.exists("vio_obs.vobs.zst");
#else
  s->compressed = !dir.exists("vio_obs.vobs") && dir.exists("vio_obs.vobs.zst");
#endif
  s->file.setFileName(dir.filePath(s->compressed ? "vio_obs.vobs.zst" : "vio_obs.vobs"));
  if (!s->file.open(QIODevice::ReadOnly) || s->file.size() <= 0)
    return finish("Missing or unreadable vio_obs.vobs.zst or vio_obs.vobs next to the recording.");
  if (s->compressed)
  {
#ifdef ATHENA_HAS_ZSTD
    s->decoder.reset(ZSTD_createDStream());
    if (!s->decoder || ZSTD_isError(ZSTD_initDStream(s->decoder.get())))
      return finish("Cannot initialize the VOBS decoder.");
#else
    return finish("This build has no Zstd support. Use uncompressed vio_obs.vobs.");
#endif
  }
  const auto error = s->index(odom);
  if (!error.isEmpty())
    return finish(error);
  s->process.start(engine, {"--rig", rig, "--mode", "msckf_slam"});
}

void VioReplay::pump()
{
  // Backpressure keeps the Qt write queue bounded, even for multi-GB inputs.
  if (s->done || s->eof || s->process.bytesToWrite() >= blockSize)
    return;
  QByteArray block;
#ifdef ATHENA_HAS_ZSTD
  if (s->compressed)
  {
    if (s->pos == size_t(s->input.size()))
    {
      s->input = s->file.read(blockSize);
      s->pos = 0;
    }
    block.resize(blockSize);
    ZSTD_inBuffer in{s->input.constData(), size_t(s->input.size()), s->pos};
    ZSTD_outBuffer out{block.data(), size_t(block.size()), 0};
    const auto remaining = ZSTD_decompressStream(s->decoder.get(), &out, &in);
    if (ZSTD_isError(remaining))
      return finish("Invalid Zstd observation stream.");
    s->pos = in.pos;
    block.resize(int(out.pos));
    s->eof = in.pos == in.size && s->file.atEnd() && remaining == 0;
    if (in.size == 0 && !out.pos && !s->eof)
      return finish("Truncated Zstd observation stream.");
  }
  else
#endif
  {
    block = s->file.read(blockSize);
    s->eof = s->file.atEnd();
  }
  if (s->file.error() != QFileDevice::NoError)
    return finish(s->file.errorString());
  if (!block.isEmpty() && s->process.write(block) != block.size())
    return finish("Could not send observations to the backend.");
  if (s->eof)
    s->process.closeWriteChannel();
  else if (block.isEmpty())
    QTimer::singleShot(0, this, &VioReplay::pump);
  const int percent = int(std::min(99., 100. * s->file.pos() / std::max<qint64>(1, s->file.size())));
  if (percent != s->percent)
  {
    s->percent = percent;
    emit progress(percent, s->frames);
  }
}

void VioReplay::readOutput()
{
  s->pending += s->process.readAllStandardOutput();
  int start = 0;
  while (!s->done)
  {
    const int end = s->pending.indexOf('\n', start);
    if (end < 0)
      break;
    const auto error = s->consume(s->pending.mid(start, end - start).trimmed());
    if (!error.isEmpty())
      return finish(error);
    start = end + 1;
  }
  s->pending.remove(0, start);
  if (s->pending.size() > 1024 * 1024)
    finish("Replay output line exceeds 1 MiB.");
}

void VioReplay::cancel()
{
  finish("Replay cancelled.");
}

void VioReplay::finish(const QString& error)
{
  if (s->done)
    return;
  s->done = true;
  if (s->process.state() != QProcess::NotRunning)
    s->process.kill();
  emit finished(error, s->frames, s->matched);
}

QJsonObject VioReplay::summary() const
{
  return s->report;
}

LogSource::Timeseries VioReplay::takeComparison()
{
  LogSource::Timeseries result;
  result.timestamps.reserve(s->matched);
  for (const std::string prefix : {"/Recorded/", "/Replay/"})
    for (auto field : fields)
      result.data.emplace_back(prefix + field, std::vector<double>{});
  for (auto field : {"/Delta/xy_m", "/Delta/z_m", "/Delta/yaw_deg", "/Delta/roll_deg",
                     "/Delta/pitch_deg", "/Delta/velocity_mps"})
    result.data.emplace_back(field, std::vector<double>{});
  std::vector<size_t> available;
  for (size_t i = 0; i < std::size(diagnostics); ++i)
  {
    const auto usable = [i](const Pair& p) {
      return p.matched && std::isfinite(p.original[i]) && std::isfinite(p.current[i]);
    };
    if (std::any_of(s->pairs.begin(), s->pairs.end(), usable))
    {
      available.push_back(i);
      for (const std::string prefix : {"/Recorded/", "/Replay/"})
        result.data.emplace_back(prefix + diagnostics[i].name, std::vector<double>{});
    }
  }
  for (auto& column : result.data)
    column.second.reserve(s->matched);
  for (const auto& pair : s->pairs)
  {
    if (!pair.matched)
      continue;
    result.timestamps.push_back(pair.usec);
    const auto& a = pair.recorded;
    const auto& b = pair.replay;
    size_t j = 0;
    for (auto v : a)
      result.data[j++].second.push_back(v);
    for (auto v : b)
      result.data[j++].second.push_back(v);
    result.data[j++].second.push_back(std::hypot(b[0] - a[0], b[1] - a[1]));
    result.data[j++].second.push_back(b[2] - a[2]);
    for (int axis : {8, 6, 7})
      result.data[j++].second.push_back(std::remainder(b[axis] - a[axis], 360.));
    result.data[j++].second.push_back(std::hypot(b[3] - a[3], b[4] - a[4], b[5] - a[5]));
    for (auto i : available)
    {
      result.data[j++].second.push_back(pair.original[i]);
      result.data[j++].second.push_back(pair.current[i]);
    }
  }
  return result;
}
