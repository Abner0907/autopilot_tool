#include "job.h"
#include "mcap_parser.h"
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLockFile>
#include <QProcess>
#include <QRegularExpression>
#include <QStandardPaths>
#include <cmath>
#include <stdexcept>
namespace calibration
{
namespace
{
void require(bool ok, const QString& why)
{
  if (!ok)
    throw std::runtime_error(why.toStdString());
}
QString file(const QString& path)
{
  require(QFileInfo(path).isFile(), "Missing file: " + path);
  return path;
}
QString number(double v)
{
  return QString::number(v, 'g', 15);
}
QString executable(const QString& path)
{
#ifdef Q_OS_WIN
  return path + ".exe";
#else
  return path;
#endif
}
} // namespace
Job::Job(const QString& t, const QJsonObject& inputs, QObject* p) : QThread(p), task(t), q(inputs) {}
Job::~Job()
{
  requestInterruption();
  wait();
}
QString Job::str(const QString& name) const
{
  return q.value(name).toString().trimmed();
}

QJsonObject Job::invoke(const QString& program, QStringList args, const QByteArray& input)
{
  require(!isInterruptionRequested(), "Cancelled");
  QProcess child;
  child.setProcessChannelMode(QProcess::MergedChannels);
  child.start(program, args);
  require(child.waitForStarted(), program + " — " + child.errorString());
  if (!input.isEmpty())
    child.write(input);
  child.closeWriteChannel();
  QByteArray pending;
  QJsonDocument reply;
  const QRegularExpression gridLine("^AprilGrid ([0-9]+)/([0-9]+)$");
  do
  {
    if (isInterruptionRequested())
    {
      child.kill();
      child.waitForFinished();
      throw std::runtime_error("Cancelled");
    }
    child.waitForReadyRead(100);
    pending += child.readAll();
    if (child.state() == QProcess::NotRunning)
      pending += '\n';
    int end;
    while ((end = pending.indexOf('\n')) >= 0)
    {
      auto line = pending.left(end).trimmed();
      pending.remove(0, end + 1);
      if (line.startsWith("@athena "))
        reply = QJsonDocument::fromJson(line.mid(8));
      else if (line.startsWith("@phase "))
      {
        const auto title = calibrationStage + " · " + QString::fromUtf8(line.mid(7));
        emit phase(title);
        emit message(title);
      }
      else if (!line.isEmpty())
      {
        const auto text = QString::fromUtf8(line);
        if (line.startsWith("Checking repeatability on the "))
          emit phase(calibrationStage + " · " + text);
        const auto match = gridLine.match(text);
        if (match.hasMatch())
        {
          const int done = match.captured(1).toInt(), total = match.captured(2).toInt();
          if (total > 0 && done <= total)
            emit detectionProgress(done, total);
        }
        emit message(text);
      }
    }
  } while (child.state() != QProcess::NotRunning);
  if (reply.object().contains("error"))
    throw std::runtime_error(reply.object()["error"].toString().toStdString());
  require(child.exitStatus() == QProcess::NormalExit && child.exitCode() == 0,
          QFileInfo(program).fileName() + " failed (exit " + QString::number(child.exitCode()) +
              "). See log.");
  require(input.isEmpty() || reply.isObject(), "Invalid calibration worker response");
  return reply.object();
}
QJsonObject Job::worker(const QString& action, QJsonObject extra)
{
  for (auto it = q.constBegin(); it != q.constEnd(); ++it)
    if (!extra.contains(it.key()))
      extra.insert(it.key(), it.value());
  extra["action"] = action;
  for (auto k : extra.keys())
    if (extra.value(k).isNull())
      extra.remove(k);
  return invoke(executable(QCoreApplication::applicationDirPath() + "/AthenaCalibration"), {"--worker"},
                QJsonDocument(extra).toJson(QJsonDocument::Compact));
}
void Job::check(const QString& chain)
{
  auto report = worker("quality", {{"chain", file(chain)}});
  emit message(report["summary"].toString());
  for (auto warning : report["warnings"].toArray())
    emit message("Quality warning — " + warning.toString());
  auto errors = report["errors"].toArray();
  for (auto e : errors)
    emit message("Quality error — " + e.toString());
  require(errors.isEmpty(), "Quality check failed. Result not forwarded.");
}
QStringList Job::window(bool joint)
{
  QString key = joint ? "joint" : "stereo";
  auto a = q.value(key).toArray();
  if (a.isEmpty())
  {
    require(!joint || !restricted, "Select a verified interval for Camera-IMU.");
    return {};
  }
  double l = a.at(0).toDouble(-1), r = a.at(1).toDouble(-1);
  require(a.size() == 2 && l >= 0 && l < r && l < duration && std::isfinite(r),
          "Invalid " + key + " interval. Enter both endpoints or leave both blank.");
  if (r > duration)
  {
    r = std::floor(duration * 1000) / 1000;
    emit message("Window clipped to " + number(r) + " s");
  }
  require(l < r, "No interval within the recording.");
  q[key] = QJsonArray{l, r};
  result[key] = q[key];
  return {number(l), number(r)};
}
void Job::solve(bool joint)
{
  QString key = joint ? "joint" : "stereo";
  calibrationStage = joint ? "Camera-IMU" : "Camera calibration";
  emit phase(calibrationStage);
  QString chain = prefix + (joint ? "-camchain-imucam.yaml" : "-camchain.yaml");
  double frequency = q.value(key + "Hz").toDouble(joint ? 0 : 4), sigma = q.value("sigma").toDouble(1);
  require(frequency >= 0 && sigma > 0, "Invalid sampling frequency or pixel sigma.");
  window(joint);
  if (joint)
  {
    QString cam = str("cameraChain");
    if (cam.isEmpty())
      cam = prefix + "-camchain.yaml";
    if (task == "joint" && cam.endsWith("-camchain.yaml") &&
        QFileInfo::exists(cam.chopped(14) + "-results-cam.txt"))
      check(cam);
    q["cameraChain"] = file(cam);
  }
  worker(key);
  check(chain);
  if (!joint)
    q["cameraChain"] = result["cameraChain"] = chain;
  if (joint || (!restricted && task != "both"))
    result["applyChain"] = chain;
}
void Job::run()
{
  try
  {
    execute();
  }
  catch (const std::exception& e)
  {
    error = QString::fromUtf8(e.what());
  }
  if (isInterruptionRequested())
    error = "Cancelled";
}
void Job::execute()
{
  emit phase(task);
  if (task == "continuity")
  {
    McapParser::Options opt;
    // Continuity reads sensor messages in file order, including late channels.
    opt.continuityOnly = true;
    int last = -1;
    recording = std::make_unique<McapParser>(file(str("mcap")), opt,
                                             [this, &last](int percent)
                                             {
                                               if (last != percent)
                                                 emit progress(last = percent);
                                               return !isInterruptionRequested();
                                             });
    for (const auto& stream : recording->continuityReport().streams())
      if (!stream.second.imu)
        emit message(stream.first + "   " + QString::number(stream.second.samples.size()) + " images");
    return;
  }
  if (task == "rig" || task == "diagnostics" || task == "inspect" || task == "chain")
  {
    result = worker(task);
    return;
  }
  if (task == "exports" || task == "apply" || task == "diff")
  {
    result = worker(task);
    return;
  }
  if (task == "allan")
  {
    require(QFileInfo(str("plot")).isAbsolute() && str("plot").endsWith(".png", Qt::CaseInsensitive),
            "Choose an absolute PNG output path.");
    if (!str("yaml").isEmpty())
    {
      require(QFileInfo(str("yaml")).isAbsolute() && str("yaml").contains(QRegularExpression("\\.ya?ml$")),
              "Choose an absolute YAML output path.");
      require(QFileInfo(str("config")) != QFileInfo(str("yaml")), "Use distinct Kalibr and rig YAML files.");
    }
    result = worker(task);
    return;
  }
  for (auto id : q["cameras"].toArray())
  {
    auto n = QString::number(id.toInt(-1));
    require(id.toInt(-1) >= 0 && !ids.contains(n), "Use distinct camera numbers.");
    ids << n;
  }
  require(!ids.isEmpty() && ids.size() <= 4, "Select one to four distinct cameras.");
  file(str("target"));
  file(str("mcap"));
  require(q.value("tolerance").toDouble(10) > 0, "Sync tolerance must be positive.");
  if (task == "preview")
  {
    result = worker(task);
    return;
  }
  auto info = worker("inspect");
  duration = info["duration"].toDouble();
  auto clock = info["clock"].toString();
  emit message(number(duration) + " s   " + clock);
  restricted = clock.endsWith("/stereo-only");
  bool dma = clock.startsWith("dma-v1-");
  auto topics = info["topics"].toObject();
  for (auto id : ids)
    require(topics["/cam" + id + "/image"].toDouble() > 0, "Missing CSI" + id + " images");
  if (task != "joint" && task != "both" && task != "stereo" && task != "scan" && task != "scanJoint")
    throw std::runtime_error("Unknown operation");
  if (task == "joint" || task == "both")
  {
    file(str("imu"));
    require(!str("topic").isEmpty(), "Select an IMU topic.");
    require(q.value("iterations").toInt(30) > 0, "Iterations must be positive.");
  }
  if (task == "both")
  {
    require(ids.size() >= 2 && str("topic") == "/imu/data" && topics["/imu/data"].toDouble() > 0,
            "Multi-camera + IMU requires at least two cameras and /imu/data.");
    if (!q["stereo"].toArray().isEmpty())
      window(false);
    if (!q["joint"].toArray().isEmpty())
      window(true);
  }
  if (task == "scan" || task == "scanJoint" ||
      (task == "both" && (q["joint"].toArray().isEmpty() || q["stereo"].toArray().isEmpty())))
  {
    emit phase("Scanning quality windows");
    auto scan = worker("scan", {{"stereo", task == "scan" || (dma && task == "both")}});
    result["scan"] = scan;
    if (task != "both")
      return;
    for (QString key : {"stereo", "joint"})
    {
      if (!q[key].toArray().isEmpty())
        continue;
      auto best = scan[(key == "joint" && dma) ? "joint" : "windows"].toArray().at(0).toObject();
      require(!best.isEmpty(), "No suitable " + key + " window. " + scan["issue"].toString());
      q[key] = QJsonArray{best["start_s"], best["end_s"]};
    }
  }
  prefix = str("prefix");
  require(QDir::isAbsolutePath(prefix) && !QFileInfo(prefix).fileName().isEmpty() &&
              QDir().mkpath(QFileInfo(prefix).absolutePath()),
          "Choose an absolute output prefix.");
  QLockFile lock(prefix + ".athena.lock");
  require(lock.tryLock(), "Another calibration is using this output.");
  if (task != "joint")
    solve(false);
  if (task != "stereo")
    solve(true);
}
} // namespace calibration
