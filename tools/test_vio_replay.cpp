// Self-hosted mock Octopus process. No hardware, backend or recordings required.
#include "vio_replay.h"
#include <QCoreApplication>
#include <QEventLoop>
#include <QFile>
#include <QTemporaryDir>
#include <QTimer>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace
{
void require(bool ok, const char* reason)
{
  if (!ok)
    throw std::runtime_error(reason);
}

int backend(const QStringList& args)
{
  if (args.size() != 5 || args[1] != "--rig" || !args[2].endsWith("octopus_rig.yaml") ||
      args[3] != "--mode" || args[4] != "msckf_slam")
    return 2;
  QFile input;
  if (!input.open(stdin, QIODevice::ReadOnly))
    return 3;
  const auto data = input.readAll();
  if (data == "wait")
    return QCoreApplication::exec();
  if (data == "fail")
    return 7;
  if (data == "partial")
    return 0;
  if (data != QByteArray(600000, 'V'))
    return 4;
  std::puts("calibration loaded");
  std::puts(R"({"type":"init","mode":"msckf_slam"})");
  std::puts(R"({"type":"frame","init":false,"stamp_ns":10})");
  std::puts(R"({"type":"frame","init":true,"stamp_ns":20,"p":[3,4,5],"v":[1,2,3],"rpy":[-179,3,-179],"bg":[0.1,0.2,0.3],"ba":[5,6,7],"h":71,"lm":12,"ctrl":true})");
  std::puts(R"({"type":"frame","init":true,"stamp_ns":30,"p":[0,0,0],"v":[0,0,0],"rpy":[0,0,0]})");
  std::puts(R"({"type":"frame","init":true,"stamp_ns":40,"p":[7,8,9],"v":[4,5,6],"rpy":[179,-3,179],"h":69,"lm":10,"ctrl":false})");
  std::puts(R"({"type":"summary","frames_init":3,"filter_ms_p95":2.5,"update_rate":0.75})");
  return 0;
}

void write(const QString& path, const QByteArray& data)
{
  QFile f(path);
  require(f.open(QIODevice::WriteOnly) && f.write(data) == data.size(), "fixture write");
}

struct Result
{
  QString error;
  int frames = 0, matched = 0;
  LogSource::Timeseries comparison;
  QJsonObject summary;
};

Result run(const QTemporaryDir& dir, const LogSource::Timeseries& odom, const QByteArray& data)
{
  if (!data.isNull())
    write(dir.filePath("vio_obs.vobs"), data);
  VioReplay job;
  QEventLoop loop;
  Result result;
  bool done = false;
  QObject::connect(&job, &VioReplay::finished, [&](const QString& error, int frames, int matched) {
    result.error = error;
    result.frames = frames;
    result.matched = matched;
    done = true;
    loop.quit();
  });
  QTimer::singleShot(5000, &loop, &QEventLoop::quit);
  if (data == "wait")
    QTimer::singleShot(100, &job, &VioReplay::cancel);
  job.start(QCoreApplication::applicationFilePath(), dir.filePath("replay.mcap"), odom);
  if (!done)
    loop.exec();
  require(done, "timeout");
  if (result.error.isEmpty())
  {
    result.comparison = job.takeComparison();
    result.summary = job.summary();
  }
  return result;
}
} // namespace

int main(int argc, char** argv)
{
  QCoreApplication app(argc, argv);
  if (argc > 1)
    return backend(app.arguments());
  try
  {
    QTemporaryDir dir;
    require(dir.isValid(), "temp directory");
    write(dir.filePath("octopus_rig.yaml"), "rig");
    LogSource::Timeseries odom;
    // MCAP display order is deliberately different from monotonic stamp order.
    odom.timestamps = {1000, 2000, 3000};
    odom.data = {{"/input_stamp_ns", {40, 30, 20}}, {"/is_visual_posterior", {1, 0, 1}}};
    for (const char* group : {"/position", "/velocity", "/rpy_deg"})
      for (int i = 0; i < 3; ++i)
        odom.data.emplace_back(std::string(group) + "[" + std::to_string(i) + "]", std::vector<double>(3));
    odom.data[8].second = {-179, 0, 179};
    odom.data.back().second = {-179, 0, 179};
    require(run(dir, odom, "fail").error.contains("imu_calibration"), "missing calibration");
    write(dir.filePath("imu_calibration.yaml"), "imu");
    const QByteArray input(600000, 'V');
    const auto result = run(dir, odom, input);
    require(result.error.isEmpty(), qPrintable(result.error));
    require(result.frames == 3 && result.matched == 2, "propagation or initialization incorrectly matched");
    require(result.comparison.timestamps == std::vector<uint64_t>{1000, 3000}, "MCAP clock mismatch");
    const auto& cols = result.comparison.data;
    require(cols.size() == 24 && cols[9].second == std::vector<double>{7, 3}, "replay order");
    require(cols[18].second.back() == 5 && cols[19].second.back() == 5, "position delta");
    require(cols[20].second == std::vector<double>{-2, 2}, "yaw wrap");
    require(cols[21].second == std::vector<double>{-2, 2} && cols[22].second == std::vector<double>{-3, 3},
            "roll or pitch difference");
    require(std::abs(cols[23].second.back() - std::sqrt(14.0)) < 1e-10, "velocity vector difference");
    require(result.summary["filter_ms_p95"].toDouble() == 2.5 &&
            result.summary["update_rate"].toDouble() == .75, "backend summary");
    auto withDiagnostics = odom;
    withDiagnostics.data.emplace_back("/gyro_bias[1]", std::vector<double>{0, 0, .05});
    withDiagnostics.data.emplace_back("/accel_bias[2]", std::vector<double>{1, 2, 3});
    withDiagnostics.data.emplace_back("/health_score", std::vector<double>{10, 20, 30});
    withDiagnostics.data.emplace_back("/control_output_valid", std::vector<double>{0, 0, 1});
    const auto detailed = run(dir, withDiagnostics, input);
    const auto& diag = detailed.comparison.data;
    require(diag.size() == 32, "unpaired measurements must be omitted");
    require(diag[24].first == "/Recorded/gyro_bias_y_radps" && diag[24].second.back() == .05 &&
            std::isnan(diag[25].second.front()) && diag[25].second.back() == .2, "gyro axis or missing sample");
    require(diag[27].first == "/Replay/accel_bias_z_mps2" && diag[27].second.back() == 7, "accel axis");
    require(diag[28].second == std::vector<double>{10, 30} &&
            diag[29].second == std::vector<double>{69, 71}, "health alignment");
    require(diag[31].second == std::vector<double>{0, 1}, "boolean diagnostic");
    require(run(dir, odom, "partial").error.contains("summary"), "missing summary");
    require(run(dir, odom, "fail").error.contains("code 7"), "exit status");
    require(run(dir, odom, "wait").error.contains("cancelled"), "cancel");
    odom.data[0].second = {41, 31, 21};
    require(run(dir, odom, input).error.contains("overlap"), "must not match nearby timestamps");
    odom.data[0].second = {41, 31, 41};
    require(run(dir, odom, input).error.contains("Ambiguous"), "duplicate timestamps");
    odom.data[0].second = {40, 30, 20};
    // A Zstd frame containing exactly 600000 'V' bytes. It takes several
    // bounded writes to drain its output even after all input is read.
    const QByteArray compressed = QByteArray::fromHex(
        "28b52ffd04585400001056560100fbff39c002020010560200105602001056033e09560369569e");
    QTemporaryDir compressedDir;
    require(compressedDir.isValid(), "temp directory");
    write(compressedDir.filePath("octopus_rig.yaml"), "rig");
    write(compressedDir.filePath("imu_calibration.yaml"), "imu");
    write(compressedDir.filePath("vio_obs.vobs.zst"), compressed);
    const auto zipped = run(compressedDir, odom, {});
    if (!zipped.error.contains("no Zstd support"))
    {
      require(zipped.error.isEmpty() && zipped.comparison.data == cols, "Zstd stream changed the comparison");
      write(compressedDir.filePath("vio_obs.vobs.zst"), compressed.chopped(1));
      require(run(compressedDir, odom, {}).error.contains("Zstd"), "truncated Zstd frame accepted");
    }
    std::puts("VIO replay tests passed");
    return 0;
  }
  catch (const std::exception& e)
  {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
  }
}
