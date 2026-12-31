// Headless integration test of the exact Qt job used by the desktop window.
// Outputs, including the rig copy, go under a new directory, never into the recordings.
#include "calibration/job.h"
#include "mcap_parser.h"
#include <QCoreApplication>
#include <QDebug>
#include <QDir>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <stdexcept>
namespace
{
void expect(bool ok, const QString& message)
{
  if (!ok)
    throw std::runtime_error(message.toStdString());
}
QByteArray contents(const QString& file)
{
  QFile f(file);
  expect(f.open(QIODevice::ReadOnly), file);
  return f.readAll();
}
QJsonObject run(QString task, const QJsonObject& inputs, bool failure = false)
{
  calibration::Job j(task, inputs);
  int completedDetections = 0, last = -1, count = 0;
  bool ordered = true;
  QObject::connect(&j, &calibration::Job::detectionProgress, [&](int done, int total)
                   {
                     if (!done)
                     {
                       ordered &= last < 0 || last == count;
                       count = total;
                       last = -1;
                     }
                     ordered &= count == total && done > last && done <= total;
                     last = done;
                     if (done == total)
                       ++completedDetections;
                   });
  QObject::connect(&j, &calibration::Job::message, [](QString m) { qInfo().noquote() << m; });
  QObject::connect(&j, &calibration::Job::phase, [](QString s) { qInfo().noquote() << "Running" << s; });
  j.start();
  j.wait();
  if (failure)
  {
    expect(!j.error.isEmpty(), "Unexpected success: " + task);
    return {};
  }
  expect(j.error.isEmpty(), j.error);
  if (task == "both")
    expect(ordered && completedDetections == 2, "Expected separate camera and Camera-IMU detection progress");
  if (task == "continuity")
  {
    expect(j.recording->timeseries().empty() && j.recording->cameras().empty(),
           "Continuity should not import plot data or build a playback index");
    auto& report = j.recording->continuityReport();
    expect(!report.limited() && report.streams().size() >= 3, "Incomplete continuity report");
    for (auto& e : report.streams())
      qInfo() << e.first << e.second.samples.size() << e.second.gaps;
  }
  return j.result;
}
void checkImport(QJsonObject q, const QString& existing, const QString& dest)
{
  auto original = contents(existing);
  q["config"] = dest;
  bool both = !q["companion"].toString().isEmpty();
  auto preview = run("diff", q);
  expect(preview["create"].toBool() && preview["draft"].toBool() != both &&
             !QFileInfo::exists(QFileInfo(dest).absolutePath()),
         "Preview modified filesystem or wrong completeness");
  q["reviewToken"] = preview["token"];
  auto result = run("apply", q);
  expect(result["changed"].toBool() && contents(dest) == preview["proposed"].toString().toUtf8(),
         "Write differs from review");
  run("apply", q, true);
  q.remove("reviewToken");
  expect(!run("apply", q)["changed"].toBool(true), "Reapplying identical inputs rewrites rig");
  auto write = [&](QByteArray text)
  {
    QFile file(dest);
    expect(file.open(QIODevice::WriteOnly) && file.write(text) == text.size(), "Cannot write fixture");
  };
  write({});
  auto empty = run("apply", q);
  expect(QFileInfo::exists(empty["backup"].toString()) && contents(empty["backup"].toString()).isEmpty(),
         "Missing empty file backup");
  QByteArray partial =
      "# preserve this in backup\nimu: {rate: 512}\ncameras: {cam0: {sensor_id: primary}}\nsite: bench\n";
  write(partial);
  preview = run("diff", q);
  q["reviewToken"] = preview["token"];
  write(partial + "extra: changed\n");
  run("apply", q, true);
  expect(contents(dest) == partial + "extra: changed\n", "Changed file overwritten");
  q.remove("reviewToken");
  write(partial);
  auto merged = run("apply", q);
  auto bytes = contents(dest);
  expect(contents(merged["backup"].toString()) == partial && bytes.contains("rate: 512") &&
             bytes.contains("sensor_id: primary") && bytes.contains("site: bench") &&
             bytes.contains("stereo_pairs:"),
         "Partial merge lost data");
  for (QByteArray bad : {"cameras: [", "imu: {}\nimu: {}\n", "imu: {rate: -2}",
                         "stereo_pairs: [{left: 0, right: 3}]", "cameras: {cam0: {topic: /cam3/image}}"})
  {
    write(bad);
    run("apply", q, true);
    expect(contents(dest) == bad, "Invalid YAML was overwritten");
  }
  auto first = q;
  first["companion"] = "";
  write({});
  auto draft = run("apply", first);
  expect(draft["draft"].toBool() && contents(dest).contains("calibration_pending: true") &&
             run("rig", first)["cameras"].toArray().size() == 2,
         "Draft should contain one usable pair");
  if (both)
  {
    auto second = q;
    second["applyChain"] = q["companion"];
    second["companion"] = "";
    second["cameras"] = QJsonArray{2, 3};
    expect(!run("apply", second)["draft"].toBool(true) && !contents(dest).contains("calibration_pending") &&
               run("rig", q)["cameras"].toArray().size() == 4,
           "Cannot complete the draft");
  }
  write({});
  auto chain = first["applyChain"].toString();
  first["applyChain"] = chain.replace("-camchain-imucam.yaml", "-camchain.yaml");
  expect(run("apply", first)["draft"].toBool() && contents(dest).contains("T_cn_cnm1") &&
             !contents(dest).contains("T_B_C:") && !contents(dest).contains("time_offset:"),
         "Stereo-only import fabricated body pose or time shift");
  write({});
  auto pair = q;
  pair.remove("cameras");
  pair["companion"] = first["applyChain"];
  auto same = run("diff", pair);
  expect(same["draft"].toBool() && same["updated"].toArray().size() == 2 &&
             same["sources"].toArray() == QJsonArray{q["applyChain"]} && contents(dest).isEmpty(),
         "Matching stages must resolve to one joint result");
  pair["applyChain"] = first["applyChain"];
  pair["companion"] = q["applyChain"];
  auto reverse = run("diff", pair);
  expect(reverse["proposed"] == same["proposed"] && !reverse["changes"].toArray().isEmpty(),
         "Reversed stage order changed the proposed YAML");
  pair["reviewToken"] = reverse["token"];
  auto saved = run("apply", pair);
  expect(contents(dest) == reverse["proposed"].toString().toUtf8() &&
             saved["bytes"].toInt() == contents(dest).size(),
         "Draft readback differs from preview");
  pair.remove("reviewToken");
  pair["applyChain"] = q["applyChain"];
  run("diff", pair, true);
  if (both)
  {
    pair["companion"] = q["companion"];
    auto full = run("diff", pair);
    expect(!full["draft"].toBool(true) && full["updated"].toArray().size() == 4 &&
               !full["changes"].toArray().isEmpty(),
           "Automatic mapping failed");
    pair["reviewToken"] = full["token"];
    run("apply", pair);
    expect(contents(dest) == full["proposed"].toString().toUtf8(), "Final YAML differs from preview");
    pair.remove("reviewToken");
    pair["cameras"] = QJsonArray{2, 3};
    run("diff", pair, true);
    pair.remove("cameras");
    pair["applyChain"] = first["applyChain"];
    run("diff", pair, true);
  }
  expect(contents(existing) == original, "Import touched original rig");
}
} // namespace
int main(int argc, char** argv)
{
  QCoreApplication app(argc, argv);
  if (argc != 5 && argc != 6)
  {
    qInfo() << "CalibrationTest /path/to/calibration csi01.mcap csi23.mcap /output/parent [01|23]";
    qInfo() << "CalibrationTest /path/to/calibration --import-only /results /output/parent";
    return 2;
  }
  try
  {
    auto args = app.arguments();
    QString root = QDir(args[1]).absolutePath();
    QTemporaryDir dir(QDir(args[4]).absoluteFilePath("athena-XXXXXX"));
    expect(dir.isValid(), "Choose a writable output parent");
    dir.setAutoRemove(false);
    qInfo().noquote() << "Output:" << dir.path();
    QString rig = dir.filePath("rig.yaml");
    expect(QFile::copy(root + "/config/octopus_rig.yaml", rig), "Cannot copy rig");
    if (args[2] == "--import-only")
    {
      QJsonObject q{{"temp", dir.path()},
                    {"cameras", QJsonArray{0, 1}},
                    {"applyChain", QDir(args[3]).absoluteFilePath("csi01_1080p-camchain-imucam.yaml")},
                    {"companion", QDir(args[3]).absoluteFilePath("csi23_1080p-camchain-imucam.yaml")}};
      checkImport(q, rig, dir.filePath("new/rig.yaml"));
      qInfo() << "PASS rig import";
      return 0;
    }
    QList<QJsonObject> cases;
    for (int i : {0, 2})
    {
      if (argc == 6 && args[5] != (i == 0 ? "01" : "23"))
        continue;
      auto mcap = QFileInfo(args[2 + i / 2]);
      QString prefix = dir.filePath(mcap.completeBaseName());
      QJsonObject q{{"config", rig},
                    {"mcap", mcap.absoluteFilePath()},
                    {"cameras", QJsonArray{i, i + 1}},
                    {"topic", "/imu/data"},
                    {"temp", dir.path()},
                    {"target", root + "/config/april_6x6_big.yaml"},
                    {"imu", root + "/config/imu_icm42688.yaml"},
                    {"prefix", prefix},
                    {"tolerance", 10},
                    {"reuse", true},
                    {"models", QJsonArray{"pinhole-equi", "pinhole-equi"}}};
      run("continuity", q);
      auto info = run("inspect", q);
      expect(info["duration"].toDouble() > 10, "Short capture");
      q["seconds"] = info["duration"].toDouble() / 2;
      auto frames = run("preview", q)["frames"].toArray();
      expect(frames.size() == 2, "Expected stereo preview");
      for (QJsonValue f : frames)
        expect(!f["points"].toArray().isEmpty(), "No AprilGrid at midpoint");
      q["stereo"] = QJsonArray{5};
      run("stereo", q, true);
      q["stereo"] = QJsonArray{};
      auto result = run("both", q);
      auto interval = result["joint"].toArray();
      expect(interval.size() == 2 && result["stereo"].toArray().size() == 2, "Missing windows");
      auto timing = QJsonDocument::fromJson(contents(prefix + "-timing-imucam.json")).object();
      auto selected = timing["selected"].toObject();
      expect(timing["issues"].toArray().isEmpty() && selected["bad_dt"].toInt(-1) == 0 &&
                 selected["sequence_breaks"].toInt(-1) == 0 && selected["pairs"].toInt() > 0,
             "Joint timing invalid");
      QFile summary(prefix + ".json");
      expect(summary.open(QIODevice::WriteOnly), "Cannot save job result");
      summary.write(QJsonDocument(result).toJson());
      summary.close();
      for (QString stage : {"cam", "imucam"})
      {
        auto chain = result.value(stage == "cam" ? "cameraChain" : "applyChain").toString();
        expect(!chain.isEmpty(), "Missing result");
        q["chain"] = chain;
        auto audit = QJsonDocument::fromJson(contents(prefix + "-quality-" + stage + ".json")).object();
        expect(audit["observability"].toObject()["condition"].toDouble() >= 1 &&
                   audit["pairs"].toArray().first().toObject()["views"].toInt() > 0,
               "Incomplete coverage or covariance");
        expect(!run("diagnostics", q)["pages"].toArray().isEmpty(), "No diagnostics");
        expect(contents(prefix + "-report-" + stage + ".pdf").startsWith("%PDF"), "Invalid report");
      }
      q["applyChain"] = result["applyChain"];
      expect(run("chain", q)["ids"].toString() == (i ? "2 3" : "0 1"), "Incorrect slot mapping");
      q["stream"] = "/imu/data";
      for (QString name : {"csv", "png", "camera-csv", "camera-png"})
        q[name] = prefix + "-timing-" + name + "." + name.section('-', -1);
      run("exports", q);
      for (QString name : {"csv", "png", "camera-csv", "camera-png"})
        expect(QFileInfo(q[name].toString()).size() > 0, "Empty timing export");
      q["stationary"] = q["mcap"];
      q["plot"] = prefix + "-allan.png";
      q["allanTopic"] = "/imu/data";
      run("allan", q);
      expect(QFileInfo::exists(q["plot"].toString()), "No Allan plot");
      q["yaml"] = prefix + "-moving.yaml";
      run("allan", q, true);
      expect(!QFileInfo::exists(q["yaml"].toString()), "Moving data allowed for IMU YAML");
      cases << q;
    }
    expect(!cases.isEmpty(), "Choose 01 or 23");
    auto q = cases.first();
    auto before = contents(rig);
    q["companion"] = q["applyChain"];
    run("apply", q, true);
    auto mixed = q;
    mixed["force"] = true;
    mixed["companion"] = "";
    auto dataCopy = contents(q["applyChain"].toString());
    dataCopy.replace("dma-v1-1080p30", "fsync-v1-1080p30");
    QFile changed(dir.filePath("mixed.yaml"));
    expect(changed.open(QIODevice::WriteOnly) && changed.write(dataCopy) == dataCopy.size(),
           "Cannot create clock fixture");
    changed.close();
    mixed["applyChain"] = changed.fileName();
    run("apply", mixed, true);
    expect(contents(rig) == before, "Rejected apply modified rig");
    q["companion"] = cases.size() == 2 ? cases.last().value("applyChain") : QJsonValue("");
    checkImport(q, rig, dir.filePath("new/rig.yaml"));
    run("diff", q);
    expect(contents(rig) == before, "Dry run modified rig");
    run("apply", q);
    auto data = run("rig", q);
    expect(data["cameras"].toArray().size() == 4 && data["pairs"].toArray().size() == 2, "Unexpected rig");
    qInfo().noquote() << "PASS" << dir.path();
    return 0;
  }
  catch (const std::exception& e)
  {
    qCritical() << e.what();
    return 1;
  }
}
