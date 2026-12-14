#include "log_report.h"

#include <QApplication>
#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>
#include <QTextStream>

#include <algorithm>
#include <limits>
#include <memory>

#include "dataflash_parser.h"
#include "ulog_decrypt.h"
#include "ulog_parser.h"

namespace loganalysis
{
namespace
{
QByteArray reviewData(const Report& report)
{
  QJsonArray sections;
  for (const auto& section : report.sections)
  {
    QJsonArray metrics, tables, checks;
    for (const auto& metric : section.metrics)
    {
      metrics.append(QJsonObject{ { "name", metric.name }, { "value", metric.value },
                                  { "unit", metric.unit }, { "note", metric.note } });
    }
    for (const auto& table : section.tables)
    {
      QJsonArray rows;
      for (const auto& row : table.rows) rows.append(QJsonArray::fromStringList(row));
      tables.append(QJsonObject{ { "title", table.title }, { "columns", QJsonArray::fromStringList(table.headers) },
                                 { "rows", rows }, { "note", table.note } });
    }
    for (const auto& check : section.matrix)
    {
      checks.append(QJsonObject{ { "metric", check.derivedMetric }, { "rule", check.detection },
                                 { "outcome", severityName(check.outcome) } });
    }
    sections.append(QJsonObject{ { "id", section.number }, { "name", section.title },
                                 { "derived", section.number >= 45 }, { "status", severityName(section.severity) },
                                 { "summary", section.summary }, { "sources", QJsonArray::fromStringList(section.sources) },
                                 { "metrics", metrics }, { "tables", tables }, { "checks", checks } });
  }
  QJsonArray findings, timeline;
  for (const auto& finding : report.findings)
  {
    findings.append(QJsonObject{ { "id", finding.id }, { "section", finding.section }, { "title", finding.title },
                                 { "severity", severityName(finding.severity) }, { "detail", finding.detail },
                                 { "evidence", finding.evidence }, { "review", finding.recommendation } });
  }
  for (const auto& entry : report.timeline)
  {
    timeline.append(QJsonObject{ { "time_s", entry.timeSec }, { "event", entry.isEvent }, { "label", entry.label },
                                 { "detail", entry.detail }, { "severity", severityName(entry.severity) } });
  }
  return QJsonDocument(QJsonObject{
    { "schema", 1 }, { "source", report.fileName }, { "sha256", report.sourceSha256 },
    { "analysis", report.analysisVersion }, { "generated_utc", report.generated }, { "duration_s", report.durationSec },
    { "overall", severityName(report.overall) }, { "sections", sections }, { "findings", findings }, { "timeline", timeline }
  }).toJson();
}
}  // namespace

int runReportCommand(const QStringList& args)
{
  const auto fail = [](const QString& message) {
    QTextStream(stderr) << message << '\n';
    return 1;
  };
  if (args.size() != 3) return fail("Usage: AthenaReport INPUT.ulg|INPUT.bin NEW_REPORT.pdf|NEW_OUTPUT_DIRECTORY");
  const QFileInfo target(args[2]);
  if (target.exists() || target.isSymLink()) return fail("Choose a new output path. Existing results are preserved.");
  QFile file(args[1]);
  if (!file.open(QIODevice::ReadOnly)) return fail(file.errorString());
  QByteArray bytes = file.readAll();
  if (file.error() != QFileDevice::NoError) return fail(file.errorString());
  const auto hash = QCryptographicHash::hash(bytes, QCryptographicHash::Sha256).toHex();
  QString error;
  if (ulogdecrypt::isEncrypted(bytes.constData(), bytes.size()))
  {
    bytes = ulogdecrypt::decrypt(bytes, ulogdecrypt::builtInVehicleDrone(), &error);
    if (bytes.isEmpty()) return fail("Cannot decrypt automatically. Use the viewer for password-protected logs.");
  }
  try
  {
    std::unique_ptr<LogSource> parser;
    if (DataflashParser::looksLikeDataflash(bytes.constData(), bytes.size()))
    {
      parser = std::make_unique<DataflashParser>(bytes.constData(), bytes.size());
    }
    else
    {
      if (bytes.size() < 16 || !bytes.startsWith("ULog")) return fail("Expected ULog or DataFlash input.");
      ULogParser::DataStream stream(bytes.constData(), bytes.size());
      parser = std::make_unique<ULogParser>(stream);
    }
    uint64_t start = std::numeric_limits<uint64_t>::max();
    for (const auto& topic : parser->timeseries())
    {
      const auto& times = topic.second.timestamps;
      if (!times.empty()) start = std::min(start, times.front());
    }
    if (start == std::numeric_limits<uint64_t>::max()) return fail("No timestamped records.");
    Report report = analyse(*parser, double(start), QFileInfo(file).fileName());
    report.sourceSha256 = QString::fromLatin1(hash);

    // Publish only a complete bundle. Rename within the same parent filesystem.
    QTemporaryDir stage(target.absoluteDir().filePath(".athena-XXXXXX"));
    if (!stage.isValid()) return fail(stage.errorString());
    if (!writeReportPdf(report, stage.filePath("report.pdf"), &error)) return fail(error);
    if (!error.isEmpty()) return fail(error);
    if (target.suffix().compare("pdf", Qt::CaseInsensitive) == 0)
    {
      if (!QFile::rename(stage.filePath("report.pdf"), target.absoluteFilePath())) return fail("Could not publish PDF.");
      QTextStream(stdout) << target.absoluteFilePath() << "  " << severityName(report.overall) << '\n';
      return 0;
    }
    if (!writeReportDocx(report, stage.filePath("report.docx"), &error)) return fail(error);
    QFile data(stage.filePath("analysis.json"));
    const auto json = reviewData(report);
    if (!data.open(QIODevice::WriteOnly) || data.write(json) != json.size() || !data.flush()) return fail(data.errorString());
    data.close();
    if (!QDir().rename(stage.path(), target.absoluteFilePath())) return fail("Could not publish the report directory.");
    stage.setAutoRemove(false);
    QTextStream(stdout) << target.absoluteFilePath() << "  " << severityName(report.overall) << '\n';
    return 0;
  }
  catch (const std::exception& exception)
  {
    return fail(QString::fromUtf8(exception.what()));
  }
}
}  // namespace loganalysis

int main(int argc, char** argv)
{
  QApplication app(argc, argv);
  return loganalysis::runReportCommand(app.arguments());
}
