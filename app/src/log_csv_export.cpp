#include "log_csv_export.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>

#include <algorithm>
#include <cmath>

namespace logcsv
{
namespace
{
// Nine significant digits round-trip a float32 exactly, which is what
// almost every logged field is. Enough to reproduce the value, short
// enough that a spreadsheet column stays readable - a plain %f would turn
// 1e-7 into zeros and a raw double dump would be unreadable noise.
constexpr int kValuePrecision = 9;

// Written in one go per topic rather than line by line: a 25 MB log holds
// millions of samples, and a QFile::write() per row is where an export
// like this goes from seconds to minutes.
constexpr int kFlushThresholdBytes = 1 << 20;

void appendValue(QByteArray& out, double value)
{
  // Non-finite values are real in a log - PX4 writes NaN wherever a
  // signal was not available - and have to survive the round trip rather
  // than becoming 0 or an empty cell. "nan"/"inf" is what every tool that
  // reads CSV back (numpy, pandas, Excel with a nudge) understands.
  if (std::isnan(value))
  {
    out += "nan";
  }
  else if (std::isinf(value))
  {
    out += (value > 0) ? "inf" : "-inf";
  }
  else
  {
    out += QByteArray::number(value, 'g', kValuePrecision);
  }
}

// Field names arrive with a leading '/' ("/voltage_v"); the header reads
// better without it, and a column called "/x" confuses more than it says.
QString headerName(const std::string& fieldName)
{
  QString name = QString::fromStdString(fieldName);
  return name.startsWith('/') ? name.mid(1) : name;
}
}  // namespace

QString sanitizeFileName(const QString& topic)
{
  QString safe = topic;
  // The set Windows rejects, plus the separators every platform rejects.
  // Kept identical on all platforms so the same log exports to the same
  // file names everywhere - a plan shared between machines otherwise
  // stops matching itself.
  for (QChar& c : safe)
  {
    if (QString("<>:\"/\\|?*").contains(c) || c.unicode() < 0x20)
    {
      c = '_';
    }
  }
  // Trailing dots and spaces are legal to create on Linux and impossible
  // to open on Windows.
  while (safe.endsWith('.') || safe.endsWith(' '))
  {
    safe.chop(1);
  }
  return safe.isEmpty() ? QStringLiteral("topic") : safe;
}

Selection everything(const LogSource& log)
{
  Selection selection;
  for (const auto& [topicName, series] : log.timeseries())
  {
    if (series.data.empty() || series.timestamps.empty())
    {
      continue;
    }
    // Empty field set: every field of the topic.
    selection.topics.insert(QString::fromStdString(topicName), QSet<QString>());
  }
  return selection;
}

Result exportToDirectory(const LogSource& log, double logStartUsec, const QString& directory,
                         const Selection& selection,
                         const std::function<bool(int, int, const QString&)>& progress)
{
  Result result;

  QDir dir(directory);
  if (!dir.exists() && !QDir().mkpath(directory))
  {
    result.error = QString("Could not create the folder:\n%1").arg(directory);
    return result;
  }

  // Sorted, so the progress reads in a predictable order and two exports
  // of the same log produce the same sequence of files.
  QStringList topicNames = selection.topics.keys();
  std::sort(topicNames.begin(), topicNames.end());

  int done = 0;
  const int total = topicNames.size();
  for (const QString& topicName : topicNames)
  {
    if (progress && !progress(done, total, topicName))
    {
      result.cancelled = true;
      return result;
    }
    ++done;

    const auto it = log.timeseries().find(topicName.toStdString());
    if (it == log.timeseries().end() || it->second.timestamps.empty() || it->second.data.empty())
    {
      result.skipped.append(topicName);
      continue;
    }
    const LogSource::Timeseries& series = it->second;

    // Which columns to write, in the order the log has them - a field
    // named in the selection but absent from the topic is simply not a
    // column, rather than an error that stops the whole export.
    const QSet<QString>& wanted = selection.topics.value(topicName);
    std::vector<const std::vector<double>*> columns;
    QStringList headers;
    for (const auto& [fieldName, values] : series.data)
    {
      const QString field = QString::fromStdString(fieldName);
      if (!wanted.isEmpty() && !wanted.contains(field))
      {
        continue;
      }
      columns.push_back(&values);
      headers.append(headerName(fieldName));
    }
    if (columns.empty())
    {
      result.skipped.append(topicName);
      continue;
    }

    const QString path = dir.filePath(sanitizeFileName(topicName) + ".csv");
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
      result.error = QString("Could not write:\n%1\n\n%2").arg(path, file.errorString());
      return result;
    }

    QByteArray buffer;
    buffer.reserve(kFlushThresholdBytes + 4096);

    // timestamp_us is the log's own clock, verbatim; time_s is the same
    // instant relative to the start of the log, which is the axis every
    // plot in this app uses - having both means a row can be matched
    // against either without arithmetic.
    buffer += "timestamp_us,time_s";
    for (const QString& header : headers)
    {
      buffer += ',';
      // A field name with a comma or quote in it would break the row;
      // none currently do, but a dialect can add one at any time.
      if (header.contains(',') || header.contains('"'))
      {
        buffer += '"';
        buffer += QString(header).replace('"', "\"\"").toUtf8();
        buffer += '"';
      }
      else
      {
        buffer += header.toUtf8();
      }
    }
    buffer += '\n';

    // Columns of one topic share its timestamp vector, but a truncated
    // log can leave the last one short - so the row count is whatever all
    // of them have.
    size_t rows = series.timestamps.size();
    for (const std::vector<double>* column : columns)
    {
      rows = std::min(rows, column->size());
    }

    for (size_t row = 0; row < rows; ++row)
    {
      buffer += QByteArray::number(static_cast<qulonglong>(series.timestamps[row]));
      buffer += ',';
      appendValue(buffer, (static_cast<double>(series.timestamps[row]) - logStartUsec) / 1e6);
      for (const std::vector<double>* column : columns)
      {
        buffer += ',';
        appendValue(buffer, (*column)[row]);
      }
      buffer += '\n';

      if (buffer.size() >= kFlushThresholdBytes)
      {
        if (file.write(buffer) != buffer.size())
        {
          result.error = QString("Could not finish writing:\n%1\n\n%2").arg(path, file.errorString());
          return result;
        }
        buffer.clear();
      }
    }

    if (!buffer.isEmpty() && file.write(buffer) != buffer.size())
    {
      result.error = QString("Could not finish writing:\n%1\n\n%2").arg(path, file.errorString());
      return result;
    }
    file.close();

    ++result.filesWritten;
    result.rowsWritten += static_cast<qint64>(rows);
  }

  if (progress)
  {
    progress(total, total, QString());
  }
  return result;
}

}  // namespace logcsv
