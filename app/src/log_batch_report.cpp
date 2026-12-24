#include "log_batch_report.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QFont>
#include <QFontMetricsF>
#include <QLocale>
#include <QMarginsF>
#include <QPageLayout>
#include <QPageSize>
#include <QPainter>
#include <QPdfWriter>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "dataflash_parser.h"
#include "log_analysis.h"
#include "log_report_charts.h"
#include "mcap_parser.h"
#include "tlog_parser.h"
#include "ulog_decrypt.h"
#include "ulog_parser.h"

namespace logbatch
{
namespace
{
// Opens one log the way the viewer does: the format comes from the file's
// leading bytes rather than its extension, since an ArduPilot log is as
// likely to be called .BIN as .bin and a mis-named file should still
// read.
//
// `bytes` has to outlive the returned parser - both ULogParser and
// DataflashParser point into it.
std::unique_ptr<LogSource> openLog(const QString& path, std::vector<char>& bytes, QString* error)
{
  QFile file(path);
  if (!file.open(QIODevice::ReadOnly))
  {
    *error = "could not be opened";
    return nullptr;
  }
  if (McapParser::matches(file.peek(8)) || path.endsWith(".mcap", Qt::CaseInsensitive))
  {
    try
    {
      return std::make_unique<McapParser>(path, McapParser::Options{{}, false, false});
    }
    catch (const std::exception& e)
    {
      *error = QString::fromUtf8(e.what());
      return nullptr;
    }
  }
  QByteArray raw = file.readAll();
  file.close();

  if (ulogdecrypt::isEncrypted(raw.constData(), static_cast<size_t>(raw.size())))
  {
    // Only the key our own firmware builds use is tried. A batch export
    // is unattended by nature, so a log needing a different key is
    // reported and skipped rather than stopping the run on a dialog -
    // open that one in the viewer, where it can be asked for.
    const QByteArray key = ulogdecrypt::builtInVehicleDrone();
    if (!ulogdecrypt::vehicleDroneMatches(raw, key))
    {
      *error = "encrypted with a key this build does not have - open it in the viewer";
      return nullptr;
    }
    QString decryptError;
    raw = ulogdecrypt::decrypt(raw, key, &decryptError);
    if (raw.isEmpty())
    {
      *error = decryptError.isEmpty() ? QString("could not be decrypted") : decryptError;
      return nullptr;
    }
  }

  bytes.assign(raw.begin(), raw.end());
  raw.clear();

  try
  {
    if (DataflashParser::looksLikeDataflash(bytes.data(), bytes.size()))
    {
      return std::make_unique<DataflashParser>(bytes.data(), bytes.size(), /*parseData=*/true);
    }
    if (TlogParser::looksLikeTlog(bytes.data(), bytes.size()))
    {
      return std::make_unique<TlogParser>(bytes.data(), bytes.size());
    }
    ULogParser::DataStream stream(bytes.data(), bytes.size());
    return std::make_unique<ULogParser>(stream, /*parseData=*/true);
  }
  catch (const std::exception& e)
  {
    *error = QString("could not be parsed - %1").arg(e.what());
    return nullptr;
  }
}

// The log's time origin - when recording started - so every figure in a
// file shares one X axis and "0 s to 30 s" means the first half-minute of
// the recording.
//
// Not simply the earliest sample: a PX4 log carries messages stamped 0
// (never set) and others stamped with whenever they were last published
// before logging began, which puts the origin at boot. A log started 20
// minutes after boot then plots nothing at all in its "first" 30 s. The
// time the format recorded as its start is used when there is one and it
// lies within the data; otherwise the earliest sample that is not 0.
double logStartUsec(const LogSource& log)
{
  uint64_t earliest = 0;
  uint64_t latest = 0;
  for (const auto& [topic, series] : log.timeseries())
  {
    (void)topic;
    for (const uint64_t t : series.timestamps)
    {
      if (t != 0)
      {
        earliest = (earliest == 0) ? t : std::min(earliest, t);
        break;  // only the first non-zero one matters here
      }
    }
    if (!series.timestamps.empty())
    {
      latest = std::max(latest, series.timestamps.back());
    }
  }

  const uint64_t recorded = log.recordedStartUsec();
  if (recorded != 0 && recorded <= latest)
  {
    return static_cast<double>(recorded);
  }
  return static_cast<double>(earliest);
}

// Whether `options` asks for less than the whole log, and whether a time
// (seconds from the log's start) falls inside what it asks for.
bool hasTimeWindow(const Options& options)
{
  return options.fromSec > 0.0 || options.toSec > options.fromSec;
}

bool insideTimeWindow(double timeSec, const Options& options)
{
  if (timeSec < options.fromSec)
  {
    return false;
  }
  return !(options.toSec > options.fromSec) || timeSec <= options.toSec;
}

QString formatSeconds(double seconds)
{
  return QString("%1 s").arg(seconds, 0, 'f', 1);
}

// "60.0 s to 180.0 s", or "60.0 s to the end" when it runs to the end.
QString describeTimeWindow(const Options& options)
{
  const QString to = (options.toSec > options.fromSec) ? formatSeconds(options.toSec) : QString("the end");
  return QString("%1 to %2").arg(formatSeconds(options.fromSec), to);
}

// Copies one field into a chart series, dropping non-finite samples (a
// field is NaN wherever the value was not available, and a NaN in a
// polyline makes the painter discard the whole thing).
//
// Long fields are reduced to the smallest and largest value within each
// of `maxPoints` equal index buckets, in the order they occur. That is
// what the plot widget draws when zoomed out, and for the same reason:
// the result is indistinguishable at page resolution but bounded in size,
// where the raw field can be millions of samples.
//
// Only the samples inside the options' time window are taken, and they are
// cut out before the reduction rather than after, so a short window is
// drawn at the detail its own length allows instead of the few buckets
// the whole log would have given it.
loganalysis::ChartSeries buildSeries(const QString& name, const std::vector<uint64_t>& timestamps,
                                     const std::vector<double>& values, double startUsec, const Options& options)
{
  loganalysis::ChartSeries series;
  series.name = name;

  const int maxPoints = options.maxPointsPerSeries;
  const size_t total = std::min(timestamps.size(), values.size());
  const auto timeAt = [&](size_t i) { return (static_cast<double>(timestamps[i]) - startUsec) / 1e6; };

  // The samples inside the window, as indices into the field. Only built
  // when there is a window: without one it is every sample, and a field
  // can be millions of them long.
  const bool windowed = hasTimeWindow(options);
  std::vector<size_t> inWindow;
  if (windowed)
  {
    for (size_t i = 0; i < total; ++i)
    {
      if (insideTimeWindow(timeAt(i), options))
      {
        inWindow.push_back(i);
      }
    }
  }
  const size_t count = windowed ? inWindow.size() : total;
  const auto sampleAt = [&](size_t k) { return windowed ? inWindow[k] : k; };

  if (maxPoints <= 0 || count <= static_cast<size_t>(maxPoints) * 2)
  {
    series.x.reserve(count);
    series.y.reserve(count);
    for (size_t k = 0; k < count; ++k)
    {
      const size_t i = sampleAt(k);
      if (std::isfinite(values[i]))
      {
        series.x.push_back(timeAt(i));
        series.y.push_back(values[i]);
      }
    }
    return series;
  }

  const size_t buckets = static_cast<size_t>(maxPoints);
  series.x.reserve(buckets * 2);
  series.y.reserve(buckets * 2);
  for (size_t b = 0; b < buckets; ++b)
  {
    const size_t from = count * b / buckets;
    const size_t to = count * (b + 1) / buckets;
    size_t lowest = total;
    size_t highest = total;
    for (size_t k = from; k < to; ++k)
    {
      const size_t i = sampleAt(k);
      if (!std::isfinite(values[i]))
      {
        continue;
      }
      if (lowest == total || values[i] < values[lowest])
      {
        lowest = i;
      }
      if (highest == total || values[i] > values[highest])
      {
        highest = i;
      }
    }
    if (lowest == total)
    {
      continue;  // every sample in this bucket was non-finite
    }
    // In sample order, so the line joins the extremes the way the signal
    // actually moved between them.
    const size_t first = std::min(lowest, highest);
    const size_t second = std::max(lowest, highest);
    series.x.push_back(timeAt(first));
    series.y.push_back(values[first]);
    if (second != first)
    {
      series.x.push_back(timeAt(second));
      series.y.push_back(values[second]);
    }
  }
  return series;
}

// A message's own clock fields. They are the X axis, not signals on it,
// and plotting one puts a ramp of raw microseconds through a chart and
// flattens everything else on it into a line. Picked explicitly they are
// still honoured - it is only "the whole message" that skips them.
bool isTimestampField(const QString& field)
{
  return field == "timestamp" || field == "timestamp_sample";
}

// The figures the caller asked for, resolved against this log.
//
// A signal names a message and a field; both are looked up here rather
// than being carried in from whichever log was sampled to build the list,
// so a folder whose logs differ slightly still plots what each of them
// actually has. A figure none of whose signals are in this log - or none
// of whose samples fall inside the time window - is left out rather than
// drawn empty. `carriesSignals` says whether any of them were in the log
// at all, which is what tells those two apart.
QVector<loganalysis::Chart> buildCharts(const LogSource& log, const Options& options, bool* carriesSignals)
{
  *carriesSignals = false;
  const double startUsec = logStartUsec(log);

  QVector<loganalysis::Chart> charts;
  for (const Figure& figure : options.figures)
  {
    // Resolved first, so the series can be named knowing whether the
    // figure ended up holding one message or several.
    struct Resolved
    {
      QString topic;
      QString field;  // with its leading '/'
      const LogSource::Timeseries* series;
      const std::vector<double>* values;
    };
    QVector<Resolved> resolved;
    QStringList topics;

    for (const SignalRef& ref : figure.sources)
    {
      const auto found = log.timeseries().find(ref.topic.toStdString());
      if (found == log.timeseries().end() || found->second.timestamps.empty())
      {
        continue;  // this log does not carry that message
      }
      const LogSource::Timeseries& series = found->second;
      for (const auto& column : series.data)
      {
        const QString field = QString::fromStdString(column.first);
        // An empty ref field means the whole message, minus its clocks.
        if (ref.field.isEmpty() ? isTimestampField(field.mid(1)) : field != ref.field)
        {
          continue;
        }
        if (column.second.empty())
        {
          continue;
        }
        resolved.append({ ref.topic, field, &series, &column.second });
        if (!topics.contains(ref.topic))
        {
          topics << ref.topic;
        }
      }
    }
    if (resolved.isEmpty())
    {
      continue;
    }
    *carriesSignals = true;

    loganalysis::Chart chart;
    // A figure of one message is titled with it, which is what the
    // per-message default wants; one holding several names them all,
    // since "which signals are these" is the first thing asked of a
    // figure that mixes them.
    chart.title = figure.title.isEmpty() ? topics.join("  +  ") : figure.title;
    chart.xLabel = "time (s)";
    for (const Resolved& item : resolved)
    {
      // Within one message the field name alone is unambiguous and keeps
      // the legend short; across several it is not, so the message comes
      // with it.
      const QString name = (topics.size() == 1) ? item.field.mid(1) : (item.topic + item.field);
      loganalysis::ChartSeries built =
          buildSeries(name, item.series->timestamps, *item.values, startUsec, options);
      if (!built.x.empty())
      {
        chart.series.append(built);
      }
    }
    if (!chart.series.isEmpty())
    {
      charts.append(chart);
    }
  }
  return charts;
}

QString formatDuration(double seconds)
{
  if (!(seconds > 0.0))
  {
    return "unknown length";
  }
  const int total = static_cast<int>(seconds + 0.5);
  if (total >= 3600)
  {
    return QString("%1:%2:%3")
        .arg(total / 3600)
        .arg(total / 60 % 60, 2, 10, QChar('0'))
        .arg(total % 60, 2, 10, QChar('0'));
  }
  return QString("%1:%2").arg(total / 60, 2, 10, QChar('0')).arg(total % 60, 2, 10, QChar('0'));
}

// How long the log runs, as the longest span any one message covers.
//
// Not (latest timestamp - earliest timestamp) across the file. Two things
// break that: a message logged with an absolute time rather than the boot
// clock, and a message left with an uninitialised timestamp - PX4's
// position_setpoint_triplet is regularly written with one, and it alone
// puts the end of a 53-minute flight 290,000 years out. So each message
// is measured within itself, and any that claims to span more than a day
// is disbelieved rather than allowed to set the answer.
double logDurationSec(const LogSource& log)
{
  constexpr double kImplausibleSec = 24 * 3600.0;

  double longest = 0.0;
  for (const auto& [topic, series] : log.timeseries())
  {
    (void)topic;
    if (series.timestamps.size() < 2)
    {
      continue;
    }
    const double span =
        (static_cast<double>(series.timestamps.back()) - static_cast<double>(series.timestamps.front())) / 1e6;
    if (span > kImplausibleSec)
    {
      continue;
    }
    longest = std::max(longest, span);
  }
  return longest;
}


// Text sizes are given in points and resolved against the writer's own
// resolution, so they are the same physical size whatever it is set to.
QFont pageFont(double points, bool bold = false)
{
  QFont font;
  font.setPointSizeF(points);
  font.setBold(bold);
  return font;
}
}  // namespace

QStringList findLogFiles(const QString& folder)
{
  static const QStringList kSuffixes = { "ulg", "bin", "tlog", "mcap" };

  QStringList paths;
  const QFileInfoList entries = QDir(folder).entryInfoList(QDir::Files | QDir::Readable, QDir::Name);
  for (const QFileInfo& entry : entries)
  {
    if (kSuffixes.contains(entry.suffix().toLower()))
    {
      paths.append(entry.absoluteFilePath());
    }
  }
  return paths;
}

MessageFields listSignals(const QStringList& paths, QString* fromFile)
{
  for (const QString& path : paths)
  {
    std::vector<char> bytes;
    QString error;
    const std::unique_ptr<LogSource> log = openLog(path, bytes, &error);
    if (!log)
    {
      continue;
    }
    MessageFields found;
    for (const auto& [topic, series] : log->timeseries())
    {
      if (series.timestamps.empty() || series.data.empty())
      {
        continue;
      }
      QStringList fields;
      for (const auto& column : series.data)
      {
        fields << QString::fromStdString(column.first);
      }
      found.insert(QString::fromStdString(topic), fields);
    }
    if (found.isEmpty())
    {
      continue;
    }
    if (fromFile)
    {
      *fromFile = QFileInfo(path).fileName();
    }
    return found;
  }
  return {};
}

Result exportFolderPdf(const QStringList& logPaths, const QString& pdfPath, const QString& folderLabel,
                       const Options& options, const std::function<bool(int, int, const QString&)>& progress)
{
  Result result;
  if (logPaths.isEmpty())
  {
    result.error = "No log files to export.";
    return result;
  }
  if (options.figures.isEmpty())
  {
    result.error = "Nothing is selected to plot.";
    return result;
  }

  QPdfWriter writer(pdfPath);
  writer.setPageSize(QPageSize(QPageSize::A4));
  // Landscape, like the single-log report: a time series is a wide shape,
  // and a turned page fits two of them one above the other at a
  // proportion worth looking at.
  writer.setPageOrientation(QPageLayout::Landscape);
#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
  writer.setPageMargins(QMarginsF(12, 12, 12, 12), QPageLayout::Millimeter);
#else
  writer.setMargins({ 12, 12, 12, 12 });
#endif
  writer.setTitle("Flight Log Plots");
  writer.setCreator("Athena");

  QPainter painter(&writer);
  if (!painter.isActive())
  {
    result.error = QString("Could not write %1").arg(pdfPath);
    return result;
  }

  const double pageWidth = writer.width();
  const double pageHeight = writer.height();
  const int perPage = std::max(1, options.figuresPerPage);

  const QFont titleFont = pageFont(17, /*bold=*/true);
  const QFont headingFont = pageFont(13, /*bold=*/true);
  const QFont bodyFont = pageFont(9);
  const QFontMetricsF bodyMetrics(bodyFont, &writer);
  const QFontMetricsF headingMetrics(headingFont, &writer);

  const double gap = bodyMetrics.height() * 0.8;
  double cursorY = 0.0;
  bool pageStarted = false;

  // A page is only started when there is something to put on it, so a
  // folder where every log turns out to be unreadable still produces a
  // valid one-page PDF rather than a trailing blank.
  const auto newPage = [&]() {
    if (pageStarted)
    {
      writer.newPage();
    }
    pageStarted = true;
    cursorY = 0.0;
  };

  // --- cover ---------------------------------------------------------
  newPage();
  painter.setFont(titleFont);
  painter.setPen(QColor(0x26, 0x32, 0x38));
  painter.drawText(QRectF(0, cursorY, pageWidth, headingMetrics.height() * 1.6), Qt::AlignLeft | Qt::AlignVCenter,
                    "Flight Log Plots");
  cursorY += headingMetrics.height() * 1.9;

  painter.setFont(bodyFont);
  painter.setPen(QColor(0x54, 0x6e, 0x7a));
  QStringList coverLines;
  coverLines << QString("Folder: %1").arg(folderLabel);
  coverLines << QString("%1 log file%2").arg(logPaths.size()).arg(logPaths.size() == 1 ? "" : "s");
  coverLines << (hasTimeWindow(options)
                     ? QString("Time range: %1 of each log, counted from that log's start").arg(describeTimeWindow(options))
                     : QString("Time range: the whole of each log"));
  // The figures, spelled out: which signals share a pair of axes is a
  // choice the reader cannot recover from the plots alone once messages
  // are mixed on one, so it is recorded on the cover.
  coverLines << QString("%1 figure%2 per log:").arg(options.figures.size()).arg(options.figures.size() == 1 ? "" : "s");
  int figureNumber = 0;
  for (const Figure& figure : options.figures)
  {
    ++figureNumber;
    QStringList parts;
    for (const SignalRef& ref : figure.sources)
    {
      parts << (ref.field.isEmpty() ? QString("%1 (all fields)").arg(ref.topic) : ref.topic + ref.field);
    }
    const QString title = figure.title.isEmpty() ? QString() : QString("%1 - ").arg(figure.title);
    coverLines << QString("    %1. %2%3").arg(figureNumber).arg(title, parts.join(", "));
  }
  for (const QString& line : coverLines)
  {
    painter.drawText(QRectF(0, cursorY, pageWidth, bodyMetrics.height()), Qt::AlignLeft | Qt::AlignVCenter, line);
    cursorY += bodyMetrics.height() * 1.35;
  }

  // --- one section per log -------------------------------------------
  int index = 0;
  for (const QString& path : logPaths)
  {
    const QString fileName = QFileInfo(path).fileName();
    if (progress && !progress(index, static_cast<int>(logPaths.size()), fileName))
    {
      result.cancelled = true;
      break;
    }
    ++index;

    // The bytes and the parser go out of scope with each iteration: a
    // folder's worth of parsed logs would not fit in memory, and a single
    // .ulg can be well over 100 MB.
    std::vector<char> bytes;
    QString openError;
    std::unique_ptr<LogSource> log = openLog(path, bytes, &openError);
    if (!log)
    {
      result.skipped << QString("%1 - %2").arg(fileName, openError);
      continue;
    }

    bool carriesSignals = false;
    const QVector<loganalysis::Chart> charts = buildCharts(*log, options, &carriesSignals);
    if (charts.isEmpty())
    {
      result.skipped << (carriesSignals ? QString("%1 - nothing logged from %2").arg(fileName, describeTimeWindow(options))
                                        : QString("%1 - holds none of the signals asked for").arg(fileName));
      continue;
    }
    const double duration = logDurationSec(*log);
    log.reset();
    bytes.clear();
    bytes.shrink_to_fit();

    // Each log opens its own page, so a section always starts at the top
    // and the files can be flicked through.
    newPage();
    painter.setFont(headingFont);
    painter.setPen(QColor(0x1f, 0x6f, 0xb2));
    const double headingHeight = headingMetrics.height() * 1.35;
    painter.drawText(QRectF(0, cursorY, pageWidth, headingHeight), Qt::AlignLeft | Qt::AlignVCenter,
                      QString("%1. %2").arg(result.filesDrawn + 1).arg(fileName));
    cursorY += headingHeight;

    painter.setFont(bodyFont);
    painter.setPen(QColor(0x54, 0x6e, 0x7a));
    painter.drawText(QRectF(0, cursorY, pageWidth, bodyMetrics.height()), Qt::AlignLeft | Qt::AlignVCenter,
                      QString("%1 - %2 - %3 figure%4%5")
                          .arg(formatDuration(duration))
                          .arg(QLocale().formattedDataSize(QFileInfo(path).size()))
                          .arg(charts.size())
                          .arg(charts.size() == 1 ? "" : "s")
                          .arg(hasTimeWindow(options) ? QString(" - showing %1").arg(describeTimeWindow(options))
                                                      : QString()));
    cursorY += bodyMetrics.height() * 1.6;
    painter.setPen(QPen(QColor(0xcf, 0xd8, 0xdc), writer.resolution() / 300.0));
    painter.drawLine(QPointF(0, cursorY), QPointF(pageWidth, cursorY));
    cursorY += gap;

    // Figures are all one size - the tallest that fits `perPage` of them
    // under the section heading - so a signal is the same shape on every
    // page and two logs can be compared by holding them side by side.
    const double figureHeight = (pageHeight - cursorY - gap * (perPage - 1)) / perPage;
    for (const loganalysis::Chart& chart : charts)
    {
      if (cursorY + figureHeight > pageHeight + 1.0)
      {
        newPage();
        // A continued section still says which log it belongs to: a page
        // of unlabelled axes is unreadable on its own.
        painter.setFont(bodyFont);
        painter.setPen(QColor(0x90, 0xa4, 0xae));
        painter.drawText(QRectF(0, cursorY, pageWidth, bodyMetrics.height()), Qt::AlignLeft | Qt::AlignVCenter,
                          QString("%1. %2 (continued)").arg(result.filesDrawn + 1).arg(fileName));
        cursorY += bodyMetrics.height() * 1.6;
      }
      loganalysis::paintChart(painter, chart, QRectF(0, cursorY, pageWidth, figureHeight));
      cursorY += figureHeight + gap;
      ++result.figuresDrawn;
    }
    ++result.filesDrawn;
  }

  painter.end();

  const QFileInfo written(pdfPath);
  if (!written.exists() || written.size() == 0)
  {
    result.error = QString("Could not write %1").arg(pdfPath);
  }
  return result;
}

}  // namespace logbatch
