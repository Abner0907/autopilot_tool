#pragma once

#include <QHash>
#include <QSet>
#include <QString>
#include <QStringList>

#include <functional>

#include "log_source.h"

// Writing a parsed log's timeseries out as CSV - one file per topic, all
// of them in a single folder named after the log.
//
// One file per topic rather than one file for everything: topics are
// logged at their own rates and on their own clocks, so a single table
// would either be mostly empty cells or would need resampling, and
// resampling is a decision that belongs to whoever is doing the analysis
// rather than to the exporter.
namespace logcsv
{

// Which topics (and within them, which fields) to write. An empty field
// set for a topic means every field of it - that is what selecting the
// topic row itself means, as opposed to picking individual signals.
struct Selection
{
  // Topic name -> field names, each with the leading '/' the parser uses.
  QHash<QString, QSet<QString>> topics;

  bool isEmpty() const { return topics.isEmpty(); }
};

// Everything in the log.
Selection everything(const LogSource& log);

struct Result
{
  int filesWritten = 0;
  qint64 rowsWritten = 0;
  // Topics asked for that the log does not have, or that hold no samples.
  QStringList skipped;
  // Set when the export stopped early; filesWritten counts what did land.
  QString error;
  bool cancelled = false;
};

// Writes `selection` into `directory`, which is created if it does not
// exist. `logStartUsec` is the log's time origin, so the seconds column
// matches the plots' X axis.
//
// `progress` is called before each topic with (done, total, topicName) and
// returns false to cancel; pass an empty function for no reporting.
Result exportToDirectory(const LogSource& log, double logStartUsec, const QString& directory,
                         const Selection& selection,
                         const std::function<bool(int, int, const QString&)>& progress = {});

// A topic name turned into something every filesystem accepts: topics
// carry characters that Windows refuses outright ("GPS[0]") and that would
// otherwise be silently mangled.
QString sanitizeFileName(const QString& topic);

}  // namespace logcsv
