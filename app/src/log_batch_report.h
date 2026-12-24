#pragma once

#include <QMap>
#include <QVector>
#include <QString>
#include <QStringList>

#include <functional>

#include "log_source.h"

// One PDF from a whole folder of flight logs.
//
// The single-log report (log_report.h) answers "is this flight healthy?".
// This answers a different question: "how did this signal behave across
// all of these flights?" - which is what a folder of logs from a test
// campaign is for. So there is no analysis here, only the plots, and the
// selection of what to plot is the same one the CSV export uses: whatever
// is picked in the viewer's curve tree.
//
// The document is organised the way the logs are: a heading per file, and
// under it the figures asked for, in order.
//
// What goes on which figure is the caller's decision rather than a rule
// here. The obvious default - a figure per message - is what the viewer
// offers, since signals of one message share a time base and usually a
// unit while two messages do not. But it is only a default: comparing an
// ESC temperature against a battery current means putting two messages on
// one pair of axes, and reading a message that mixes volts with amps
// means splitting one message across two.
namespace logbatch
{

// One signal on a figure. An empty `field` means every field of the
// message - resolved against each log in turn, and skipping the message's
// own timestamp columns, which are the X axis rather than signals on it.
struct SignalRef
{
  QString topic;
  QString field;  // carries the leading '/' the parser uses
};

// One pair of axes, carrying whatever was assigned to it.
struct Figure
{
  // Empty takes the name from the messages drawn on it, which is what
  // the per-message default wants.
  QString title;
  // Not "signals": Qt's moc turns that word into `public:`.
  QVector<SignalRef> sources;
};

struct Options
{
  // The figures to draw, in the order they should appear. A log that
  // carries none of a figure's signals simply does not get that figure.
  QVector<Figure> figures;
  // The part of each log to plot, in seconds from that log's own start -
  // the clock the figures' X axis shows. Applied to every log in the
  // folder alike. `toSec` of 0 (or anything not past `fromSec`) means "to
  // the end of the log", so the defaults plot the whole of it.
  double fromSec = 0.0;
  double toSec = 0.0;
  // Figures stacked on one landscape page.
  int figuresPerPage = 2;
  // Longest series drawn at full resolution. Anything above this is
  // reduced to the per-column extremes, which looks the same at page
  // resolution but keeps the PDF from carrying millions of segments.
  int maxPointsPerSeries = 1400;
};

struct Result
{
  int filesDrawn = 0;    // logs that produced at least one figure
  int figuresDrawn = 0;
  // Logs that produced nothing, each as "name - reason": unreadable,
  // encrypted with an unknown key, or holding none of the signals asked
  // for.
  QStringList skipped;
  // Set when the export stopped early; whatever was written is still on
  // disk and the counts above say how much.
  QString error;
  bool cancelled = false;
};

// The log files directly inside `folder` (not its subfolders), sorted by
// name. Recognised by extension - .ulg, .bin/.BIN, .tlog, .mcap - since the
// point is to pick candidates without reading every file in the folder.
QStringList findLogFiles(const QString& folder);

// Every message in a log and the fields inside it, keyed by message name
// (QMap, so both come out sorted). Field names carry the leading '/' the
// parser uses, and a message's fields are its signals in full - a PX4
// esc_status holds "/esc.00/esc_temperature" and sixty-odd others, so
// choosing what to plot has to reach inside a message, not just name it.
using MessageFields = QMap<QString, QStringList>;

// The signals available to plot, from the first log in `paths` that
// opens. Which log that was is written to `fromFile`.
//
// Only one file is read: the point is to offer a choice, and a folder of
// logs from one aircraft carries the same messages throughout. A message
// that some later log happens not to have is reported as skipped when the
// export runs.
MessageFields listSignals(const QStringList& paths, QString* fromFile);

// Parses each log in turn and paints it into one landscape PDF at
// `pdfPath`. Only one log is held in memory at a time: a folder of them
// does not fit otherwise.
//
// `progress` is called before each file with (done, total, fileName) and
// returns false to cancel; pass an empty function for no reporting.
Result exportFolderPdf(const QStringList& logPaths, const QString& pdfPath, const QString& folderLabel,
                       const Options& options,
                       const std::function<bool(int, int, const QString&)>& progress = {});

}  // namespace logbatch
