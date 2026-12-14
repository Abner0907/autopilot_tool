#pragma once

#include <QString>
#include <QStringList>
#include <QVector>

#include <initializer_list>
#include <vector>

#include "log_source.h"

// Automatic flight-log analysis.
//
// The point of this is not to dump raw data - the Plot tab already does
// that - but to run each signal through the same five-step framework, the
// "analysis matrix":
//
//   information -> raw data -> derived metric -> anomaly detection
//                                             -> related components
//                                             -> conclusion
//
// e.g. GPS -> satellites/fix -> dropout rate -> threshold -> EKF -> "GPS
// anomaly". Every analyzer declares its own matrix rows (MatrixRow) and
// fills in the outcome, so the matrix in the report is generated from the
// implementation and cannot drift away from it.
//
// Analyzers are format-agnostic: they ask Context for a logical signal and
// list the candidate topic/column pairs for both PX4 ULog and ArduPilot
// dataflash, and the first one present wins.
namespace loganalysis
{
enum class Severity
{
  NoData,    // the log does not carry what this section needs
  Info,      // descriptive, not a judgement
  Ok,        // checked and within limits
  Warning,   // outside limits, worth a look
  Critical,  // outside limits by a margin that endangers the flight
};

QString severityName(Severity severity);
// The more serious of the two, with NoData ranking below everything.
Severity worse(Severity a, Severity b);

// One row of the analysis matrix, declared by the analyzer that fills it.
struct MatrixRow
{
  QString information;
  QString rawData;
  QString derivedMetric;
  QString detection;
  QString related;
  QString conclusion;
  Severity outcome = Severity::NoData;
};

// A derived quantity, already formatted for the report.
struct Metric
{
  QString name;
  QString value;
  QString unit;
  QString note;
};

struct Finding
{
  Severity severity = Severity::Info;
  int section = 0;
  QString title;            // the conclusion, e.g. "Excessive vibration"
  QString detail;           // what was measured and against which limit
  QString evidence;         // the numbers behind it (report section 50)
  QStringList related;      // components this implicates
  QString id;
  QString recommendation;   // what to do about it
};

// A plotted series. Colours are not chosen here: the report layer assigns
// them from its palette, so the analysis layer stays free of QtGui.
enum class ChartStyle
{
  Solid,   // a measurement
  Dashed,  // the setpoint it was supposed to follow
};

struct ChartSeries
{
  QString name;
  std::vector<double> x;
  std::vector<double> y;
  ChartStyle style = ChartStyle::Solid;
};

struct FlightInterval
{
  double start;
  double end;
  bool landingObserved;
};

struct Chart
{
  QString title;
  QString xLabel = "time (s)";
  QString yLabel;
  QVector<ChartSeries> series;
  QVector<double> thresholds;  // horizontal reference lines, e.g. a limit
  // Ground tracks need one metre to be the same length on both axes;
  // everything else is a time series and does not.
  bool equalAxes = false;
  QVector<FlightInterval> flights;
};

// One entry of the flight/event timeline. Analyzers push these as they
// find them; the report presents the flight ones (arm, takeoff, mode
// changes, land) and the event ones (errors, failsafes, messages) as two
// chronological tables.
struct TimelineEntry
{
  double timeSec = 0.0;
  bool isEvent = false;  // false = flight phase/mode, true = event/error
  QString label;
  QString detail;
  Severity severity = Severity::Info;
};

// A block of text the log carries verbatim - the boot console output,
// a `perf top` dump. Presented as it was logged, in a monospace block,
// rather than squeezed into the metric table: these are dozens of
// aligned lines and their alignment is what makes them readable.
struct TextBlock
{
  QString title;
  QString text;
  QString note;  // where it came from, e.g. "ULog INFO_MULTIPLE"
};

struct AnalysisTable
{
  QString title;
  QStringList headers;
  QVector<int> widths;  // percentages
  QVector<QStringList> rows;
  QString note;
};

struct Section
{
  int number = 0;
  QString title;
  Severity severity = Severity::NoData;
  QString summary;
  QStringList sources;  // topics the analyzer actually read
  QVector<Metric> metrics;
  QVector<AnalysisTable> tables;
  QVector<Finding> findings;
  QVector<MatrixRow> matrix;
  QVector<Chart> charts;
  QVector<TextBlock> texts;
  QVector<TimelineEntry> timeline;
};

// The report's top-level structure. Sections stay individually numbered
// (they are the unit of analysis), but they are presented grouped into
// chapters, which is how a reader works through a report.
struct Chapter
{
  int number = 0;
  QString title;
  QVector<int> sections;  // section numbers, in the order they appear
};

struct Report
{
  QString fileName;
  QString sourceSha256;
  QString analysisVersion;
  QString logFormat;
  QString generated;
  QString vehicle;
  QString firmware;
  double durationSec = 0.0;

  QVector<Section> sections;
  QVector<Chapter> chapters;
  QVector<Finding> findings;  // every finding, worst first
  QVector<TimelineEntry> timeline;  // every entry, in time order
  // The ground track, lifted to the front of the report: the first thing
  // a reader wants is where the aircraft actually went.
  Chart headlineChart;
  bool hasHeadlineChart = false;
  Severity overall = Severity::NoData;
  int criticalCount = 0;
  int warningCount = 0;
  int okCount = 0;
  int noDataCount = 0;
};

// One column of one topic, resampled onto seconds-since-log-start.
struct Signal
{
  std::vector<double> t;
  std::vector<double> v;
  QString source;  // "GPS[0]/NSats", for the report's evidence trail

  bool valid() const { return !v.empty(); }
  size_t size() const { return v.size(); }
};

// Where a logical signal might live in one of the two formats.
struct SignalRef
{
  const char* topic;
  const char* column;
  double scale = 1.0;  // to the unit the analyzer wants
};

// Descriptive statistics, computed once and reused by the analyzers.
struct Stats
{
  double min = 0.0;
  double max = 0.0;
  double mean = 0.0;
  double rms = 0.0;
  double stdev = 0.0;
  size_t count = 0;

  bool valid() const { return count > 0; }
};

Stats statsOf(const std::vector<double>& values);
// Sample at `fraction` of the sorted values (0.5 = median).
double percentile(std::vector<double> values, double fraction);

class Context
{
public:
  Context(const LogSource& log, double logStartUsec);

  const LogSource& log() const { return _log; }
  double duration() const { return _duration; }
  // Log timestamps are absolute microseconds; everything the report shows
  // is seconds from the start of the log.
  double toRelative(uint64_t timestampUsec) const
  {
    return (static_cast<double>(timestampUsec) - _logStartUsec) / 1e6;
  }
  bool isDataflash() const { return _dataflash; }

  // First candidate that exists in this log, or an invalid Signal.
  Signal signal(std::initializer_list<SignalRef> candidates) const;
  bool hasTopic(const char* topic) const;
  // Parameter value by name, or `fallback` when the log has no such one.
  double parameter(const char* name, double fallback = 0.0) const;
  bool hasParameter(const char* name) const;

  // Sorted, non-overlapping intervals. An empty list leaves the phase unknown.
  void addFlight(double start, double end, bool landingObserved);
  const QVector<FlightInterval>& flights() const { return _flights; }
  bool hasFlightWindow() const { return !_flights.isEmpty(); }
  int flightIndex(double time) const;
  bool includeTime(double time) const { return !hasFlightWindow() || flightIndex(time) >= 0; }
  double airborneSeconds() const;
  // Values of `signal` restricted to the flight window.
  std::vector<double> inFlight(const Signal& signal) const;

private:
  const LogSource& _log;
  double _logStartUsec = 0.0;
  double _duration = 0.0;
  bool _dataflash = false;
  QVector<FlightInterval> _flights;
};

// Runs every analyzer over the log and assembles the report.
Report analyse(const LogSource& log, double logStartUsec, const QString& fileName);
}  // namespace loganalysis
