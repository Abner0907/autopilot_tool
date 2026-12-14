#include "log_analysis.h"

#include <QDateTime>
#include <QMap>
#include <QRegularExpression>

#include <algorithm>
#include <tuple>
#include <cctype>
#include <cmath>

#include "log_analyzers.h"
#include "athena_version.h"

namespace loganalysis
{
QString severityName(Severity severity)
{
  switch (severity)
  {
    case Severity::NoData: return "No data";
    case Severity::Info: return "Info";
    case Severity::Ok: return "OK";
    case Severity::Warning: return "Warning";
    case Severity::Critical: return "Critical";
  }
  return "Info";
}

Severity worse(Severity a, Severity b)
{
  const auto rank = [](Severity s) {
    switch (s)
    {
      case Severity::NoData: return 0;
      case Severity::Info: return 1;
      case Severity::Ok: return 2;
      case Severity::Warning: return 3;
      case Severity::Critical: return 4;
    }
    return 0;
  };
  return rank(a) >= rank(b) ? a : b;
}

Stats statsOf(const std::vector<double>& values)
{
  Stats stats;
  if (values.empty())
  {
    return stats;
  }

  double sum = 0.0;
  double sumSquares = 0.0;
  for (double v : values)
  {
    if (!std::isfinite(v))
    {
      continue;
    }
    if (stats.count++ == 0)
    {
      stats.min = stats.max = v;
    }
    stats.min = std::min(stats.min, v);
    stats.max = std::max(stats.max, v);
    sum += v;
    sumSquares += v * v;
  }
  if (!stats.valid()) return stats;
  stats.mean = sum / static_cast<double>(stats.count);
  stats.rms = std::sqrt(sumSquares / static_cast<double>(stats.count));
  const double variance = std::max(0.0, sumSquares / static_cast<double>(stats.count) - stats.mean * stats.mean);
  stats.stdev = std::sqrt(variance);
  return stats;
}

double percentile(std::vector<double> values, double fraction)
{
  values.erase(std::remove_if(values.begin(), values.end(), [](double v) { return !std::isfinite(v); }), values.end());
  if (values.empty())
  {
    return 0.0;
  }
  fraction = std::max(0.0, std::min(1.0, fraction));
  const size_t index = static_cast<size_t>(fraction * static_cast<double>(values.size() - 1) + 0.5);
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(index), values.end());
  return values[index];
}

Context::Context(const LogSource& log, double logStartUsec) : _log(log), _logStartUsec(logStartUsec)
{
  // Dataflash message names are short and upper case; the ULog topics this
  // app reads are the PX4 uORB names. Either way, one probe is enough.
  _dataflash = _log.timeseries().count("FMT") > 0 || _log.timeseries().count("ATT") > 0 ||
                _log.timeseries().count("PARM") > 0;

  // Duration is the latest sample in the log - but not every timestamp is
  // real: PX4 parks unused setpoint topics at a sentinel timestamp near
  // the top of the uint64 range, which would otherwise report a flight
  // lasting nine trillion seconds. Ends far above the median are dropped.
  std::vector<double> ends;
  ends.reserve(_log.timeseries().size());
  for (const auto& [name, series] : _log.timeseries())
  {
    (void)name;
    if (series.timestamps.empty())
    {
      continue;
    }
    ends.push_back((static_cast<double>(series.timestamps.back()) - _logStartUsec) / 1e6);
  }
  if (!ends.empty())
  {
    std::vector<double> sorted = ends;
    std::sort(sorted.begin(), sorted.end());
    const double median = sorted[sorted.size() / 2];
    const double limit = std::max(median * 4.0, median + 300.0);
    for (double end : ends)
    {
      if (end <= limit)
      {
        _duration = std::max(_duration, end);
      }
    }
    if (_duration <= 0.0)
    {
      _duration = median;
    }
  }

}

namespace
{
// ArduPilot logs a message as "BAT" when its format declares no instance
// field and as "BAT[0]" when it does, and which one a log carries depends
// on the firmware version - the FMTU '#' unit marker arrived long after
// the messages themselves. Every instanced message is affected (BAT, IMU,
// MAG, BARO, GPS, VIBE, ESC, XKF*, ...), so the fallback belongs here
// rather than in each analyzer's candidate list.
std::map<std::string, LogSource::Timeseries>::const_iterator findTopic(
    const std::map<std::string, LogSource::Timeseries>& topics, const std::string& name)
{
  auto it = topics.find(name);
  if (it != topics.end())
  {
    return it;
  }
  // Only the *first* instance is interchangeable with the un-instanced
  // name: "BAT[0]" and "BAT" are the same pack, but "BAT[1]" is a second
  // one and must not fall back to the first, or every instance in a loop
  // resolves to the same topic.
  const auto baseIfFirstInstance = [](const std::string& text, char opener) -> std::string {
    const size_t at = opener == '[' ? text.find('[') : text.rfind('.');
    if (at == std::string::npos || at + 1 >= text.size())
    {
      return std::string();
    }
    size_t digits = at + 1;
    int value = 0;
    while (digits < text.size() && std::isdigit(static_cast<unsigned char>(text[digits])))
    {
      value = value * 10 + (text[digits] - '0');
      ++digits;
    }
    const bool consumed = opener == '[' ? (digits < text.size() && text[digits] == ']' && digits + 1 == text.size())
                                        : digits == text.size();
    if (digits == at + 1 || !consumed || value != 0)
    {
      return std::string();
    }
    return text.substr(0, at);
  };

  // "BAT[0]" or "battery_status.00" asked for, plain "BAT" logged.
  for (char opener : { '[', '.' })
  {
    const std::string base = baseIfFirstInstance(name, opener);
    if (!base.empty())
    {
      return topics.find(base);
    }
  }

  // "BAT" asked for, only "BAT[0]" or "battery_status.00" logged.
  const auto instanced = topics.find(name + "[0]");
  return instanced != topics.end() ? instanced : topics.find(name + ".00");
}
}  // namespace

bool Context::hasTopic(const char* topic) const
{
  return findTopic(_log.timeseries(), topic) != _log.timeseries().end();
}

Signal Context::signal(std::initializer_list<SignalRef> candidates) const
{
  for (const SignalRef& ref : candidates)
  {
    const auto it = findTopic(_log.timeseries(), ref.topic);
    if (it == _log.timeseries().end())
    {
      continue;
    }
    for (const auto& column : it->second.data)
    {
      if (column.first != ref.column)
      {
        continue;
      }

      Signal signal;
      const size_t count = std::min(column.second.size(), it->second.timestamps.size());
      signal.t.reserve(count);
      signal.v.reserve(count);
      for (size_t i = 0; i < count; ++i)
      {
        signal.t.push_back((static_cast<double>(it->second.timestamps[i]) - _logStartUsec) / 1e6);
        signal.v.push_back(column.second[i] * ref.scale);
      }
      // Name the topic that was actually read, not the one asked for.
      signal.source = QString::fromStdString(it->first) + QString::fromStdString(ref.column);
      return signal;
    }
  }
  return Signal();
}

double Context::parameter(const char* name, double fallback) const
{
  for (const LogSource::Parameter& param : _log.parameters())
  {
    if (param.name == name)
    {
      return param.value;
    }
  }
  return fallback;
}

bool Context::hasParameter(const char* name) const
{
  for (const LogSource::Parameter& param : _log.parameters())
  {
    if (param.name == name)
    {
      return true;
    }
  }
  return false;
}

void Context::addFlight(double start, double end, bool landingObserved)
{
  if (end > start && (_flights.isEmpty() || start >= _flights.last().end))
  {
    _flights.append({ start, end, landingObserved });
  }
}

int Context::flightIndex(double time) const
{
  const auto it = std::upper_bound(_flights.cbegin(), _flights.cend(), time,
                                  [](double t, const FlightInterval& f) { return t < f.end || (t == f.end && !f.landingObserved); });
  return it != _flights.cend() && time >= it->start ? int(it - _flights.cbegin()) : -1;
}

double Context::airborneSeconds() const
{
  double seconds = 0;
  for (const auto& flight : _flights)
  {
    seconds += flight.end - flight.start;
  }
  return seconds;
}

std::vector<double> Context::inFlight(const Signal& signal) const
{
  if (!hasFlightWindow())
  {
    return signal.v;
  }
  std::vector<double> out;
  out.reserve(signal.v.size());
  for (size_t i = 0; i < signal.v.size() && i < signal.t.size(); ++i)
  {
    if (includeTime(signal.t[i]))
    {
      out.push_back(signal.v[i]);
    }
  }
  // Retain the whole record for sparse topics with no airborne samples.
  return out.empty() ? signal.v : out;
}

namespace
{
// Stable internal IDs keep finding references independent of chapter ordering.
struct SectionSpec
{
  int number;
  const char* title;
  AnalyzerFn analyzer;
};

const SectionSpec kSections[] = {
  { 1, "Flight Metadata", &analyzeFlightMetadata },
  { 2, "Vehicle Information", &analyzeVehicleInformation },
  { 3, "Firmware Information", &analyzeFirmwareInformation },
  { 4, "Log Integrity", &analyzeLogIntegrity },
  { 5, "Flight Phase", &analyzeFlightPhase },
  { 6, "Flight Mode", &analyzeFlightMode },
  { 7, "Mission", &analyzeMission },
  { 8, "GPS", &analyzeGps },
  { 9, "Position", &analyzePosition },
  { 10, "Velocity", &analyzeVelocity },
  { 11, "Attitude", &analyzeAttitude },
  { 12, "Angular Rate", &analyzeAngularRate },
  { 13, "IMU", &analyzeImu },
  { 14, "Vibration", &analyzeVibration },
  { 15, "Compass", &analyzeCompass },
  { 16, "Barometer", &analyzeBarometer },
  { 17, "Airspeed", &analyzeAirspeed },
  { 18, "Rangefinder", &analyzeRangefinder },
  { 19, "Optical Flow", &analyzeOpticalFlow },
  { 20, "EKF / Estimator", &analyzeEkf },
  { 21, "Attitude Control", &analyzeAttitudeControl },
  { 22, "Rate Control", &analyzeRateControl },
  { 23, "Position Control", &analyzePositionControl },
  { 24, "Velocity Control", &analyzeVelocityControl },
  { 25, "Motor", &analyzeMotor },
  { 27, "ESC", &analyzeEsc },
  { 28, "Battery", &analyzeBattery },
  { 29, "Power System", &analyzePowerSystem },
  { 30, "RC", &analyzeRc },
  { 31, "Telemetry", &analyzeTelemetry },
  { 33, "CPU", &analyzeCpu },
  { 34, "Memory", &analyzeMemory },
  { 35, "Scheduler", &analyzeScheduler },
  { 36, "System Status", &analyzeSystemStatus },
  { 37, "PX4 Events", &analyzeEvents },
  { 38, "Failsafe", &analyzeFailsafe },
  { 39, "Parameters", &analyzeParameters },
  { 41, "Return to Launch (RTL)", &analyzeReturn },
  { 42, "Mission (execution)", &analyzeMissionExecution },
  { 43, "Environment", &analyzeEnvironment },
  { 44, "GPS Track", &analyzeGpsTrack },
  { 45, "Anomaly", nullptr },       // synthesised below
  { 46, "Fault", nullptr },         // synthesised below
  { 47, "Root Cause", nullptr },    // synthesised below
  { 48, "Risk", nullptr },          // synthesised below
  { 49, "Recommendation", nullptr },// synthesised below
  { 50, "Evidence", nullptr },      // synthesised below
  { 51, "Recorder extracts", nullptr },
  { 52, "Pitch tracking and event review", &analyzeTrackingReview },
  { 53, "Energy budget", &analyzeEnergyReview },
  { 54, "ESC speed comparison", &analyzeRpmReview },
};

// How the report is presented. Sections keep their own numbering (they
// are the unit of analysis and the matrix refers to them), but a reader
// works through a report chapter by chapter.
struct ChapterSpec
{
  int number;
  const char* title;
  std::initializer_list<int> sections;
};

const std::initializer_list<ChapterSpec> kChapters = {
  { 0, "Flight Trajectory", {} },   // the headline ground track
  { 1, "Executive Summary", { 52, 53, 54 } },
  { 2, "Aircraft Configuration", { 1, 2 } },
  { 3, "Firmware Information", { 3 } },
  { 4, "Log Integrity Assessment", { 4 } },
  { 5, "Flight Timeline", {} },     // rendered from the timeline
  { 6, "Flight Phase Analysis", { 5, 6, 7 } },
  { 7, "Navigation Performance", { 8, 9, 10, 44, 41, 42 } },
  { 8, "Sensor Health", { 13, 14, 15, 16, 17, 18, 19, 43 } },
  { 9, "State Estimation (EKF)", { 20 } },
  { 10, "Flight Control Performance", { 11, 12, 21, 22, 23, 24 } },
  { 11, "Actuator & Propulsion", { 25, 27 } },
  { 12, "Power System", { 28, 29 } },
  { 13, "Communication System", { 30, 31 } },
  { 14, "Flight Computer Health", { 33, 34, 35, 36 } },
  { 15, "Event Timeline", { 37, 38 } },
  { 16, "Anomaly Detection", { 45 } },
  { 17, "Critical Findings", { 46 } },
  { 18, "Diagnostic Hypotheses", { 47 } },
  { 19, "Risk Assessment", { 48 } },
  { 20, "Corrective Action", { 49 } },
  { 21, "Evidence and Methods", { 39, 50 } },
  { 22, "Recorder Appendix", { 51 } },
};

int rankOf(Severity severity)
{
  switch (severity)
  {
    case Severity::Critical: return 0;
    case Severity::Warning: return 1;
    case Severity::Ok: return 2;
    case Severity::Info: return 3;
    case Severity::NoData: return 4;
  }
  return 4;
}

Section* sectionByNumber(Report& report, int number)
{
  for (Section& section : report.sections)
  {
    if (section.number == number)
    {
      return &section;
    }
  }
  return nullptr;
}

// Sections 45-49 do not measure anything of their own: they re-read what
// the measuring sections concluded and turn it into a diagnosis. The
// chains are the "related components" column of the matrix, followed one
// step further.
void synthesise(Report& report)
{
  const auto has = [&report](const QString& titleFragment, Severity atLeast) {
    for (const Finding& finding : report.findings)
    {
      if (rankOf(finding.severity) <= rankOf(atLeast) && finding.title.contains(titleFragment, Qt::CaseInsensitive))
      {
        return true;
      }
    }
    return false;
  };

  if (Section* anomalies = sectionByNumber(report, 45))
  {
    for (const Finding& finding : report.findings)
    {
      if (finding.severity == Severity::Warning || finding.severity == Severity::Critical)
      {
        anomalies->findings.append(finding);
      }
    }
    anomalies->severity = anomalies->findings.isEmpty() ? (report.okCount ? Severity::Ok : Severity::NoData) : Severity::Warning;
    for (const Finding& finding : anomalies->findings)
    {
      anomalies->severity = worse(anomalies->severity, finding.severity);
    }
    anomalies->summary = anomalies->findings.isEmpty()
                              ? "No anomaly crossed a detection threshold."
                              : QString("%1 anomalies detected.").arg(anomalies->findings.size());
  }

  if (Section* faults = sectionByNumber(report, 46))
  {
    for (const Finding& finding : report.findings)
    {
      if (finding.severity == Severity::Critical)
      {
        faults->findings.append(finding);
      }
    }
    faults->severity = faults->findings.isEmpty() ? Severity::Info : Severity::Critical;
    faults->summary = faults->findings.isEmpty() ? "No critical finding recorded."
                                                  : QString("Critical findings: %1.").arg(faults->findings.size());
  }

  if (Section* root = sectionByNumber(report, 47))
  {
    struct Chain
    {
      const char* trigger;
      const char* companion;  // empty when the trigger alone is enough
      const char* conclusion;
      const char* explanation;
      // A chain that explains why a control loop performed badly. Once
      // one of them has fired, the catch-all "nothing else explains it,
      // so it is the tuning" must not: they contradict each other.
      bool explainsControl = false;
      bool isControlFallback = false;
    };
    // Ordered most-specific first: the first chain that matches is the
    // one reported, so "vibration -> estimator" wins over "estimator" alone.
    static const Chain kChains[] = {
      { "vibration", "Estimation", "Vibration and estimation error",
        "Compare vibration peaks with innovation spikes and IMU clipping." },
      { "vibration", "Control", "Vibration and control error",
        "Compare the error spectrum with gyro and motor frequencies.", true },
      { "GPS", "Estimation", "GNSS aiding quality",
        "Check whether fix degradation preceded the estimator warning." },
      { "Voltage sag", "Propulsion", "Power delivery",
        "Compare voltage minima with current and RPM under load." },
      { "Attitude excursion", "Failsafe", "Attitude and failsafe timing",
        "Establish the order of the attitude excursion and the failsafe transition." },
      { "clipping", "Control", "Accelerometer clipping",
        "Check for coincident clipping and tracking error.", true },
      { "No control margin", "control anomaly", "Actuator saturation",
        "Compare tracking error with saturation intervals.", true },
      { "Voltage sag", "control anomaly", "Voltage under load",
        "Compare tracking error with voltage minima and demand.", true },
      { "Control lag", "", "Delayed response",
        "Check timestamp alignment, filtering and actuator response.", true },
      { "Control oscillation", "", "Possible periodic tracking error",
        "Check for a persistent spectral peak during steady commands. Crossings alone cannot identify a gain issue.", true },
      { "control anomaly", "", "Tracking error",
        "Compare the command and response by flight mode, including setpoint availability.", false, true },
      { "Motor imbalance", "", "Uneven motor loading",
        "Compare RPM in steady hover with manoeuvres. Inspect motor mapping and load distribution." },
    };

    bool explainedControl = false;
    for (const Chain& chain : kChains)
    {
      if (!has(chain.trigger, Severity::Warning))
      {
        continue;
      }
      if (chain.companion[0] != '\0' && !has(chain.companion, Severity::Warning))
      {
        continue;
      }
      if (chain.isControlFallback && explainedControl)
      {
        continue;  // something more specific already accounted for it
      }
      explainedControl = explainedControl || chain.explainsControl;
      Finding finding;
      finding.severity = Severity::Info;
      finding.section = 47;
      finding.title = chain.conclusion;
      finding.detail = chain.explanation;
      finding.related = QStringList{ chain.trigger, chain.companion };
      finding.related.removeAll(QString());
      root->findings.append(finding);
    }
    root->severity = Severity::Info;
    root->summary = root->findings.isEmpty()
                        ? "No diagnostic rule matched."
                        : "Possible explanations based on finding labels. Timing and causality require independent verification.";
  }

  if (Section* risk = sectionByNumber(report, 48))
  {
    const Severity level = report.overall;
    risk->severity = level;
    if (level == Severity::Critical)
    {
      risk->summary = "Critical threshold exceeded. Review the affected signals, phase and event timing.";
    }
    else if (level == Severity::Warning)
    {
      risk->summary = "Review flagged measurements against the operating conditions and aircraft-specific limits.";
    }
    else
    {
      risk->summary = report.okCount ? "No threshold exceeded in the evaluated sections. Coverage may be partial."
                                     : "Insufficient measurements for an assessment.";
    }
  }

  if (Section* recommendations = sectionByNumber(report, 49))
  {
    for (const Finding& finding : report.findings)
    {
      if (finding.recommendation.isEmpty() || finding.severity == Severity::Info)
      {
        continue;
      }
      Finding entry = finding;
      entry.detail = finding.recommendation;
      entry.recommendation.clear();
      recommendations->findings.append(entry);
    }
    recommendations->severity = recommendations->findings.isEmpty() ? Severity::Ok : Severity::Info;
    recommendations->summary = recommendations->findings.isEmpty()
                                    ? "No flagged finding carries a recommendation."
                                    : QString("%1 actions suggested.").arg(recommendations->findings.size());
  }

  if (Section* evidence = sectionByNumber(report, 50))
  {
    for (const Finding& finding : report.findings)
    {
      if (finding.evidence.isEmpty())
      {
        continue;
      }
      Metric metric;
      metric.name = finding.id + "   " + finding.title;
      if (const Section* source = sectionByNumber(report, finding.section)) metric.note = source->title;
      metric.value = finding.evidence;
      evidence->metrics.append(metric);
    }
    evidence->severity = evidence->metrics.isEmpty() ? Severity::NoData : Severity::Info;
    evidence->summary = "Finding IDs link the measurements, diagnostic review and recommended actions.";
    AnalysisTable methods{ "Analysis scope", { "Method", "Interpretation" }, { 26, 74 }, {}, {} };
    methods.rows = {
      { "Time", "Seconds from the earliest topic timestamp. Landing transitions are excluded. Open intervals include the final sample." },
      { "Flight selection", "Land detector transitions when available. Otherwise motor activity estimates one envelope. Sparse signals without airborne samples may use the whole log." },
      { "Tracking", "Finite pairs with the most recent command in the same flight. RMSE weights samples equally. Peak times locate individual extremes." },
      { "Vibration spectrum", "Longest airborne interval when known. Error crossing frequency is a separate screening estimate." },
      { "Thresholds", "Paired limits list warning then critical. Rules are generic and require aircraft-specific validation." },
      { "Missing data", "No data means the check could not run. Info is descriptive. Review signal coverage before interpreting OK." }
    };
    evidence->tables.append(methods);
  }
}
}  // namespace

// Keep recorder-supplied strings out of the English edition when they use
// unsupported scripts. Keep the original bytes and source digest unchanged.
static void prepareEnglishEdition(Report& report)
{
  static const QRegularExpression unsupported(
      QStringLiteral(R"([^\x09\x0A\x0D\x20-\x7E°²³µΩΔσπ±×·≈≤≥–—−→←…‘’“”])"));
  auto clean = [](QString& text) {
    if (text.contains(unsupported)) text = "[Recorder text omitted in English edition]";
  };
  auto list = [&](QStringList& values) { for (auto& v : values) clean(v); };
  auto chart = [&](Chart& c) {
    clean(c.title); clean(c.xLabel); clean(c.yLabel);
    for (auto& s : c.series) clean(s.name);
  };
  auto findings = [&](QVector<Finding>& items) {
    for (auto& f : items)
    {
      clean(f.title); clean(f.detail); clean(f.evidence); clean(f.recommendation); list(f.related);
    }
  };
  auto events = [&](QVector<TimelineEntry>& items) {
    for (auto& e : items) { clean(e.label); clean(e.detail); }
  };
  if (report.fileName.contains(unsupported)) report.fileName = "Flight log (original name omitted)";
  clean(report.vehicle); clean(report.firmware);
  chart(report.headlineChart);
  findings(report.findings);
  events(report.timeline);
  for (auto& s : report.sections)
  {
    clean(s.title); clean(s.summary); list(s.sources);
    findings(s.findings);
    events(s.timeline);
    for (auto& c : s.charts) chart(c);
    for (auto& m : s.metrics) { clean(m.name); clean(m.value); clean(m.unit); clean(m.note); }
    for (auto& t : s.tables)
    {
      clean(t.title); clean(t.note); list(t.headers);
      for (auto& row : t.rows) list(row);
    }
    for (auto& m : s.matrix)
    {
      clean(m.information); clean(m.rawData); clean(m.derivedMetric);
      clean(m.detection); clean(m.related); clean(m.conclusion);
    }
    for (auto& block : s.texts)
    {
      clean(block.title);
      clean(block.note);
      auto lines = block.text.split('\n');
      list(lines);
      block.text = lines.join('\n');
    }
  }
}

// Recorder levels and flight screening grades describe different things.
// Keep all messages in file order and count repeated reports by producer.
static void analyzeRecorderMessages(const Context& context, Section& recorder)
{
  struct Group
  {
    int count = 0;
    int airborne = 0;
    double first = 0;
    double last = 0;
  };
  const auto& messages = context.log().logs();
  recorder.severity = Severity::Info;
  AnalysisTable extracts{ "Messages in file order", { "Time (s)", "Level", "Message" }, { 12, 15, 73 }, {}, {} };
  QMap<std::tuple<QString, QString, QString>, Group> groups;
  int warnings = 0, errors = 0, lost = 0;
  for (const auto& msg : messages)
  {
    const double t = context.toRelative(msg.timestamp);
    const QString level = LogSource::MessageLog::levelName(msg.level);
    const QString text = QString::fromStdString(msg.message);
    extracts.rows.append(QStringList{ QString::number(t, 'f', 3), level, text });
    if (level == "WARNING") ++warnings;
    else if (level == "ERROR" || level == "CRITICAL" || level == "ALERT" || level == "EMERGENCY") ++errors;
    else continue;
    const int end = text.indexOf(']');
    const QString module = text.startsWith('[') && end > 1 && end < 64 ? text.mid(1, end - 1) : "Unspecified";
    const bool commandLoss = text.contains("vehicle_command lost", Qt::CaseInsensitive);
    if (commandLoss) ++lost;
    auto& g = groups[{ level, module, commandLoss ? "vehicle_command lost" : "Other messages" }];
    if (!g.count) g.first = g.last = t;
    ++g.count;
    g.first = std::min(t, g.first);
    g.last = std::max(t, g.last);
    if (context.flightIndex(t) >= 0) ++g.airborne;
  }
  recorder.summary = QString("%1 messages, including %2 at ERROR or higher and %3 at WARNING.")
                         .arg(messages.size()).arg(errors).arg(warnings);
  if (lost) recorder.summary += QString(" %1 entries report vehicle_command lost.").arg(lost);
  if (!extracts.rows.isEmpty()) recorder.tables.append(extracts);
  if (groups.isEmpty()) return;
  AnalysisTable counts{ "Recorder warnings and errors by source",
    { "Level", "Source", "Message group", "Count", "Airborne", "First (s)", "Last (s)" },
    { 13, 23, 22, 9, 11, 11, 11 }, {},
    "Levels come from the recorder. Counts include repeated messages from different modules. "
    "They cannot establish the number of independent faults or whether a command was executed." };
  for (auto it = groups.cbegin(); it != groups.cend(); ++it)
  {
    const auto& g = it.value();
    QStringList row{ std::get<0>(it.key()), std::get<1>(it.key()), std::get<2>(it.key()) };
    row << QString::number(g.count) << (context.hasFlightWindow() ? QString::number(g.airborne) : "N/A")
        << QString::number(g.first, 'f', 3) << QString::number(g.last, 'f', 3);
    counts.rows.append(row);
  }
  recorder.tables.append(counts);
}

Report analyse(const LogSource& log, double logStartUsec, const QString& fileName)
{
  Report report;
  report.fileName = fileName;
  report.generated = QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
  report.analysisVersion = QString("Athena %1 / screening rules 2.1 / review 3").arg(ATHENA_VERSION);

  Context context(log, logStartUsec);
  report.logFormat = context.isDataflash() ? "ArduPilot dataflash (.bin)" : "PX4 ULog (.ulg)";
  report.durationSec = context.duration();

  for (const SectionSpec& spec : kSections)
  {
    Section section;
    section.number = spec.number;
    section.title = spec.title;
    if (spec.analyzer)
    {
      spec.analyzer(context, section);
    }

    // A section's severity is the worst thing it found, unless the
    // analyzer already decided (e.g. purely descriptive sections).
    for (const Finding& finding : section.findings)
    {
      section.severity = worse(section.severity, finding.severity);
    }
    for (MatrixRow& row : section.matrix)
    {
      section.severity = worse(section.severity, row.outcome);
    }
    report.sections.append(section);
  }

  // Keep long raw extracts behind measurements and review actions.
  Section* recorder = sectionByNumber(report, 51);
  recorder->texts = std::move(sectionByNumber(report, 3)->texts);
  analyzeRecorderMessages(context, *recorder);

  // Findings from the measuring sections, worst first, before the
  // synthesis sections read them back.
  for (Section& section : report.sections)
  {
    for (Chart& chart : section.charts)
    {
      if (chart.xLabel == "time (s)") chart.flights = context.flights();
    }
    int index = 0;
    for (Finding& finding : section.findings)
    {
      finding.id = QString("F%1-%2").arg(section.number, 2, 10, QChar('0')).arg(++index);
      finding.section = section.number;
      report.findings.append(finding);
    }
  }
  std::stable_sort(report.findings.begin(), report.findings.end(),
                    [](const Finding& a, const Finding& b) { return rankOf(a.severity) < rankOf(b.severity); });

  // Chapters, and the timeline the two timeline chapters read from.
  for (const ChapterSpec& spec : kChapters)
  {
    Chapter chapter;
    chapter.number = spec.number;
    chapter.title = spec.title;
    for (int number : spec.sections)
    {
      chapter.sections.append(number);
    }
    report.chapters.append(chapter);
  }

  for (const Section& section : report.sections)
  {
    for (const TimelineEntry& entry : section.timeline)
    {
      report.timeline.append(entry);
    }
    // The ground track leads the report; it is drawn by the GPS Track
    // analyzer, which marks it with equalAxes.
    for (const Chart& chart : section.charts)
    {
      if (chart.equalAxes && !report.hasHeadlineChart)
      {
        report.headlineChart = chart;
        report.hasHeadlineChart = true;
      }
    }
  }
  std::stable_sort(report.timeline.begin(), report.timeline.end(),
                    [](const TimelineEntry& a, const TimelineEntry& b) { return a.timeSec < b.timeSec; });

  for (const Section& section : report.sections)
  {
    if (section.number >= 45) continue;
    switch (section.severity)
    {
      case Severity::Critical: ++report.criticalCount; break;
      case Severity::Warning: ++report.warningCount; break;
      case Severity::Ok: ++report.okCount; break;
      case Severity::NoData: ++report.noDataCount; break;
      case Severity::Info: break;
    }
    report.overall = worse(report.overall, section.severity);
  }

  if (!report.okCount && !report.criticalCount && !report.warningCount) report.overall = Severity::NoData;
  synthesise(report);

  if (const Section* vehicle = sectionByNumber(report, 2))
  {
    for (const Metric& metric : vehicle->metrics)
    {
      if (metric.name == "Airframe")
      {
        report.vehicle = metric.value;
      }
    }
  }
  if (const Section* firmware = sectionByNumber(report, 3))
  {
    for (const Metric& metric : firmware->metrics)
    {
      if (metric.name == "Version" || metric.name == "Firmware")
      {
        report.firmware = metric.value;
      }
    }
  }
  prepareEnglishEdition(report);
  return report;
}
}  // namespace loganalysis
