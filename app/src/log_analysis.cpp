#include "log_analysis.h"

#include <QDateTime>

#include <algorithm>
#include <cctype>
#include <cmath>

#include "log_analyzers.h"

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

  stats.count = values.size();
  stats.min = values.front();
  stats.max = values.front();
  double sum = 0.0;
  double sumSquares = 0.0;
  for (double v : values)
  {
    stats.min = std::min(stats.min, v);
    stats.max = std::max(stats.max, v);
    sum += v;
    sumSquares += v * v;
  }
  stats.mean = sum / static_cast<double>(values.size());
  stats.rms = std::sqrt(sumSquares / static_cast<double>(values.size()));
  const double variance = std::max(0.0, sumSquares / static_cast<double>(values.size()) - stats.mean * stats.mean);
  stats.stdev = std::sqrt(variance);
  return stats;
}

double percentile(std::vector<double> values, double fraction)
{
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
  _flightStart = 0.0;
  _flightEnd = 0.0;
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

void Context::setFlightWindow(double start, double end)
{
  _flightStart = start;
  _flightEnd = end;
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
    if (signal.t[i] >= _flightStart && signal.t[i] <= _flightEnd)
    {
      out.push_back(signal.v[i]);
    }
  }
  // A window that catches nothing (sparse topic) is worse than no window.
  return out.empty() ? signal.v : out;
}

namespace
{
// The report's table of contents, exactly as specified. Sections with no
// analyzer yet are still listed, and say so - a silently missing section
// would read as "nothing to report", which is not the same thing.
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
  { 26, "Actuator", nullptr },
  { 27, "ESC", &analyzeEsc },
  { 28, "Battery", &analyzeBattery },
  { 29, "Power System", &analyzePowerSystem },
  { 30, "RC", &analyzeRc },
  { 31, "Telemetry", &analyzeTelemetry },
  { 32, "MAVLink", nullptr },
  { 33, "CPU", &analyzeCpu },
  { 34, "Memory", &analyzeMemory },
  { 35, "Scheduler", &analyzeScheduler },
  { 36, "System Status", &analyzeSystemStatus },
  { 37, "PX4 Events", &analyzeEvents },
  { 38, "Failsafe", &analyzeFailsafe },
  { 39, "Parameters", &analyzeParameters },
  { 40, "Geofence", nullptr },
  { 41, "Navigation", nullptr },
  { 42, "Mission (execution)", &analyzeMissionExecution },
  { 43, "Environment", &analyzeEnvironment },
  { 44, "GPS Track", &analyzeGpsTrack },
  { 45, "Anomaly", nullptr },       // synthesised below
  { 46, "Fault", nullptr },         // synthesised below
  { 47, "Root Cause", nullptr },    // synthesised below
  { 48, "Risk", nullptr },          // synthesised below
  { 49, "Recommendation", nullptr },// synthesised below
  { 50, "Evidence", nullptr },      // synthesised below
  { 51, "Human Diagnosis", nullptr },
  { 52, "Historical Comparison", nullptr },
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
  { 1, "Executive Summary", {} },   // rendered from the findings
  { 2, "Aircraft Configuration", { 1, 2 } },
  { 3, "Firmware Information", { 3 } },
  { 4, "Log Integrity Assessment", { 4 } },
  { 5, "Flight Timeline", {} },     // rendered from the timeline
  { 6, "Flight Phase Analysis", { 5, 6, 7 } },
  { 7, "Navigation Performance", { 8, 9, 10, 44, 40, 41, 42 } },
  { 8, "Sensor Health", { 13, 14, 15, 16, 17, 18, 19, 43 } },
  { 9, "State Estimation (EKF)", { 20 } },
  { 10, "Flight Control Performance", { 11, 12, 21, 22, 23, 24 } },
  { 11, "Actuator & Propulsion", { 25, 26, 27 } },
  { 12, "Power System", { 28, 29 } },
  { 13, "Communication System", { 30, 31, 32 } },
  { 14, "Flight Computer Health", { 33, 34, 35, 36 } },
  { 15, "Event Timeline", { 37, 38 } },
  { 16, "Anomaly Detection", { 45 } },
  { 17, "Failure Analysis", { 46 } },
  { 18, "Root Cause Analysis", { 47 } },
  { 19, "Risk Assessment", { 48 } },
  { 20, "Corrective Action", { 49 } },
  { 21, "Appendix", { 39, 50, 51, 52 } },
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
    anomalies->severity = anomalies->findings.isEmpty() ? Severity::Ok : Severity::Warning;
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
    faults->severity = faults->findings.isEmpty() ? Severity::Ok : Severity::Critical;
    faults->summary = faults->findings.isEmpty() ? "No fault-level condition found."
                                                  : QString("%1 fault-level conditions.").arg(faults->findings.size());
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
      { "vibration", "Estimation", "Vibration is the likely root cause of the estimator anomaly",
        "High airframe vibration aliases into the accelerometers, which inflates EKF innovations and "
        "degrades the position/velocity estimate." },
      { "vibration", "Control", "Vibration is the likely root cause of the control anomaly",
        "Vibration corrupts the rate estimate the controller closes the loop on, which shows up as "
        "tracking error before it shows up as an attitude excursion.", true, false },
      { "GPS", "Estimation", "GPS quality is the likely root cause of the estimator anomaly",
        "Loss of fix or a degraded solution removes the position aiding the EKF depends on." },
      { "Voltage sag", "Propulsion", "Power delivery is the likely root cause of the propulsion anomaly",
        "Voltage collapsing under load limits available thrust, which the mixer answers with more "
        "output until it saturates." },
      { "Attitude excursion", "Failsafe", "Loss of control ending in a failsafe",
        "The vehicle left its commanded attitude and a failsafe followed - the failsafe is the "
        "consequence, so the attitude excursion is where to start reading." },
      { "clipping", "Control", "Accelerometer saturation is the likely root cause of the control anomaly",
        "Clipped accelerometer samples are lost data: the controller and estimator both work from a "
        "corrupted picture of the airframe for as long as it lasts.", true, false },
      { "No control margin", "control anomaly", "Saturated actuators are the likely root cause of the control anomaly",
        "The loop was already demanding everything the mixer could give, so its error is a shortage of "
        "authority rather than a tuning problem - gains cannot buy thrust that is not there.", true, false },
      { "Voltage sag", "control anomaly", "Power delivery is the likely root cause of the control anomaly",
        "Voltage collapsing under load takes away the thrust the controller is asking for, and the loop "
        "reports the shortfall as tracking error.", true, false },
      { "Excessive vibration", "Rate control", "Vibration is the likely root cause of the rate loop's error",
        "The rate loop closes on the gyro signal: vibration in that signal is fed straight back into the "
        "motors, so the loop chases noise instead of the command.", true, false },
      { "Control lag", "", "The loop is limited by actuator response, not by its gains",
        "The response arrives late rather than wrong, which points at motor and ESC response time or at "
        "gyro filtering, not at the PID values.", true, false },
      { "Control oscillation", "", "Loop gains are too high for this airframe",
        "Sustained ringing with real amplitude and no vibration behind it is the classic signature of too "
        "much P or D in the loop that is ringing.", true, false },
      { "control anomaly", "", "Control tuning is the remaining explanation",
        "The loop tracks poorly while vibration, saturation and power delivery are all within limits, "
        "which leaves the gains themselves - most often set too conservatively for the airframe.", false, true },
      { "Motor imbalance", "", "Airframe or propulsion asymmetry",
        "A persistent output imbalance means the airframe needs asymmetric thrust to hold level - a "
        "bent arm, a damaged propeller, or a centre-of-gravity offset." },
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
      finding.severity = Severity::Warning;
      finding.section = 47;
      finding.title = chain.conclusion;
      finding.detail = chain.explanation;
      finding.related = QStringList{ chain.trigger, chain.companion };
      finding.related.removeAll(QString());
      root->findings.append(finding);
    }
    root->severity = root->findings.isEmpty() ? Severity::Ok : Severity::Warning;
    root->summary = root->findings.isEmpty()
                        ? "No cross-component causal chain matched; anomalies (if any) look independent."
                        : "Causal chains linking the anomalies below.";
  }

  if (Section* risk = sectionByNumber(report, 48))
  {
    Severity level = Severity::Ok;
    for (const Finding& finding : report.findings)
    {
      level = worse(level, finding.severity);
    }
    risk->severity = level;
    if (level == Severity::Critical)
    {
      risk->summary = "High: at least one measurement crossed a critical limit. Do not fly again until "
                      "the findings below are resolved.";
    }
    else if (level == Severity::Warning)
    {
      risk->summary = "Medium: measurements outside their normal band. The vehicle flew, but with less "
                      "margin than it should have.";
    }
    else
    {
      risk->summary = "Low: every measurement that could be checked stayed inside its limits.";
    }
  }

  if (Section* recommendations = sectionByNumber(report, 49))
  {
    for (const Finding& finding : report.findings)
    {
      if (finding.recommendation.isEmpty())
      {
        continue;
      }
      Finding entry = finding;
      entry.detail = finding.recommendation;
      entry.section = 49;
      recommendations->findings.append(entry);
    }
    recommendations->severity = recommendations->findings.isEmpty() ? Severity::Ok : Severity::Info;
    recommendations->summary = recommendations->findings.isEmpty()
                                    ? "Nothing to action."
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
      metric.name = QString("%1 (section %2)").arg(finding.title).arg(finding.section);
      metric.value = finding.evidence;
      evidence->metrics.append(metric);
    }
    evidence->severity = evidence->metrics.isEmpty() ? Severity::NoData : Severity::Info;
    evidence->summary = "Measurements behind every finding above, for independent checking.";
  }

  if (Section* human = sectionByNumber(report, 51))
  {
    human->severity = Severity::NoData;
    human->summary = "Reserved for the reviewer's own conclusion; this tool does not fill it in.";
  }
  if (Section* history = sectionByNumber(report, 52))
  {
    history->severity = Severity::NoData;
    history->summary = "Needs a baseline of previous flights from the same airframe; not available from "
                        "a single log.";
  }
}
}  // namespace

Report analyse(const LogSource& log, double logStartUsec, const QString& fileName)
{
  Report report;
  report.fileName = fileName;
  report.generated = QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss");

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
    else if (section.summary.isEmpty())
    {
      section.summary = "No analyzer for this section yet.";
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

  // Findings from the measuring sections, worst first, before the
  // synthesis sections read them back.
  for (Section& section : report.sections)
  {
    for (Finding& finding : section.findings)
    {
      finding.section = section.number;
      report.findings.append(finding);
    }
  }
  std::stable_sort(report.findings.begin(), report.findings.end(),
                    [](const Finding& a, const Finding& b) { return rankOf(a.severity) < rankOf(b.severity); });

  synthesise(report);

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
  return report;
}
}  // namespace loganalysis
