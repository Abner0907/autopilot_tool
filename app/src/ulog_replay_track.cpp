#include "ulog_replay_track.h"

#include "flight_modes.h"
#include "math_constants.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <map>
#include <string_view>

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// Where each format keeps the GPS fix, and how its columns have to be
// scaled: PX4 logs raw int32 (1e-7 deg, mm), while DataflashParser has
// already applied the dataflash format-char multipliers, so GPS.Lat/Lng
// arrive in degrees and GPS.Alt in metres.
struct GpsLayout
{
  const char* topic;
  const char* lat;
  const char* lon;
  const char* alt;
  // Null when the topic has no fix-quality field, as MAVLink's filtered
  // GLOBAL_POSITION_INT does not - it is only published once the estimator
  // has a position, so there is nothing to screen out.
  const char* fix;
  double latLonScale;
  double altScale;
};

const GpsLayout kGpsLayouts[] = {
  { "vehicle_gps_position", "/lat", "/lon", "/alt", "/fix_type", 1e-7, 1e-3 },
  { "vehicle_gps_position", "/latitude_deg", "/longitude_deg", "/altitude_msl_m", "/fix_type", 1.0, 1.0 },
  { "vehicle_gps_position", "/latitude", "/longitude", "/altitude_msl", "/fix_type", 1.0, 1.0 },
  { "GPS[0]", "/Lat", "/Lng", "/Alt", "/Status", 1.0, 1.0 },
  { "GPS", "/Lat", "/Lng", "/Alt", "/Status", 1.0, 1.0 },
  // MAVLink telemetry: the estimator's position first, the raw receiver
  // only if the log has no estimate in it.
  { "GLOBAL_POSITION_INT", "/lat", "/lon", "/alt", nullptr, 1e-7, 1e-3 },
  { "GPS_RAW_INT", "/lat", "/lon", "/alt", "/fix_type", 1e-7, 1e-3 },
};

struct AttitudeLayout
{
  const char* topic;
  const char* roll;
  const char* pitch;
  const char* yaw;
  double scale;  // to degrees
};

// PX4 has no Euler columns of its own - ULogParser derives them from the
// attitude quaternion (see addEulerAngleData) and appends them as
// q_euler/*_deg, which is exactly what the replay needs.
const AttitudeLayout kAttitudeLayouts[] = {
  { "vehicle_attitude", "/q_euler/roll_deg", "/q_euler/pitch_deg", "/q_euler/yaw_deg", 1.0 },
  { "vehicle_attitude_groundtruth", "/q_euler/roll_deg", "/q_euler/pitch_deg", "/q_euler/yaw_deg", 1.0 },
  { "ATT", "/Roll", "/Pitch", "/Yaw", 1.0 },
  // MAVLink ATTITUDE is in radians.
  { "ATTITUDE", "/roll", "/pitch", "/yaw", 180.0 / 3.14159265358979323846 },
};

struct FoundTopic
{
  std::string name;
  const LogSource::Timeseries* ts = nullptr;
};

// Looks a topic up by name, falling back to a suffixed one.
//
// A telemetry log carries several MAVLink systems, and TlogParser names
// the ones that are not the vehicle "TOPIC.<sysid>_<compid>". Some of the
// channels the replay wants live there by nature: MANUAL_CONTROL is sent
// *to* the vehicle by the ground station, so it only ever exists under a
// suffix.
FoundTopic findTopic(const LogSource& log, const std::string& topic)
{
  const auto exact = log.timeseries().find(topic);
  if (exact != log.timeseries().end())
  {
    return { exact->first, &exact->second };
  }
  const std::string prefix = topic + ".";
  for (const auto& [name, ts] : log.timeseries())
  {
    if (name.rfind(prefix, 0) == 0)
    {
      return { name, &ts };
    }
  }
  return {};
}

const std::vector<double>* findColumn(const LogSource::Timeseries& ts, const std::string& name)
{
  for (const auto& column : ts.data)
  {
    if (column.first == name)
    {
      return &column.second;
    }
  }
  return nullptr;
}

double clampUnit(double v)
{
  return std::max(-1.0, std::min(1.0, v));
}

double distanceMeters(double lat1, double lon1, double lat2, double lon2)
{
  constexpr double radians = PI / 180.0;
  constexpr double earthRadius = 6371008.8;
  const double latHalf = std::sin((lat2 - lat1) * radians / 2.0);
  const double lonHalf = std::sin((lon2 - lon1) * radians / 2.0);
  const double a = latHalf * latHalf + std::cos(lat1 * radians) * std::cos(lat2 * radians) * lonHalf * lonHalf;
  return 2.0 * earthRadius * std::asin(std::sqrt(std::clamp(a, 0.0, 1.0)));
}
}  // namespace

std::array<double, 4> ULogReplayTrack::Series::at(double time, int angleIdx) const
{
  if (t.empty())
  {
    return { 0.0, 0.0, 0.0, 0.0 };
  }
  if (time <= t.front())
  {
    return v.front();
  }
  if (time >= t.back())
  {
    return v.back();
  }

  const auto upper = std::lower_bound(t.begin(), t.end(), time);
  const size_t hi = static_cast<size_t>(upper - t.begin());
  if (*upper == time)
  {
    return v[hi];
  }
  const size_t lo = hi - 1;
  const double span = t[hi] - t[lo];
  const double f = span > 0.0 ? (time - t[lo]) / span : 0.0;

  std::array<double, 4> out{};
  for (int i = 0; i < 4; ++i)
  {
    const double a = v[lo][static_cast<size_t>(i)];
    const double b = v[hi][static_cast<size_t>(i)];
    if (i == angleIdx)
    {
      // Shortest way round, so a 359 -> 1 degree step interpolates
      // through 0 rather than backwards across the whole circle.
      double delta = std::fmod(b - a + 540.0, 360.0) - 180.0;
      out[static_cast<size_t>(i)] = a + f * delta;
    }
    else
    {
      out[static_cast<size_t>(i)] = a + f * (b - a);
    }
  }
  return out;
}

double ULogReplayTrack::Telemetry::at(double time, bool interpolate) const
{
  const auto after = std::upper_bound(samples.begin(), samples.end(), time,
                                      [](double t, const auto& sample) { return t < sample.first; });
  if (after == samples.begin())
  {
    return kNaN;
  }
  const auto& [t, value] = *(after - 1);
  if (!interpolate || after == samples.end() || t == time)
  {
    return value;
  }
  const double fraction = (time - t) / (after->first - t);
  return value + fraction * (after->second - value);
}

void ULogReplayTrack::build(const LogSource& log, double logStartUsec)
{
  clear();

  buildPosition(log, logStartUsec);
  buildAttitude(log, logStartUsec);
  buildSticks(log, logStartUsec);
  buildModes(log, logStartUsec);
  buildHome(log, logStartUsec);
  buildTelemetry(log, logStartUsec);
  buildRcControls(log, logStartUsec);

  // The replay runs over whatever the log actually contains: a log with
  // attitude but no GPS still replays, and vice versa.
  for (const Series* series : { &_positions, &_attitude, &_sticks })
  {
    if (!series->t.empty())
    {
      _duration = std::max(_duration, series->t.back());
    }
  }
  if (!_modeTimes.empty())
  {
    _duration = std::max(_duration, _modeTimes.back());
  }
  for (const Telemetry* channel :
       { &_gpsFix, &_satellites, &_groundSpeed, &_climbRate, &_battery, &_rcSignal, &_armed, &_readyToArm })
  {
    if (!channel->samples.empty())
    {
      _duration = std::max(_duration, channel->samples.back().first);
    }
  }
  _messages.reserve(log.logs().size());
  for (const auto& message : log.logs())
  {
    const double time = (static_cast<double>(message.timestamp) - logStartUsec) / 1e6;
    QString text = QString::fromStdString(message.message).trimmed();
    if (!text.isEmpty())
    {
      _messages.push_back({ std::max(0.0, time), message.level, std::move(text) });
    }
  }
  std::stable_sort(_messages.begin(), _messages.end(), [](const auto& a, const auto& b) {
    return a.timeSec < b.timeSec;
  });
  if (!_messages.empty())
  {
    _duration = std::max(_duration, _messages.back().timeSec);
  }
}

int ULogReplayTrack::messageCountAt(double time) const
{
  const auto after = std::upper_bound(_messages.begin(), _messages.end(), time,
                                      [](double t, const ULogReplayMessage& message) { return t < message.timeSec; });
  return static_cast<int>(after - _messages.begin());
}

double ULogRcInputLayout::ChannelCalibration::normalized(double pwmValue) const
{
  const double span = pwmValue >= trim ? maximum - trim : trim - minimum;
  const double value = std::clamp((pwmValue - trim) / span, -1.0, 1.0);
  return reversed ? -value : value;
}

double ULogRcInputLayout::ChannelCalibration::pwm(double normalizedValue) const
{
  const double value = reversed ? -normalizedValue : normalizedValue;
  return trim + value * (value >= 0.0 ? maximum - trim : trim - minimum);
}

void ULogRcInputLayout::configure(const std::map<std::string, double>& parameters)
{
  using Kind = ULogReplayRcControl::Kind;
  _controls.clear();
  _calibration = {};
  const auto parameterValue = [&](const std::string& name, double fallback) {
    const auto it = parameters.find(name);
    return it != parameters.end() && std::isfinite(it->second) ? it->second : fallback;
  };

  for (const auto& [parameter, value] : parameters)
  {
    constexpr std::string_view prefix = "RC_MAP_";
    // FLTM_BTN is a channel bitmask, as opposed to the scalar channel mappings.
    if (parameter.substr(0, prefix.size()) != prefix || parameter == "RC_MAP_FLTM_BTN" ||
        !(value >= 1 && value <= ChannelCount && std::floor(value) == value))
    {
      continue;
    }
    const auto function = parameter.substr(prefix.size());
    const QString key = QString::fromLatin1(parameter.data(), static_cast<int>(parameter.size()));
    QString name = QString::fromLatin1(function.data(), static_cast<int>(function.size()));
    const bool isSwitch = name.endsWith("_SW");
    if (isSwitch)
    {
      name.chop(3);
    }
    QString thresholdName = "RC_" + name + "_TH";
    Kind kind = isSwitch ? Kind::Switch : Kind::Pulse;
    double defaultThreshold = 0.75;
    if (function == "FLTMODE")
    {
      name = "FLIGHT MODE";
      kind = Kind::FlightMode;
    }
    else if (function == "MODE_SW")
    {
      kind = Kind::ThreePosition;
      thresholdName = "RC_AUTO_TH";
    }
    else if (function == "ACT_HOLD" || function == "ACT_PIC" || function == "ACT_VIDEO")
    {
      name = function == "ACT_HOLD" ? "HOLD" : (function == "ACT_PIC" ? "PHOTO" : "VIDEO");
      kind = Kind::Switch;
      defaultThreshold = function == "ACT_HOLD" ? 0.75 : 0.5;
    }
    else if (function == "ARM_SW" || function == "KILL_SW")
    {
      thresholdName = "RC_" + name + "SWITCH_TH";
    }
    else if (function == "GB_PITCH")
    {
      thresholdName = "RC_GBP_TH";
      kind = Kind::Switch;
    }
    else if (function == "STAB_SW")
    {
      defaultThreshold = 0.5;
    }
    name.replace('_', ' ');
    const double threshold = std::clamp(parameterValue(thresholdName.toStdString(), defaultThreshold), -1.0, 1.0);
    const double middleThreshold = std::clamp(parameterValue("RC_ASSIST_TH", 0.25), -1.0, 1.0);
    _controls.push_back({ name, key, static_cast<int>(value), kind, threshold, middleThreshold });
  }

  _controls.push_back({ "Fn1", {}, 15, Kind::Function });
  _controls.push_back({ "Fn2", {}, 14, Kind::Function });
  _controls.push_back({ "Fn3", {}, 16, Kind::Function });
  const auto order = [](Kind kind) {
    if (kind == Kind::Pulse)
    {
      return 2;
    }
    return kind == Kind::Function ? 0 : 1;
  };
  std::stable_sort(_controls.begin(), _controls.end(), [&](const auto& a, const auto& b) {
    const int group = order(a.kind);
    const int otherGroup = order(b.kind);
    if (group != otherGroup)
    {
      return group < otherGroup;
    }
    return group != 0 && a.channel < b.channel;
  });

  for (const auto& control : _controls)
  {
    auto& channel = _calibration[control.channel - 1];
    const std::string prefix = "RC" + std::to_string(control.channel) + "_";
    const double minimum = parameterValue(prefix + "MIN", 1000.0);
    const double maximum = parameterValue(prefix + "MAX", 2000.0);
    if (minimum > 0.0 && maximum < 65535.0 && minimum < maximum)
    {
      channel.minimum = minimum;
      channel.maximum = maximum;
    }
    const double center = (channel.minimum + channel.maximum) / 2.0;
    const double trim = parameterValue(prefix + "TRIM", center);
    channel.trim = trim > channel.minimum && trim < channel.maximum ? trim : center;
    channel.reversed = parameterValue(prefix + "REV", 1.0) < 0.0;
  }

}

double ULogRcInputLayout::normalized(int channel, double pwm) const
{
  return _calibration[channel - 1].normalized(pwm);
}

void ULogReplayTrack::buildRcControls(const LogSource& log, double logStartUsec)
{
  std::map<std::string, double> parameters;
  for (const auto& parameter : log.parameters())
  {
    if (parameter.name.rfind("RC", 0) == 0)
    {
      parameters[parameter.name] = parameter.value;
    }
  }
  _rcLayout.configure(parameters);
  constexpr int kRcChannelCount = ULogRcInputLayout::ChannelCount;
  std::array<bool, kRcChannelCount> used{};
  for (const auto& control : _rcLayout.controls())
  {
    used[control.channel - 1] = true;
  }

  struct RcLayout
  {
    const char* topic;
    const char* field;
    const char* channelCount;
    const char* lost;
    const char* failsafe;
    bool array;
    bool normalized;
  };
  const RcLayout layouts[] = {
    { "input_rc", "/values.%1", "/channel_count", "/rc_lost", "/rc_failsafe", true, false },
    { "RCIN", "/C%1", nullptr, nullptr, nullptr, false, false },
    { "RC_CHANNELS", "/chan%1_raw", "/chancount", nullptr, nullptr, false, false },
    { "RC_CHANNELS_RAW", "/chan%1_raw", nullptr, nullptr, nullptr, false, false },
    { "rc_channels", "/channels.%1", "/channel_count", "/signal_lost", nullptr, true, true },
  };
  for (const auto& layout : layouts)
  {
    const auto found = findTopic(log, layout.topic);
    if (!found.ts)
    {
      continue;
    }
    const auto& ts = *found.ts;
    const auto* channelCount = layout.channelCount ? findColumn(ts, layout.channelCount) : nullptr;
    const auto* lost = layout.lost ? findColumn(ts, layout.lost) : nullptr;
    const auto* failsafe = layout.failsafe ? findColumn(ts, layout.failsafe) : nullptr;
    const auto flagClear = [](const std::vector<double>* column, size_t i) {
      return !column || (i < column->size() && (*column)[i] == 0.0);
    };
    for (int index = 0; index < kRcChannelCount; ++index)
    {
      auto& channel = _rcChannels[index];
      if (!used[index] || !channel.signal.samples.empty())
      {
        continue;
      }
      const int number = index + 1;
      const auto field = QString(layout.field).arg(layout.array ? index : number, layout.array ? 2 : 0, 10, QChar('0'));
      const auto* values = findColumn(ts, field.toStdString());
      if (!values)
      {
        continue;
      }
      const size_t count = std::min(ts.timestamps.size(), values->size());
      bool hasReading = false;
      auto& samples = channel.signal.samples;
      for (size_t i = 0; i < count; ++i)
      {
        const double raw = (*values)[i];
        const bool inRange = layout.normalized ? raw >= -1.0 && raw <= 1.0 : raw > 0.0 && raw < 65535.0;
        const bool channelPresent = !channelCount || (i < channelCount->size() && (*channelCount)[i] >= number);
        const bool valid = inRange && channelPresent && flagClear(lost, i) && flagClear(failsafe, i);
        hasReading |= valid;
        const double reading = valid ? raw : kNaN;
        const double time = (static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6;
        if (samples.empty() || (reading != samples.back().second &&
                                (std::isfinite(reading) || std::isfinite(samples.back().second))))
        {
          samples.emplace_back(time, reading);
        }
      }
      if (hasReading)
      {
        channel.normalizedInput = layout.normalized;
        _hasRcInputs = true;
        _duration = std::max(_duration, (static_cast<double>(ts.timestamps[count - 1]) - logStartUsec) / 1e6);
      }
      else
      {
        samples.clear();
      }
    }
  }
}

ULogReplayRcValue ULogRcInputLayout::read(const ULogReplayRcControl& control, double sample, bool normalizedInput) const
{
  using Kind = ULogReplayRcControl::Kind;
  const auto& channel = _calibration[control.channel - 1];
  ULogReplayRcValue value;
  if (std::isfinite(sample))
  {
    const double pwm = normalizedInput ? channel.pwm(sample) : sample;
    const double normalizedValue = normalizedInput ? sample : channel.normalized(sample);
    const double fraction = (normalizedValue + 1.0) / 2.0;
    value.pwm = qRound(pwm);
    value.estimatedPwm = normalizedInput;
    switch (control.kind)
    {
      case Kind::Pulse:
        break;
      case Kind::Function:
        value.position = pwm > 1500.0 ? 1 : 0;
        value.pwm = value.position == 1 ? 2000 : 1000;
        value.estimatedPwm = false;
        break;
      case Kind::Switch:
        value.position = control.threshold < 0.0 ? fraction < -control.threshold : fraction > control.threshold;
        break;
      case Kind::FlightMode:
        {
          // PX4 gives the outer slots extra range around the calibrated endpoints.
          constexpr int slotCount = 6;
          constexpr double halfWidth = 1.0 / slotCount;
          const double slot = ((normalizedValue + 1.05) * slotCount + halfWidth) / 2.10 + halfWidth + 1.0;
          value.position = std::clamp(static_cast<int>(slot), 1, slotCount);
        }
        break;
      case Kind::ThreePosition:
        if (control.threshold < 0.0 ? fraction < -control.middleThreshold : fraction > control.threshold)
        {
          value.position = 2;
        }
        else
        {
          value.position = control.middleThreshold < 0.0 ? fraction < -control.threshold
                                                         : fraction > control.middleThreshold;
        }
        break;
    }
  }
  return value;
}

std::vector<ULogReplayRcValue> ULogReplayTrack::rcValuesAt(double time) const
{
  std::vector<ULogReplayRcValue> values;
  values.reserve(_rcLayout.controls().size());
  for (const auto& control : _rcLayout.controls())
  {
    const auto& channel = _rcChannels[control.channel - 1];
    values.push_back(_rcLayout.read(control, channel.signal.at(time), channel.normalizedInput));
  }
  return values;
}

void ULogReplayTrack::clear()
{
  _fixes.clear();
  _positions = Series();
  _attitude = Series();
  _sticks = Series();
  _home = Series();
  _gpsFix.samples.clear();
  _satellites.samples.clear();
  _groundSpeed.samples.clear();
  _climbRate.samples.clear();
  _battery.samples.clear();
  _rcSignal.samples.clear();
  _rcIsPercent = false;
  _armed.samples.clear();
  _readyToArm.samples.clear();
  _messages.clear();
  _rcChannels = {};
  _rcLayout = {};
  _hasRcInputs = false;
  _modeTimes.clear();
  _modeNames.clear();
  _rejectedFixes = 0;
  _positionTopic.clear();
  _attitudeTopic.clear();
  _sticksTopic.clear();
  _modeTopic.clear();
  _duration = 0.0;
}

bool ULogReplayTrack::buildPosition(const LogSource& log, double logStartUsec)
{
  const GpsLayout* layout = nullptr;
  const std::vector<double>* lat = nullptr;
  const std::vector<double>* lon = nullptr;
  const std::vector<double>* fix = nullptr;
  FoundTopic found;
  for (const GpsLayout& candidate : kGpsLayouts)
  {
    found = findTopic(log, candidate.topic);
    if (!found.ts)
    {
      continue;
    }
    lat = findColumn(*found.ts, candidate.lat);
    lon = findColumn(*found.ts, candidate.lon);
    fix = candidate.fix ? findColumn(*found.ts, candidate.fix) : nullptr;
    if (lat && lon && (!candidate.fix || fix))
    {
      layout = &candidate;
      break;
    }
  }
  if (!layout)
  {
    return false;
  }

  const LogSource::Timeseries& ts = *found.ts;
  const std::vector<double>* alt = findColumn(ts, layout->alt);
  _positionTopic = QString::fromStdString(found.name);

  const size_t count =
      std::min({ lat->size(), lon->size(), fix ? fix->size() : lat->size(), ts.timestamps.size() });
  _fixes.reserve(static_cast<int>(count));
  _positions.t.reserve(count);
  _positions.v.reserve(count);

  for (size_t i = 0; i < count; ++i)
  {
    // >= 3 is a 3D fix in both PX4's fix_type and ArduPilot's GPS.Status;
    // 0-2 (no fix / dead reckoning / 2D) have no trustworthy position.
    if (fix && (!std::isfinite((*fix)[i]) || (*fix)[i] < 3.0))
    {
      ++_rejectedFixes;
      continue;
    }

    ULogGpsFix f;
    f.lat = (*lat)[i] * layout->latLonScale;
    f.lon = (*lon)[i] * layout->latLonScale;
    f.altMeters = (alt && i < alt->size()) ? (*alt)[i] * layout->altScale : 0.0;
    f.timeSec = (static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6;

    // A "valid" fix at exactly 0/0 is the null island artefact of an
    // uninitialised receiver, not a real position.
    if (!std::isfinite(f.lat) || !std::isfinite(f.lon) || std::abs(f.lat) > 90.0 || std::abs(f.lon) > 180.0 ||
        (std::abs(f.lat) < 1e-9 && std::abs(f.lon) < 1e-9))
    {
      ++_rejectedFixes;
      continue;
    }

    const bool hasAltitude = alt && i < alt->size() && std::isfinite(f.altMeters);
    f.altMeters = hasAltitude ? f.altMeters : 0.0;
    _fixes.append(f);
    _positions.t.push_back(f.timeSec);
    _positions.v.push_back({ f.lat, f.lon, f.altMeters, hasAltitude ? f.altMeters : kNaN });
  }
  return !_fixes.isEmpty();
}

bool ULogReplayTrack::buildAttitude(const LogSource& log, double logStartUsec)
{
  for (const AttitudeLayout& layout : kAttitudeLayouts)
  {
    const FoundTopic found = findTopic(log, layout.topic);
    if (!found.ts)
    {
      continue;
    }
    const LogSource::Timeseries& ts = *found.ts;
    const std::vector<double>* roll = findColumn(ts, layout.roll);
    const std::vector<double>* pitch = findColumn(ts, layout.pitch);
    const std::vector<double>* yaw = findColumn(ts, layout.yaw);
    if (!roll || !pitch || !yaw)
    {
      continue;
    }

    const size_t count = std::min({ roll->size(), pitch->size(), yaw->size(), ts.timestamps.size() });
    if (count == 0)
    {
      continue;
    }
    _attitudeTopic = QString::fromStdString(found.name);
    _attitude.t.reserve(count);
    _attitude.v.reserve(count);
    for (size_t i = 0; i < count; ++i)
    {
      if (!std::isfinite((*roll)[i]) || !std::isfinite((*pitch)[i]) || !std::isfinite((*yaw)[i]))
      {
        continue;
      }
      _attitude.t.push_back((static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6);
      _attitude.v.push_back({ (*roll)[i] * layout.scale, (*pitch)[i] * layout.scale, (*yaw)[i] * layout.scale, 0.0 });
    }
    if (!_attitude.t.empty())
    {
      return true;
    }
  }
  return false;
}

bool ULogReplayTrack::buildSticks(const LogSource& log, double logStartUsec)
{
  // --- PX4: manual_control_setpoint, already normalised -------------
  struct ManualLayout
  {
    const char* topic;
    const char* roll;
    const char* pitch;
    const char* yaw;
    const char* throttle;
    double scale;  // to -1..1
  };
  // The field names were renamed in PX4 v1.13 (x/y/z/r -> the axis
  // names); accept both so old and new logs replay.
  static const ManualLayout kManualLayouts[] = {
    { "manual_control_setpoint", "/roll", "/pitch", "/yaw", "/throttle", 1.0 },
    { "manual_control_setpoint", "/y", "/x", "/r", "/z", 1.0 },
    { "manual_control_input", "/roll", "/pitch", "/yaw", "/throttle", 1.0 },
    // MAVLink telemetry: axes are -1000..1000, throttle either that or
    // 0..1000 - which the bipolar check below tells apart, as it does for
    // PX4's two conventions.
    { "MANUAL_CONTROL", "/y", "/x", "/r", "/z", 1e-3 },
  };

  for (const ManualLayout& layout : kManualLayouts)
  {
    const FoundTopic found = findTopic(log, layout.topic);
    if (!found.ts)
    {
      continue;
    }
    const LogSource::Timeseries& ts = *found.ts;
    const std::vector<double>* roll = findColumn(ts, layout.roll);
    const std::vector<double>* pitch = findColumn(ts, layout.pitch);
    const std::vector<double>* yaw = findColumn(ts, layout.yaw);
    const std::vector<double>* throttle = findColumn(ts, layout.throttle);
    if (!roll || !pitch || !yaw || !throttle)
    {
      continue;
    }

    const size_t count =
        std::min({ roll->size(), pitch->size(), yaw->size(), throttle->size(), ts.timestamps.size() });
    if (count == 0)
    {
      continue;
    }

    // Throttle is 0..1 in older logs and -1..1 in newer ones; the only
    // reliable tell is whether it ever goes negative.
    const double scale = layout.scale;
    const bool bipolarThrottle = std::any_of(throttle->begin(), throttle->begin() + static_cast<std::ptrdiff_t>(count),
                                             [scale](double v) { return v * scale < -0.05; });

    _sticksTopic = QString::fromStdString(found.name);
    _sticks.t.reserve(count);
    _sticks.v.reserve(count);
    for (size_t i = 0; i < count; ++i)
    {
      const double raw = (*throttle)[i] * scale;
      const double thr = bipolarThrottle ? (raw + 1.0) / 2.0 : raw;
      _sticks.t.push_back((static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6);
      _sticks.v.push_back({ clampUnit((*roll)[i] * scale), clampUnit((*pitch)[i] * scale),
                            clampUnit((*yaw)[i] * scale), std::max(0.0, std::min(1.0, thr)) });
    }
    return true;
  }

  // --- raw PWM: ArduPilot's RCIN, or MAVLink's RC_CHANNELS ----------
  // Same data under two spellings: "C1".."C4" against "chan1_raw"..
  struct PwmLayout
  {
    const char* topic;
    const char* prefix;
    const char* suffix;
  };
  static const PwmLayout kPwmLayouts[] = {
    { "RCIN", "/C", "" },
    { "RC_CHANNELS", "/chan", "_raw" },
    { "RC_CHANNELS_RAW", "/chan", "_raw" },
  };

  const PwmLayout* pwm = nullptr;
  FoundTopic pwmTopic;
  for (const PwmLayout& candidate : kPwmLayouts)
  {
    pwmTopic = findTopic(log, candidate.topic);
    if (pwmTopic.ts)
    {
      pwm = &candidate;
      break;
    }
  }
  if (!pwm)
  {
    return false;
  }

  // RCMAP_* says which input channel carries which axis (1/2/3/4 by
  // default); the log carries the parameters, so honour them.
  auto mappedChannel = [&log](const char* paramName, int fallback) {
    for (const LogSource::Parameter& param : log.parameters())
    {
      if (param.name == paramName)
      {
        const int channel = static_cast<int>(param.value);
        if (channel >= 1 && channel <= 16)
        {
          return channel;
        }
      }
    }
    return fallback;
  };
  const int rollCh = mappedChannel("RCMAP_ROLL", 1);
  const int pitchCh = mappedChannel("RCMAP_PITCH", 2);
  const int throttleCh = mappedChannel("RCMAP_THROTTLE", 3);
  const int yawCh = mappedChannel("RCMAP_YAW", 4);

  const LogSource::Timeseries& ts = *pwmTopic.ts;
  const auto channel = [&ts, pwm](int number) {
    return findColumn(ts, pwm->prefix + std::to_string(number) + pwm->suffix);
  };
  const std::vector<double>* roll = channel(rollCh);
  const std::vector<double>* pitch = channel(pitchCh);
  const std::vector<double>* yaw = channel(yawCh);
  const std::vector<double>* throttle = channel(throttleCh);
  if (!roll || !pitch || !yaw || !throttle)
  {
    return false;
  }

  const size_t count =
      std::min({ roll->size(), pitch->size(), yaw->size(), throttle->size(), ts.timestamps.size() });
  if (count == 0)
  {
    return false;
  }
  _sticksTopic = QString::fromStdString(pwmTopic.name);
  _sticks.t.reserve(count);
  _sticks.v.reserve(count);
  // Nominal RC range: 1000-2000us, centred at 1500us. Using the nominal
  // range rather than the log's own min/max keeps a barely-moved stick
  // from being drawn as a full-scale deflection.
  const auto centred = [](double pwm) { return clampUnit((pwm - 1500.0) / 500.0); };
  for (size_t i = 0; i < count; ++i)
  {
    _sticks.t.push_back((static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6);
    _sticks.v.push_back({ centred((*roll)[i]), centred((*pitch)[i]), centred((*yaw)[i]),
                          std::max(0.0, std::min(1.0, ((*throttle)[i] - 1000.0) / 1000.0)) });
  }
  return true;
}

bool ULogReplayTrack::buildModes(const LogSource& log, double logStartUsec)
{
  // PX4 logs vehicle_status at a fixed rate, ArduPilot logs MODE only on
  // a change; either way only the transitions are kept, so the lookup is
  // "the mode that was last commanded before this instant".
  struct ModeLayout
  {
    const char* topic;
    const char* column;
    bool dataflash;
  };
  static const ModeLayout kLayouts[] = {
    { "vehicle_status", "/nav_state", false },
    { "MODE", "/Mode", true },
  };

  // --- MAVLink telemetry: HEARTBEAT --------------------------------
  // A tlog usually holds more than one heartbeat source (the ground
  // station sends its own), which TlogParser keeps as separate topics -
  // so every HEARTBEAT topic is tried, and the ones that are not a
  // vehicle's are skipped sample by sample.
  for (const auto& [topicName, ts] : log.timeseries())
  {
    if (topicName != "HEARTBEAT" && topicName.rfind("HEARTBEAT.", 0) != 0)
    {
      continue;
    }
    const std::vector<double>* custom = findColumn(ts, "/custom_mode");
    const std::vector<double>* autopilot = findColumn(ts, "/autopilot");
    const std::vector<double>* base = findColumn(ts, "/base_mode");
    const std::vector<double>* type = findColumn(ts, "/type");
    if (!custom || !autopilot || !base)
    {
      continue;
    }

    const size_t count = std::min({ custom->size(), autopilot->size(), base->size(), ts.timestamps.size() });
    QString previous;
    for (size_t i = 0; i < count; ++i)
    {
      // MAV_TYPE_GCS / MAV_AUTOPILOT_INVALID: a ground station or a
      // peripheral announcing itself, not a vehicle with a flight mode.
      const int autopilotType = static_cast<int>((*autopilot)[i]);
      if (autopilotType == 8 || (type && static_cast<int>((*type)[i]) == 6))
      {
        continue;
      }
      const QString name = mavlinkFlightModeName(autopilotType, static_cast<unsigned>((*custom)[i]),
                                                 static_cast<unsigned>((*base)[i]));
      if (name == previous)
      {
        continue;
      }
      previous = name;
      _modeTimes.push_back((static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6);
      _modeNames.push_back(name);
    }
    if (!_modeTimes.empty())
    {
      _modeTopic = QString::fromStdString(topicName);
      return true;
    }
  }

  for (const ModeLayout& layout : kLayouts)
  {
    const auto tsIt = log.timeseries().find(layout.topic);
    if (tsIt == log.timeseries().end())
    {
      continue;
    }
    const LogSource::Timeseries& ts = tsIt->second;
    const std::vector<double>* values = findColumn(ts, layout.column);
    if (!values || values->empty())
    {
      continue;
    }

    const size_t count = std::min(values->size(), ts.timestamps.size());
    int previous = -1;
    for (size_t i = 0; i < count; ++i)
    {
      const int mode = static_cast<int>((*values)[i]);
      if (mode == previous)
      {
        continue;
      }
      previous = mode;
      const QString name = flightModeName(mode, layout.dataflash);
      _modeTimes.push_back((static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6);
      _modeNames.push_back(name);
    }
    if (!_modeTimes.empty())
    {
      _modeTopic = layout.topic;
      return true;
    }
  }
  return false;
}

void ULogReplayTrack::buildHome(const LogSource& log, double logStartUsec)
{
  auto found = findTopic(log, "home_position");
  const bool mavlink = !found.ts;
  if (mavlink)
  {
    found = findTopic(log, "HOME_POSITION");
  }
  if (!found.ts)
  {
    return;
  }
  const auto& ts = *found.ts;
  const auto* lat = findColumn(ts, mavlink ? "/latitude" : "/lat");
  const auto* lon = findColumn(ts, mavlink ? "/longitude" : "/lon");
  const auto* alt = findColumn(ts, mavlink ? "/altitude" : "/alt");
  const auto* validPosition = findColumn(ts, "/valid_hpos");
  const auto* validAltitude = findColumn(ts, "/valid_alt");
  const auto sample = [](const auto* column, size_t i) { return column && i < column->size() ? (*column)[i] : kNaN; };
  for (size_t i = 0; i < ts.timestamps.size(); ++i)
  {
    const double latDeg = sample(lat, i) * (mavlink ? 1e-7 : 1.0);
    const double lonDeg = sample(lon, i) * (mavlink ? 1e-7 : 1.0);
    const bool hasPosition = (mavlink || sample(validPosition, i) == 1.0) &&
                             std::abs(latDeg) <= 90.0 && std::abs(lonDeg) <= 180.0 &&
                             (latDeg != 0.0 || lonDeg != 0.0);
    const double altitude = sample(alt, i) * (mavlink ? 1e-3 : 1.0);
    const bool hasAltitude = (mavlink ? hasPosition : sample(validAltitude, i) == 1.0) && std::isfinite(altitude);
    _home.t.push_back((static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6);
    _home.v.push_back({ hasPosition ? latDeg : kNaN, hasPosition ? lonDeg : kNaN, hasAltitude ? altitude : kNaN, 0.0 });
  }
}

void ULogReplayTrack::buildTelemetry(const LogSource& log, double logStartUsec)
{
  constexpr double maxValue = std::numeric_limits<double>::max();
  struct Field
  {
    const char* topic;
    const char* column;
    double minimum;
    double maximum;
    double scale = 1.0;
    const char* secondAxis = nullptr;  // Optional east velocity for horizontal speed.
    const char* validColumn = nullptr;
    double (*convert)(double) = nullptr;
  };

  const auto load = [&](Telemetry& channel, std::initializer_list<Field> fields) {
    for (const Field& field : fields)
    {
      const FoundTopic found = findTopic(log, field.topic);
      if (!found.ts)
      {
        continue;
      }
      const auto& ts = *found.ts;
      const auto* values = findColumn(ts, field.column);
      const auto* east = field.secondAxis ? findColumn(ts, field.secondAxis) : nullptr;
      const auto* valid = field.validColumn ? findColumn(ts, field.validColumn) : nullptr;
      if (!values || (field.secondAxis && !east))
      {
        continue;
      }
      const size_t count = std::min(ts.timestamps.size(), values->size());
      bool hasData = false;
      channel.samples.reserve(count);
      for (size_t i = 0; i < count; ++i)
      {
        double value = (*values)[i];
        if (east)
        {
          value = i < east->size() ? std::hypot(value, (*east)[i]) : kNaN;
        }
        if (!(value >= field.minimum && value <= field.maximum) ||
            (valid && (i >= valid->size() || (*valid)[i] != 1.0)))
        {
          value = kNaN;
        }
        else
        {
          hasData = true;
        }
        if (field.convert && std::isfinite(value))
        {
          value = field.convert(value);
        }
        channel.samples.emplace_back((static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6, value * field.scale);
      }
      if (hasData)
      {
        return;
      }
      channel.samples.clear();
    }
  };

  const std::string positionTopic = _positionTopic.toStdString();
  if (positionTopic.rfind("GPS[", 0) == 0 || positionTopic == "GPS")
  {
    load(_gpsFix, { { positionTopic.c_str(), "/Status", 0, 8 } });
    load(_satellites, { { positionTopic.c_str(), "/NSats", 0, 254 } });
  }
  else
  {
    load(_gpsFix, { { "vehicle_gps_position", "/fix_type", 0, 8 }, { "GPS_RAW_INT", "/fix_type", 0, 8 } });
    load(_satellites, { { "vehicle_gps_position", "/satellites_used", 0, 254 },
                        { "GPS_RAW_INT", "/satellites_visible", 0, 254 } });
  }
  load(_groundSpeed, { { "vehicle_local_position", "/vx", 0, maxValue, 1, "/vy", "/v_xy_valid" },
                        { "vehicle_gps_position", "/vel_m_s", 0, maxValue, 1, nullptr, "/vel_ned_valid" },
                        { "GPS[0]", "/Spd", 0, maxValue }, { "GPS", "/Spd", 0, maxValue },
                        { "GLOBAL_POSITION_INT", "/vx", 0, maxValue, 0.01, "/vy" },
                        { "VFR_HUD", "/groundspeed", 0, maxValue }, { "GPS_RAW_INT", "/vel", 0, 65534, 0.01 } });
  load(_climbRate, { { "vehicle_local_position", "/vz", -maxValue, maxValue, -1, nullptr, "/v_z_valid" },
                      { "vehicle_gps_position", "/vel_d_m_s", -maxValue, maxValue, -1, nullptr, "/vel_ned_valid" },
                      { "vehicle_gps_position", "/vel_down", -maxValue, maxValue, -1, nullptr, "/vel_ned_valid" },
                      { "GPS[0]", "/VZ", -maxValue, maxValue, -1 }, { "GPS", "/VZ", -maxValue, maxValue, -1 },
                      { "GLOBAL_POSITION_INT", "/vz", -32768, 32767, -0.01 }, { "VFR_HUD", "/climb", -maxValue, maxValue } });
  load(_battery, { { "battery_status", "/remaining", 0, 1, 100, nullptr, "/connected" },
                   { "BATTERY_STATUS", "/battery_remaining", 0, 100 }, { "SYS_STATUS", "/battery_remaining", 0, 100 },
                   { "BAT[0]", "/RemPct", 0, 100 }, { "BAT", "/RemPct", 0, 100 } });
  load(_rcSignal, { { "input_rc", "/rssi", 0, 100 } });
  _rcIsPercent = !_rcSignal.samples.empty();
  if (!_rcIsPercent)
  {
    load(_rcSignal, { { "RC_CHANNELS", "/rssi", 0, 254 }, { "RC_CHANNELS_RAW", "/rssi", 0, 254 } });
  }
  const auto px4Armed = [](double value) { return value == 2.0 ? 1.0 : 0.0; };
  const auto mavlinkArmed = [](double value) { return (static_cast<unsigned>(value) & 128U) != 0 ? 1.0 : 0.0; };
  load(_armed, { { "actuator_armed", "/armed", 0, 1 },
                  { "vehicle_status", "/arming_state", 0, 6, 1, nullptr, nullptr, px4Armed },
                  { "ARM", "/ArmState", 0, 1 } });
  load(_readyToArm, { { "actuator_armed", "/ready_to_arm", 0, 1 } });
  const std::string modeTopic = _modeTopic.toStdString();
  if (_armed.samples.empty() && modeTopic.rfind("HEARTBEAT", 0) == 0)
  {
    load(_armed, { { modeTopic.c_str(), "/base_mode", 0, 255, 1, nullptr, nullptr, mavlinkArmed } });
  }
}

void setFlightDistance(ULogReplayState& state, double refLat, double refLon, bool home)
{
  state.distanceFromHome = home;
  state.distanceMeters = distanceMeters(state.lat, state.lon, refLat, refLon);
  if (home && state.distanceMeters > 1.0)
  {
    constexpr double radians = PI / 180.0;
    const double lat = state.lat * radians;
    const double homeLat = refLat * radians;
    const double dLon = (refLon - state.lon) * radians;
    state.bearingToHomeDeg = std::atan2(std::sin(dLon) * std::cos(homeLat),
                                        std::cos(lat) * std::sin(homeLat) -
                                            std::sin(lat) * std::cos(homeLat) * std::cos(dLon)) / radians;
  }
}

void ULogReplayTrack::updateMotion(ULogReplayState& state, double gpsAltitude) const
{
  const double time = state.timeSec;
  state.groundSpeed = _groundSpeed.at(time, true);
  state.climbRate = _climbRate.at(time, true);
  if (!state.hasPosition)
  {
    return;
  }

  const auto& origin = _fixes.front();
  state.relativeAltMeters = gpsAltitude - _positions.v.front()[3];
  const auto afterHome = std::upper_bound(_home.t.begin(), _home.t.end(), time);
  if (afterHome != _home.t.begin())
  {
    const auto& home = _home.v[afterHome - _home.t.begin() - 1];
    if (std::isfinite(home[2]))
    {
      state.altitudeFromHome = true;
      state.relativeAltMeters = gpsAltitude - home[2];
    }
    if (std::isfinite(home[0]))
    {
      setFlightDistance(state, home[0], home[1], true);
    }
  }
  if (!state.distanceFromHome)
  {
    setFlightDistance(state, origin.lat, origin.lon, false);
  }

  // Fall back to the local GPS segment for logs without velocity. Large
  // gaps are left blank, since the log does not describe motion in them.
  if (_fixes.size() < 2 || time > _positions.t.back() ||
      (std::isfinite(state.groundSpeed) && std::isfinite(state.climbRate)))
  {
    return;
  }
  const auto after = std::upper_bound(_positions.t.begin(), _positions.t.end(), time);
  const auto hi = std::clamp(after - _positions.t.begin(), std::ptrdiff_t(1),
                             static_cast<std::ptrdiff_t>(_positions.t.size() - 1));
  const auto lo = hi - 1;
  const double dt = _positions.t[hi] - _positions.t[lo];
  if (dt <= 0.0 || dt > 5.0)
  {
    return;
  }
  const auto& a = _positions.v[lo];
  const auto& b = _positions.v[hi];
  if (!std::isfinite(state.groundSpeed))
  {
    state.groundSpeed = distanceMeters(a[0], a[1], b[0], b[1]) / dt;
  }
  if (!std::isfinite(state.climbRate))
  {
    state.climbRate = (b[3] - a[3]) / dt;
  }
}

ULogReplayState ULogReplayTrack::stateAt(double t) const
{
  ULogReplayState state;
  state.timeSec = t;

  const auto status = [t](const Telemetry& channel) {
    const double value = channel.at(t);
    return std::isfinite(value) ? static_cast<int>(value) : -1;
  };
  state.gpsFixType = status(_gpsFix);
  state.satellites = status(_satellites);
  state.armed = status(_armed);
  state.readyToArm = status(_readyToArm);
  state.batteryPercent = _battery.at(t, true);
  if (_rcIsPercent)
  {
    state.rcPercent = _rcSignal.at(t);
  }
  else
  {
    state.rcRssi = status(_rcSignal);
  }

  double gpsAltitude = kNaN;
  const bool usesEstimator = _positionTopic == "GLOBAL_POSITION_INT" || _positionTopic.startsWith("GLOBAL_POSITION_INT.");
  if (!_positions.t.empty() && t >= _positions.t.front() && (state.gpsFixType < 0 || state.gpsFixType >= 3 || usesEstimator))
  {
    const std::array<double, 4> p = _positions.at(t, -1);
    state.hasPosition = true;
    state.lat = p[0];
    state.lon = p[1];
    state.altMeters = p[2];
    gpsAltitude = p[3];
  }
  updateMotion(state, gpsAltitude);
  if (!_attitude.t.empty() && t >= _attitude.t.front())
  {
    const std::array<double, 4> a = _attitude.at(t, /*angleIdx=*/2);
    state.hasAttitude = true;
    state.rollDeg = a[0];
    state.pitchDeg = a[1];
    state.yawDeg = a[2];
  }
  if (!_sticks.t.empty() && t >= _sticks.t.front())
  {
    const std::array<double, 4> s = _sticks.at(t, -1);
    state.hasSticks = true;
    state.stickRoll = s[0];
    state.stickPitch = s[1];
    state.stickYaw = s[2];
    state.stickThrottle = s[3];
  }
  if (!_modeTimes.empty() && t >= _modeTimes.front())
  {
    // Step signal: the entry in force is the last one at or before `t`.
    const auto after = std::upper_bound(_modeTimes.begin(), _modeTimes.end(), t);
    const size_t index = static_cast<size_t>(after - _modeTimes.begin() - 1);
    state.hasMode = true;
    state.modeName = _modeNames[index];
  }
  return state;
}
