#include "ulog_replay_track.h"

#include "flight_modes.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace
{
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

void ULogReplayTrack::build(const LogSource& log, double logStartUsec)
{
  clear();

  buildPosition(log, logStartUsec);
  buildAttitude(log, logStartUsec);
  buildSticks(log, logStartUsec);
  buildModes(log, logStartUsec);

  // The replay runs over whatever the log actually contains: a log with
  // attitude but no GPS still replays, and vice versa.
  for (const Series* series : { &_positions, &_attitude, &_sticks })
  {
    if (!series->t.empty())
    {
      _duration = std::max(_duration, series->t.back());
    }
  }
}

void ULogReplayTrack::clear()
{
  _fixes.clear();
  _positions = Series();
  _attitude = Series();
  _sticks = Series();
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
  FoundTopic found;
  for (const GpsLayout& candidate : kGpsLayouts)
  {
    found = findTopic(log, candidate.topic);
    if (found.ts)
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
  const std::vector<double>* lat = findColumn(ts, layout->lat);
  const std::vector<double>* lon = findColumn(ts, layout->lon);
  const std::vector<double>* alt = findColumn(ts, layout->alt);
  const std::vector<double>* fix = layout->fix ? findColumn(ts, layout->fix) : nullptr;
  if (!lat || !lon || (layout->fix && !fix))
  {
    return false;
  }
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
    if (fix && (*fix)[i] < 3.0)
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
    if (std::abs(f.lat) < 1e-9 && std::abs(f.lon) < 1e-9)
    {
      ++_rejectedFixes;
      continue;
    }

    _fixes.append(f);
    _positions.t.push_back(f.timeSec);
    _positions.v.push_back({ f.lat, f.lon, f.altMeters, 0.0 });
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
      _attitude.t.push_back((static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6);
      _attitude.v.push_back({ (*roll)[i] * layout.scale, (*pitch)[i] * layout.scale, (*yaw)[i] * layout.scale, 0.0 });
    }
    return true;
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

ULogReplayState ULogReplayTrack::stateAt(double t) const
{
  ULogReplayState state;
  state.timeSec = t;

  if (!_positions.t.empty())
  {
    const std::array<double, 4> p = _positions.at(t, -1);
    state.hasPosition = true;
    state.lat = p[0];
    state.lon = p[1];
    state.altMeters = p[2];
  }
  if (!_attitude.t.empty())
  {
    const std::array<double, 4> a = _attitude.at(t, /*angleIdx=*/2);
    state.hasAttitude = true;
    state.rollDeg = a[0];
    state.pitchDeg = a[1];
    state.yawDeg = a[2];
  }
  if (!_sticks.t.empty())
  {
    const std::array<double, 4> s = _sticks.at(t, -1);
    state.hasSticks = true;
    state.stickRoll = s[0];
    state.stickPitch = s[1];
    state.stickYaw = s[2];
    state.stickThrottle = s[3];
  }
  if (!_modeTimes.empty())
  {
    // Step signal: the entry in force is the last one at or before `t`.
    const auto after = std::upper_bound(_modeTimes.begin(), _modeTimes.end(), t);
    const size_t index = (after == _modeTimes.begin()) ? 0 : static_cast<size_t>(after - _modeTimes.begin() - 1);
    state.hasMode = true;
    state.modeName = _modeNames[index];
  }
  return state;
}
