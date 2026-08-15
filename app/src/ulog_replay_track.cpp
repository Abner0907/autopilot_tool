#include "ulog_replay_track.h"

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
  const char* fix;
  double latLonScale;
  double altScale;
};

const GpsLayout kGpsLayouts[] = {
  { "vehicle_gps_position", "/lat", "/lon", "/alt", "/fix_type", 1e-7, 1e-3 },
  { "GPS[0]", "/Lat", "/Lng", "/Alt", "/Status", 1.0, 1.0 },
  { "GPS", "/Lat", "/Lng", "/Alt", "/Status", 1.0, 1.0 },
};

struct AttitudeLayout
{
  const char* topic;
  const char* roll;
  const char* pitch;
  const char* yaw;
};

// PX4 has no Euler columns of its own - ULogParser derives them from the
// attitude quaternion (see addEulerAngleData) and appends them as
// q_euler/*_deg, which is exactly what the replay needs.
const AttitudeLayout kAttitudeLayouts[] = {
  { "vehicle_attitude", "/q_euler/roll_deg", "/q_euler/pitch_deg", "/q_euler/yaw_deg" },
  { "vehicle_attitude_groundtruth", "/q_euler/roll_deg", "/q_euler/pitch_deg", "/q_euler/yaw_deg" },
  { "ATT", "/Roll", "/Pitch", "/Yaw" },
};

// PX4 vehicle_status.nav_state, from NavigationState in
// vehicle_status.msg. Gaps in the numbering are free/unused slots.
QString px4ModeName(int navState)
{
  switch (navState)
  {
    case 0: return "Manual";
    case 1: return "Altitude";
    case 2: return "Position";
    case 3: return "Mission";
    case 4: return "Loiter";
    case 5: return "RTL";
    case 8: return "Land (engine fail)";
    case 9: return "Land (GPS fail)";
    case 10: return "Acro";
    case 12: return "Descend";
    case 13: return "Termination";
    case 14: return "Offboard";
    case 15: return "Stabilized";
    case 17: return "Takeoff";
    case 18: return "Land";
    case 19: return "Follow target";
    case 20: return "Precision land";
    case 21: return "Orbit";
    case 22: return "Sport";
    case 23: return "Gradual";
    default: return QString();
  }
}

// ArduCopter flight modes, as logged in MODE.Mode.
QString ardupilotModeName(int mode)
{
  switch (mode)
  {
    case 0: return "Stabilize";
    case 1: return "Acro";
    case 2: return "AltHold";
    case 3: return "Auto";
    case 4: return "Guided";
    case 5: return "Loiter";
    case 6: return "RTL";
    case 7: return "Circle";
    case 9: return "Land";
    case 11: return "Drift";
    case 13: return "Sport";
    case 14: return "Flip";
    case 15: return "AutoTune";
    case 16: return "PosHold";
    case 17: return "Brake";
    case 18: return "Throw";
    case 19: return "Avoid_ADSB";
    case 20: return "Guided_NoGPS";
    case 21: return "Smart_RTL";
    case 22: return "FlowHold";
    case 23: return "Follow";
    case 24: return "ZigZag";
    case 25: return "SystemID";
    case 26: return "Heli_Autorotate";
    case 27: return "Auto RTL";
    case 28: return "Turtle";
    default: return QString();
  }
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
  auto tsIt = log.timeseries().end();
  for (const GpsLayout& candidate : kGpsLayouts)
  {
    tsIt = log.timeseries().find(candidate.topic);
    if (tsIt != log.timeseries().end())
    {
      layout = &candidate;
      break;
    }
  }
  if (!layout)
  {
    return false;
  }

  const LogSource::Timeseries& ts = tsIt->second;
  const std::vector<double>* lat = findColumn(ts, layout->lat);
  const std::vector<double>* lon = findColumn(ts, layout->lon);
  const std::vector<double>* alt = findColumn(ts, layout->alt);
  const std::vector<double>* fix = findColumn(ts, layout->fix);
  if (!lat || !lon || !fix)
  {
    return false;
  }
  _positionTopic = layout->topic;

  const size_t count = std::min({ lat->size(), lon->size(), fix->size(), ts.timestamps.size() });
  _fixes.reserve(static_cast<int>(count));
  _positions.t.reserve(count);
  _positions.v.reserve(count);

  for (size_t i = 0; i < count; ++i)
  {
    // >= 3 is a 3D fix in both PX4's fix_type and ArduPilot's GPS.Status;
    // 0-2 (no fix / dead reckoning / 2D) have no trustworthy position.
    if ((*fix)[i] < 3.0)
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
    const auto tsIt = log.timeseries().find(layout.topic);
    if (tsIt == log.timeseries().end())
    {
      continue;
    }
    const LogSource::Timeseries& ts = tsIt->second;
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
    _attitudeTopic = layout.topic;
    _attitude.t.reserve(count);
    _attitude.v.reserve(count);
    for (size_t i = 0; i < count; ++i)
    {
      _attitude.t.push_back((static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6);
      _attitude.v.push_back({ (*roll)[i], (*pitch)[i], (*yaw)[i], 0.0 });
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
  };
  // The field names were renamed in PX4 v1.13 (x/y/z/r -> the axis
  // names); accept both so old and new logs replay.
  static const ManualLayout kManualLayouts[] = {
    { "manual_control_setpoint", "/roll", "/pitch", "/yaw", "/throttle" },
    { "manual_control_setpoint", "/y", "/x", "/r", "/z" },
    { "manual_control_input", "/roll", "/pitch", "/yaw", "/throttle" },
  };

  for (const ManualLayout& layout : kManualLayouts)
  {
    const auto tsIt = log.timeseries().find(layout.topic);
    if (tsIt == log.timeseries().end())
    {
      continue;
    }
    const LogSource::Timeseries& ts = tsIt->second;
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
    const bool bipolarThrottle = std::any_of(throttle->begin(), throttle->begin() + static_cast<std::ptrdiff_t>(count),
                                             [](double v) { return v < -0.05; });

    _sticksTopic = layout.topic;
    _sticks.t.reserve(count);
    _sticks.v.reserve(count);
    for (size_t i = 0; i < count; ++i)
    {
      const double thr = bipolarThrottle ? ((*throttle)[i] + 1.0) / 2.0 : (*throttle)[i];
      _sticks.t.push_back((static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6);
      _sticks.v.push_back({ clampUnit((*roll)[i]), clampUnit((*pitch)[i]), clampUnit((*yaw)[i]),
                            std::max(0.0, std::min(1.0, thr)) });
    }
    return true;
  }

  // --- ArduPilot: RCIN, raw PWM ------------------------------------
  const auto rcIt = log.timeseries().find("RCIN");
  if (rcIt == log.timeseries().end())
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

  const LogSource::Timeseries& ts = rcIt->second;
  const auto channel = [&ts](int number) {
    return findColumn(ts, "/C" + std::to_string(number));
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
  _sticksTopic = "RCIN";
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
    QString (*name)(int);
  };
  static const ModeLayout kLayouts[] = {
    { "vehicle_status", "/nav_state", &px4ModeName },
    { "MODE", "/Mode", &ardupilotModeName },
  };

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
      const QString name = layout.name(mode);
      _modeTimes.push_back((static_cast<double>(ts.timestamps[i]) - logStartUsec) / 1e6);
      _modeNames.push_back(name.isEmpty() ? QString("Mode %1").arg(mode) : name);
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
