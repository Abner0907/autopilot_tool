#pragma once

#include <QString>
#include <QVector>

#include <array>
#include <limits>
#include <map>
#include <vector>

#include "log_source.h"
#include "ulog_map_widget.h"  // ULogGpsFix

// Everything the replay view needs to draw one instant of the flight.
struct ULogReplayState
{
  double timeSec = 0.0;

  bool hasPosition = false;
  double lat = 0.0;
  double lon = 0.0;
  double altMeters = 0.0;

  // HUD altitude and distance use logged home when available, and the
  // first valid fix otherwise.
  double relativeAltMeters = std::numeric_limits<double>::quiet_NaN();
  double distanceMeters = std::numeric_limits<double>::quiet_NaN();
  double bearingToHomeDeg = std::numeric_limits<double>::quiet_NaN();
  bool altitudeFromHome = false;
  bool distanceFromHome = false;
  double groundSpeed = std::numeric_limits<double>::quiet_NaN();
  double climbRate = std::numeric_limits<double>::quiet_NaN();
  double batteryPercent = std::numeric_limits<double>::quiet_NaN();
  double rcPercent = std::numeric_limits<double>::quiet_NaN();
  int rcRssi = -1;  // Raw receiver units when the log only records RSSI.
  int gpsFixType = -1;
  int satellites = -1;
  int armed = -1;  // -1 unknown, 0 disarmed, 1 armed
  int readyToArm = -1;

  bool hasAttitude = false;
  double rollDeg = 0.0;
  double pitchDeg = 0.0;
  double yawDeg = 0.0;

  // Sticks, normalised to -1..1 (throttle 0..1). Both logs are mapped onto
  // the same convention: positive roll/pitch = stick right/forward,
  // positive yaw = stick right.
  bool hasSticks = false;
  double stickRoll = 0.0;
  double stickPitch = 0.0;
  double stickYaw = 0.0;
  double stickThrottle = 0.0;

  // Flight mode in force at this instant, already resolved to a name.
  bool hasMode = false;
  QString modeName;
};

struct ULogReplayMessage
{
  double timeSec;
  char level;
  QString text;
};

struct ULogReplayRcControl
{
  enum class Kind { Pulse, Switch, FlightMode, ThreePosition, Function };

  QString name;
  QString parameter;
  int channel;
  Kind kind;
  double threshold = 0.75;
  double middleThreshold = 0.25;
};

struct ULogReplayRcValue
{
  int pwm = -1;
  int position = -1;
  bool estimatedPwm = false;

  bool operator==(const ULogReplayRcValue& other) const
  {
    return pwm == other.pwm && position == other.position && estimatedPwm == other.estimatedPwm;
  }
};

// PX4 channel mappings and calibration shared by recorded and live input.
class ULogRcInputLayout
{
public:
  static constexpr int ChannelCount = 18;
  void configure(const std::map<std::string, double>& parameters);
  const std::vector<ULogReplayRcControl>& controls() const { return _controls; }
  double normalized(int channel, double pwm) const;
  ULogReplayRcValue read(const ULogReplayRcControl& control, double sample, bool normalizedInput = false) const;

private:
  struct ChannelCalibration
  {
    double minimum = 1000.0;
    double trim = 1500.0;
    double maximum = 2000.0;
    bool reversed = false;

    double normalized(double pwm) const;
    double pwm(double normalizedValue) const;
  };

  std::array<ChannelCalibration, ChannelCount> _calibration;
  std::vector<ULogReplayRcControl> _controls;
};

void setFlightDistance(ULogReplayState& state, double refLat, double refLon, bool home);

// Time-indexed flight state pulled out of a parsed log, for replay.
//
// Both supported formats are mapped onto the same channels here, so the
// replay widgets never need to know which one they are showing:
//
//   channel   PX4 ULog                          ArduPilot dataflash
//   --------  --------------------------------  ----------------------
//   position  vehicle_gps_position (lat/lon/alt) GPS[0] (Lat/Lng/Alt)
//   attitude  vehicle_attitude (q -> euler deg)  ATT (Roll/Pitch/Yaw)
//   sticks    manual_control_setpoint            RCIN (C1..C4 PWM)
//
// Times are seconds since the start of the log, i.e. the same axis the
// plots use, so a replay position is directly comparable to a plot cursor.
class ULogReplayTrack
{
public:
  void build(const LogSource& log, double logStartUsec);
  void clear();

  bool isEmpty() const { return _duration <= 0.0 && _messages.empty() && !_hasRcInputs; }
  double duration() const { return _duration; }
  const std::vector<ULogReplayMessage>& messages() const { return _messages; }
  int messageCountAt(double time) const;
  const std::vector<ULogReplayRcControl>& rcControls() const { return _rcLayout.controls(); }
  std::vector<ULogReplayRcValue> rcValuesAt(double time) const;

  // Interpolated state at `t` seconds (clamped to the log's range).
  ULogReplayState stateAt(double t) const;

  bool hasPosition() const { return !_fixes.isEmpty(); }
  bool hasAttitude() const { return !_attitude.t.empty(); }
  bool hasSticks() const { return !_sticks.t.empty(); }
  bool hasMode() const { return !_modeTimes.empty(); }

  // 3D fixes, in log order - also what the Trajectory map draws, so the
  // GPS-topic handling for both formats lives in one place.
  const QVector<ULogGpsFix>& fixes() const { return _fixes; }
  int rejectedFixes() const { return _rejectedFixes; }
  // Topic each channel came from, empty when the log has none. Shown in
  // the UI so it is obvious what is (and is not) being replayed.
  QString positionTopic() const { return _positionTopic; }
  QString attitudeTopic() const { return _attitudeTopic; }
  QString sticksTopic() const { return _sticksTopic; }
  QString modeTopic() const { return _modeTopic; }

private:
  // A resampled channel: `t` is sorted ascending and parallel to `v`.
  struct Series
  {
    std::vector<double> t;
    std::vector<std::array<double, 4>> v;

    // Linear interpolation between the bracketing samples. `angleIdx`
    // names a component that is an angle in degrees, so it is
    // interpolated the short way round instead of sweeping 359 degrees
    // back through zero.
    std::array<double, 4> at(double time, int angleIdx) const;
  };

  struct Telemetry
  {
    std::vector<std::pair<double, double>> samples;
    double at(double time, bool interpolate = false) const;
  };

  struct RcChannel
  {
    Telemetry signal;
    bool normalizedInput = false;
  };

  bool buildPosition(const LogSource& log, double logStartUsec);
  bool buildAttitude(const LogSource& log, double logStartUsec);
  bool buildSticks(const LogSource& log, double logStartUsec);
  bool buildModes(const LogSource& log, double logStartUsec);
  void buildHome(const LogSource& log, double logStartUsec);
  void buildTelemetry(const LogSource& log, double logStartUsec);
  void buildRcControls(const LogSource& log, double logStartUsec);
  void updateMotion(ULogReplayState& state, double gpsAltitude) const;

  QVector<ULogGpsFix> _fixes;
  Series _positions;  // lat, lon, alt - parallel to _fixes
  Series _attitude;   // roll, pitch, yaw (degrees)
  Series _sticks;     // roll, pitch, yaw, throttle
  Series _home;       // recorded home: lat, lon, alt
  Telemetry _gpsFix;
  Telemetry _satellites;
  Telemetry _groundSpeed;
  Telemetry _climbRate;
  Telemetry _battery;
  Telemetry _rcSignal;
  bool _rcIsPercent = false;
  Telemetry _armed;
  Telemetry _readyToArm;
  std::vector<ULogReplayMessage> _messages;
  ULogRcInputLayout _rcLayout;
  std::array<RcChannel, ULogRcInputLayout::ChannelCount> _rcChannels;
  bool _hasRcInputs = false;

  // Modes are a step signal, not a continuous one: each entry is the mode
  // that took effect at that time and holds until the next.
  std::vector<double> _modeTimes;
  std::vector<QString> _modeNames;

  int _rejectedFixes = 0;
  QString _positionTopic;
  QString _attitudeTopic;
  QString _sticksTopic;
  QString _modeTopic;

  double _duration = 0.0;
};
