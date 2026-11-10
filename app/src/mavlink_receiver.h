#pragma once

#include <QObject>
#include <QByteArray>
#include <QElapsedTimer>
#include <QMap>
#include <QStringList>
#include <QTimer>
#include <array>
#include <deque>

#include <mavlink.h>
// AUTOPILOT_VERSION lives in the "standard" dialect in this vendored
// mavlink copy (common/common.h only forward-references its message-info
// macro), so it needs its own include.
#include <standard/mavlink_msg_autopilot_version.h>

// Tracks whether each field-group of the two AHRS' SCALED_IMU/
// SCALED_PRESSURE streams (and DISTANCE_SENSOR's current_distance) is
// actively changing. A group is "fresh" if its value(s) changed the last
// time the corresponding message was received; the timestamp of that last
// change is exposed so the UI can decide when a group has gone stale.
class MavlinkReceiver : public QObject
{
  Q_OBJECT
public:
  // Which of the two AHRS a reading came from. AHRS1 is SCALED_IMU (26)
  // and SCALED_PRESSURE (29), AHRS2 is SCALED_IMU2 (116) and
  // SCALED_PRESSURE2 (137) - this airframe carries two of each sensor,
  // and the point of showing them is being able to compare them.
  enum Ahrs
  {
    Ahrs1 = 0,
    Ahrs2,
    AhrsCount
  };

  enum Group
  {
    Accel1 = 0,
    Gyro1,
    Mag1,
    PressureAlt1,
    Accel2,
    Gyro2,
    Mag2,
    PressureAlt2,
    DistanceSensor,
    // BATTERY_STATUS.id == 123 is this vehicle's sentinel for "the smart
    // battery is actually talking to the autopilot" (see
    // handleBatteryStatus()); any other id means the link/battery isn't
    // communicating properly.
    BatteryComm,
    // Split from a single "Battery Lock" group: BATTERY_STATUS reports one
    // fault_bitmask/battery_function pair per lock actuator, and left/right
    // can fault independently (see handleBatteryStatus()).
    BatteryLockLeft,
    BatteryLockRight,
    // The two GPS modules, each judged fit or not on its own report: a
    // 3D fix, an HDOP under kGpsMaxEph and more than kGpsMinSatellites
    // satellites (see handleGpsRaw()). Left is the second receiver
    // (GPS2_RAW), right the first (GPS_RAW_INT) - which is also the only
    // one that reports a heading.
    GpsLeft,
    GpsRight,
    // GPS_RAW_INT's yaw field: a moving-baseline heading. The message
    // uses 0 for "this GPS does not provide yaw" and UINT16_MAX for
    // "configured to, but cannot right now", so neither counts as good.
    GpsHeading,
    // CURRENT_EVENT_SEQUENCE's flag bits, which this firmware uses to
    // report two things the GPS needs: valid RTCM MSM7 corrections on
    // either receiver (bit 0 or bit 1), and the pulse-per-second line
    // (bit 2).
    GpsRtcm,
    Pps,
    GroupCount
  };

  // A GPS producing a moving-baseline heading drops the odd report: yaw
  // arrives as 0 ("this receiver does not provide yaw") for a message or
  // two and then comes back. Treating each of those as a fault made the
  // heading indicator flash, so the heading counts as lost only once the
  // zeros have run this long without a real one in between.
  static constexpr qint64 kGpsHeadingZeroGraceMs = 1000;

  // The group holding one quantity for one AHRS, so callers can loop over
  // the two units instead of naming eight enumerators.
  static Group accelGroup(Ahrs ahrs) { return ahrs == Ahrs1 ? Accel1 : Accel2; }
  static Group gyroGroup(Ahrs ahrs) { return ahrs == Ahrs1 ? Gyro1 : Gyro2; }
  static Group magGroup(Ahrs ahrs) { return ahrs == Ahrs1 ? Mag1 : Mag2; }
  static Group pressureAltGroup(Ahrs ahrs) { return ahrs == Ahrs1 ? PressureAlt1 : PressureAlt2; }

  // Pressure altitude in metres from an absolute pressure in hPa, by the
  // hypsometric equation PX4 itself uses (VehicleAirData::baro_alt_meter):
  // a standard atmosphere referenced to 1013.25 hPa at 15 degC, with the
  // -6.5 degC/km lapse rate. Barometers report pressure; what a pilot
  // reads is the height that pressure corresponds to.
  static double pressureAltitudeMeters(double pressureHpa);

  // What makes a GPS module good enough to fly behind.
  static constexpr int kGpsMinFixType = 3;      // 3D fix
  static constexpr double kGpsMaxEph = 1.0;     // HDOP
  static constexpr int kGpsMinSatellites = 15;

  // One GPS receiver's last report, for the panel that shows why a module
  // is red. eph/epv are HDOP/VDOP, already divided by the 100 the wire
  // carries them multiplied by; satellites is UINT8_MAX when unknown.
  struct GpsInfo
  {
    bool received = false;
    quint8 fixType = 0;
    quint8 satellites = 0;
    double eph = 0.0;
    bool hasEph = false;
    // Degrees from north, from GPS_RAW_INT/GPS2_RAW's yaw (centidegrees
    // on the wire - the "x0.01" the readout shows). Only GPS_RAW_INT's is
    // used for the heading indicator.
    double yawDeg = 0.0;
    bool hasYaw = false;
    // Whether this report passed the three checks above.
    bool good = false;
  };

  explicit MavlinkReceiver(QObject* parent = nullptr);

  // Milliseconds since the given group's values last changed.
  // Returns -1 if no data has ever been received for that group.
  qint64 msSinceLastChange(Group group) const;

  // Latest display value for the group: the vector norm (sqrt(x^2+y^2+z^2))
  // for Accel/Gyro/Mag, or the raw scalar itself for PressureAlt/
  // DistanceSensor/BatteryComm/BatteryLockLeft/BatteryLockRight (both
  // battery lock groups show the same raw fault_bitmask, and BatteryComm
  // shows the raw BATTERY_STATUS.id). Only meaningful if hasDisplayValue()
  // is true - this is independent of freshness, so it keeps showing the
  // last value received even while a group is stale/faulted.
  double displayValue(Group group) const;
  bool hasDisplayValue(Group group) const;

  // Standard deviation of the group's display value over the last
  // kStdWindowMs. Only computed for Accel/Gyro/Mag/PressureAlt - returns 0 /
  // false for DistanceSensor/BatteryComm/BatteryLockLeft/BatteryLockRight,
  // which aren't continuous signals.
  double stdValue(Group group) const;
  bool hasStdValue(Group group) const;

  // Sends a PARAM_REQUEST_READ for the given parameter to the last-seen
  // heartbeat sender. No-op if no heartbeat has been observed yet.
  void requestParam(const QString& paramId);

  // Sends a PARAM_SET for the given parameter. value is the parameter's
  // real numeric value (not a raw wire float) - it is bit-packed into the
  // wire float according to paramType, matching how PX4/ArduPilot encode
  // non-float parameters (mavlink_param_union_t), not a numeric cast.
  void setParam(const QString& paramId, double value, quint8 paramType);

  // True once a HEARTBEAT has been seen, i.e. once param/motor-test commands
  // have somewhere to go.
  bool hasVehicle() const { return _hasTarget; }

  // Sends MAV_CMD_DO_MOTOR_TEST for a single motor at the given throttle
  // (0-100%), using MOTOR_TEST_THROTTLE_PERCENT on the wire - matching
  // mavftp_gui.py's quick_test_motor/send_motor_test_command (the
  // known-working reference for this vehicle), since MOTOR_TEST_THROTTLE_PWM
  // plus a non-default motor-test-order param gets rejected on some
  // firmwares. motorNumber is 1-based. The command needs to be resent
  // periodically since the vehicle only holds the test throttle for
  // timeoutSecs.
  void testMotor(int motorNumber, double percent, int timeoutSecs = 3);

  // Sends an explicit stop for a single motor: 0% throttle, 0s
  // timeout/duration (meaning "stop immediately"), matching
  // mavftp_gui.py's stop_all_motors exactly - a plain testMotor(motor, 0)
  // still asks the vehicle to hold 0% for timeoutSecs rather than stop now.
  void stopMotor(int motorNumber);

  // Latest RPM reported for the given 1-based motor/ESC, from ESC_STATUS's
  // rpm[4] (ESCs are indexed in motor order; a message's "index" field is
  // the motor number of its first entry). Only meaningful if
  // hasEscRpm(motorNumber) is true.
  int escRpm(int motorNumber) const;
  bool hasEscRpm(int motorNumber) const;
  static constexpr int kMaxEscCount = 4;

  // Latest attitude from ATTITUDE, in radians. Only meaningful if
  // hasAttitude() is true.
  double roll() const { return _roll; }
  double pitch() const { return _pitch; }
  double yaw() const { return _yaw; }
  bool hasAttitude() const { return _hasAttitude; }

  // Latest position from GLOBAL_POSITION_INT - the estimator's fused
  // position, in degrees and metres. hasGlobalPosition() stays false while
  // the estimate is still 0/0, which is what a vehicle without a fix
  // reports.
  double latitude() const { return _latitude; }
  double longitude() const { return _longitude; }
  double altitudeAmsl() const { return _altitudeAmsl; }
  double altitudeRelative() const { return _altitudeRelative; }
  double headingDeg() const { return _headingDeg; }
  bool hasGlobalPosition() const { return _hasGlobalPosition; }

  // The vehicle's home position (HOME_POSITION), which is the datum every
  // "relative" altitude is relative to. Without it an AMSL altitude and a
  // relative one cannot be told apart, let alone converted.
  double homeLatitude() const { return _homeLatitude; }
  double homeLongitude() const { return _homeLongitude; }
  double homeAltitudeAmsl() const { return _homeAltitudeAmsl; }
  bool hasHomePosition() const { return _hasHomePosition; }

  // Latest VFR_HUD figures: ground speed (m/s), climb rate (m/s) and the
  // autopilot's own throttle percentage.
  // The last GPS_RAW_INT (GpsRight) or GPS2_RAW (GpsLeft) report. Any
  // other group answers with an empty one.
  const GpsInfo& gpsInfo(Group group) const;

  // The heading from GPS_RAW_INT's yaw, in degrees, and whether there is
  // one to show. Unlike GpsInfo::yawDeg - which is whatever the newest
  // message happened to carry - this is the last real heading, held
  // through a gap of zeros shorter than kGpsHeadingZeroGraceMs.
  double gpsHeadingDeg() const { return _gpsHeadingDeg; }
  bool hasGpsHeading() const { return _hasGpsHeading; }

  // CURRENT_EVENT_SEQUENCE's flag bits, as this firmware uses them: RTCM
  // MSM7 valid on either receiver, and the PPS line. Both are false until
  // such a message arrives.
  bool gpsRtcmWorking() const { return _gpsRtcmWorking; }
  bool ppsWorking() const { return _ppsWorking; }
  quint8 eventSequenceFlags() const { return _eventSequenceFlags; }
  bool hasEventSequence() const { return _hasEventSequence; }

  double groundSpeed() const { return _groundSpeed; }
  double climbRate() const { return _climbRate; }
  double throttlePercent() const { return _throttlePercent; }
  bool hasVfrHud() const { return _hasVfrHud; }

  // What the vehicle's HEARTBEAT last said about itself: whether it is
  // armed, and the mode it is in (custom_mode is firmware-specific - see
  // mavlinkFlightModeName() in flight_modes.h to name it).
  bool armed() const { return _armed; }
  quint8 baseMode() const { return _baseMode; }
  quint32 customMode() const { return _customMode; }
  quint8 autopilotType() const { return _autopilotType; }
  quint8 vehicleType() const { return _vehicleType; }
  quint8 systemStatus() const { return _systemStatus; }
  bool hasVehicleState() const { return _hasVehicleState; }

  // Asks the vehicle for a flight mode. `customMode` is firmware-specific:
  // PX4 packs main mode into bits 16-23 and sub mode into 24-31, which is
  // the same value its heartbeat reports.
  //
  // How it goes on the wire depends on the autopilot, as it does in QGC:
  // ArduPilot gets MAV_CMD_DO_SET_MODE (which it acknowledges), PX4 gets
  // the SET_MODE message (it does not accept the command from a GCS).
  void setFlightMode(quint32 customMode);

  // MAV_CMD_COMPONENT_ARM_DISARM. `force` sends the spec's 21196 magic
  // number, which skips the vehicle's arming checks - only for a caller
  // that has asked for exactly that.
  void armDisarm(bool arm, bool force = false);

  // Sends an already-packed message to the link. Callers that speak a
  // protocol of their own (MissionManager) build their own messages; this
  // is the one way out onto the wire, so they do not each need a copy of
  // the pack-and-emit dance.
  void sendMavlinkMessage(mavlink_message_t& message);

  // Who this station is on the wire, and who it is talking to. Only
  // meaningful for the target once hasVehicle() is true.
  static constexpr quint8 ownSystemId() { return kOwnSystemId; }
  static constexpr quint8 ownComponentId() { return kOwnComponentId; }
  quint8 targetSystem() const { return _targetSystem; }
  quint8 targetComponent() const { return _targetComponent; }

  // MANUAL_CONTROL from a joystick, as QGC's
  // Vehicle::sendJoystickDataThreadSafe sends it: roll/pitch/yaw -1..1,
  // thrust 0..1 (or -1..1 for negative thrust), scaled to the wire's
  // -1000..1000. `extensions` are the optional fields in wire order - s
  // (pitch extension), t (roll extension), aux1-6 - and NaN leaves one out.
  void sendJoystickData(float roll, float pitch, float yaw, float thrust, quint16 buttons, quint16 buttons2,
                        const std::array<float, 8>& extensions);

  // RC_CHANNELS_OVERRIDE for a joystick's additional axes on channels
  // 5-10, as QGC's Vehicle::sendJoystickAuxRcOverrideThreadSafe sends it.
  // Channels 1-4 are left alone. Once there is nothing left to override
  // (or `useRcOverride` is off) one release is sent, handing the channels
  // back to the vehicle's own RC, and nothing more until it is used again.
  void sendJoystickAuxRcOverride(const std::array<quint16, 6>& pwm, const std::array<bool, 6>& enabled,
                                 bool useRcOverride);

  // Custom firmware version ("major.minor.patch") from AUTOPILOT_VERSION's
  // flight_custom_version[2]/[1]/[0] - matching
  // InitialConnectStateMachine's PX4 handling and AirframeComponentSummary
  // .qml's "Custom Fw. Ver." row in FlyDynamics3/QGC. Requested
  // automatically each time a vehicle is discovered (first HEARTBEAT); only
  // meaningful once hasFirmwareVersion() is true.
  QString firmwareVersion() const { return _firmwareVersion; }
  bool hasFirmwareVersion() const { return _hasFirmwareVersion; }

  // The board's identity string, read out of AUTOPILOT_VERSION's
  // os_custom_version[8] followed by uid2[18] - 26 bytes that our
  // firmware writes as ASCII text rather than as the git hash and binary
  // chip UID the MAVLink spec describes. Empty until an AUTOPILOT_VERSION
  // has been received.
  QString uuidVersion() const { return _uuidVersion; }

  // Sends a shell command (NSH console) via SERIAL_CONTROL, matching
  // MAVLinkConsoleController::_sendSerialData in FlyDynamics3/QGC: device
  // SERIAL_CONTROL_DEV_SHELL, flags EXCLUSIVE|RESPOND|MULTI, chunked into
  // MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN-sized pieces with each chunk
  // zero-padded to the full field length (the parser expects exactly that
  // many bytes). command should already include a trailing newline if one
  // is wanted. No-op if no vehicle has been discovered yet.
  void sendConsoleCommand(const QString& command);

  // Sends PARAM_REQUEST_LIST, asking the vehicle to stream back every
  // parameter it has (each as a separate PARAM_VALUE, see
  // paramListEntryReceived) - matching mavftp_gui.py's _load_parameters
  // (param_request_list_send). No-op if no vehicle has been discovered yet.
  void requestAllParams();

  // Onboard log download (LOG_ENTRY/LOG_DATA), matching
  // LogDownloadController.cc in FlyDynamics3/QGC and mavftp_gui.py's Log
  // Download window (open_log_download). No-op if no vehicle has been
  // discovered yet.
  //
  // requestLogEnd() first (matching mavftp_gui.py's "ensure any previous
  // log operation is terminated" before listing) is recommended before
  // requestLogList().
  void requestLogList();
  void requestLogEnd();
  void requestLogData(quint16 logId, quint32 offset, quint32 count);
  // LOG_ERASE: deletes every log on the vehicle's storage. There is no
  // reply and no undo - see LogDownloadWindow::onEraseAllClicked(), which
  // is the only caller and does the confirming.
  void eraseAllLogs();

  // Sends a raw MAVLink FTP (FILE_TRANSFER_PROTOCOL) operation, matching
  // pymavlink's MAVFTP.__send in mavftp_gui.py/mavftp.py: opPayload is the
  // FTP_OP header+payload (already packed, see MavftpUploader), zero-padded
  // here to the wire's fixed 251-byte payload field. No-op if no vehicle has
  // been discovered yet.
  void sendFileTransferProtocol(const QByteArray& opPayload);

public slots:
  void feed(const QByteArray& data);

signals:
  // A SCALED_IMU (ahrs = Ahrs1) or SCALED_IMU2 (Ahrs2) arrived.
  void scaledImuUpdated(int ahrs);
  // A SCALED_PRESSURE (ahrs = Ahrs1) or SCALED_PRESSURE2 (Ahrs2) arrived.
  void scaledPressureUpdated(int ahrs);
  void distanceSensorUpdated();
  void batteryStatusUpdated();
  // A GPS_RAW_INT or GPS2_RAW arrived; the panel re-reads both modules.
  void gpsRawUpdated();
  // A CURRENT_EVENT_SEQUENCE arrived (RTCM/PPS flags).
  void eventSequenceUpdated();
  void escStatusUpdated();
  void attitudeUpdated();
  void globalPositionUpdated();
  void vfrHudUpdated();
  void homePositionUpdated();
  // Armed state or flight mode changed (and once on discovery).
  void vehicleStateChanged();
  // The vehicle's answer to a command it was sent: `command` is a MAV_CMD
  // and `result` a MAV_RESULT. Without this a refused arm or mode change
  // looks exactly like one that was never sent.
  void commandAckReceived(quint16 command, quint8 result);
  void firmwareVersionReceived(const QString& version);
  void uuidVersionReceived(const QString& uuid);

  // Emitted for each fully-reassembled STATUSTEXT (chunks joined per
  // Vehicle::_handleStatusText/_chunkedStatusTextCompleted in
  // FlyDynamics3/QGC).
  void statusTextReceived(const QString& text, quint8 severity);

  // Raw shell output from SERIAL_CONTROL (device SERIAL_CONTROL_DEV_SHELL),
  // matching Vehicle::mavlinkSerialControl/MAVLinkConsoleController::
  // _receiveData in FlyDynamics3/QGC. May contain ANSI escape codes and
  // arbitrary chunk boundaries (not line-buffered).
  void consoleDataReceived(const QByteArray& data);

  // Emitted for every successfully parsed MAVLink message, regardless of
  // type - feeds MavlinkInspector's generic message/field browser and rate
  // tracking (see MAVLinkMessage::update/updateFreq in FlyDynamics3/QGC).
  void messageReceived(const mavlink_message_t& message);

  // Emitted the first time a heartbeat is seen from the vehicle, i.e. once
  // param requests/sets become possible.
  void vehicleDiscovered();

  // Emitted whenever a PARAM_VALUE is received for any parameter. value is
  // already decoded to the parameter's real numeric value according to
  // paramType (see setParam()), not the raw wire float.
  void paramValueReceived(const QString& paramId, double value, quint8 paramType);

  // Emitted for every PARAM_VALUE, same decoded value/type as
  // paramValueReceived plus the index/count fields needed to track
  // "received N of M parameters" progress for a full-list fetch (see
  // requestAllParams()). Fires regardless of whether the PARAM_VALUE was
  // solicited via requestAllParams(), requestParam(), or unsolicited.
  void paramListEntryReceived(const QString& paramId, double value, quint8 paramType, quint16 index, quint16 count);

  // One LOG_ENTRY: a log the vehicle has onboard. timeUtc is 0 if the
  // vehicle doesn't know wall-clock time for it.
  void logEntryReceived(quint16 logId, quint32 size, quint32 timeUtc, quint16 numLogs, quint16 lastLogNum);

  // One LOG_DATA chunk: up to 90 bytes of log file content at byte offset
  // "offset" within log logId. count == 0 conventionally marks "no more
  // data at/after this offset" for some firmwares, per
  // LogDownloadController.cc in FlyDynamics3/QGC.
  void logDataReceived(quint16 logId, quint32 offset, const QByteArray& data);

  // Raw FTP_OP payload from a FILE_TRANSFER_PROTOCOL message (the full wire
  // payload[251], untrimmed - MavftpUploader reads the header's size field
  // itself to know how much of it is meaningful, matching __op_parse in
  // mavftp.py).
  void fileTransferProtocolReceived(const QByteArray& payload);

  // Raw bytes that should be sent back out over the active link.
  void bytesToSend(const QByteArray& data);

private:
  // SCALED_IMU/SCALED_IMU2 and SCALED_PRESSURE/SCALED_PRESSURE2: the same
  // payload twice over, once per AHRS.
  void handleScaledImu(const mavlink_message_t& msg, Ahrs ahrs);
  void handleScaledPressure(const mavlink_message_t& msg, Ahrs ahrs);
  void handleDistanceSensor(const mavlink_message_t& msg);
  void handleBatteryStatus(const mavlink_message_t& msg);
  // Both raw-GPS messages land here: they carry the same fields, and only
  // which module they describe differs.
  void handleGpsRaw(const mavlink_message_t& msg, Group group);
  void handleCurrentEventSequence(const mavlink_message_t& msg);
  void handleEscStatus(const mavlink_message_t& msg);
  void handleAttitude(const mavlink_message_t& msg);
  void handleAutopilotVersion(const mavlink_message_t& msg);
  void requestAutopilotVersion();
  void handleStatusText(const mavlink_message_t& msg);
  void handleSerialControl(const mavlink_message_t& msg);
  void completeChunkedStatusText(quint8 compId);
  void handleHeartbeat(const mavlink_message_t& msg);
  void handleGlobalPosition(const mavlink_message_t& msg);
  void handleVfrHud(const mavlink_message_t& msg);
  void handleCommandAck(const mavlink_message_t& msg);
  void handleHomePosition(const mavlink_message_t& msg);
  void handleParamValue(const mavlink_message_t& msg);
  void handleLogEntry(const mavlink_message_t& msg);
  void handleLogData(const mavlink_message_t& msg);
  void handleFileTransferProtocol(const mavlink_message_t& msg);
  void markIfChanged(Group group, bool changed);
  void pushHistorySample(Group group, double value);
  void sendHeartbeat();

  static constexpr quint8 kOwnSystemId = 255;
  static constexpr quint8 kOwnComponentId = 190;
  static constexpr qint64 kStdWindowMs = 1000;
  static constexpr int kHeartbeatIntervalMs = 1000;

  QTimer _heartbeatTimer;

  mavlink_message_t _message{};
  mavlink_status_t _status{};

  // Previous SCALED_IMU per AHRS, for the "did anything actually change"
  // test that decides whether a sensor is alive or stuck.
  std::array<bool, AhrsCount> _hasPreviousImu{};
  std::array<mavlink_scaled_imu_t, AhrsCount> _previousImu{};
  std::array<bool, AhrsCount> _hasPreviousPressure{};
  std::array<float, AhrsCount> _previousPressureHpa{};

  std::array<QElapsedTimer, GroupCount> _lastChangeTimer;
  std::array<bool, GroupCount> _everUpdated{};
  std::array<double, GroupCount> _displayValue{};
  std::array<bool, GroupCount> _hasDisplayValue{};

  QElapsedTimer _clock;
  std::array<std::deque<std::pair<qint64, double>>, GroupCount> _history;
  std::array<double, GroupCount> _stdValue{};

  GpsInfo _gpsLeft;
  GpsInfo _gpsRight;
  // The heading, with the grace period above applied - see handleGpsRaw().
  double _gpsHeadingDeg = 0.0;
  bool _hasGpsHeading = false;
  QElapsedTimer _lastValidYawTimer;
  bool _everValidYaw = false;
  bool _gpsRtcmWorking = false;
  bool _ppsWorking = false;
  quint8 _eventSequenceFlags = 0;
  bool _hasEventSequence = false;
  std::array<bool, GroupCount> _hasStdValue{};

  std::array<int, kMaxEscCount> _escRpm{};
  std::array<bool, kMaxEscCount> _hasEscRpm{};

  double _roll = 0.0;
  double _pitch = 0.0;
  double _yaw = 0.0;
  bool _hasAttitude = false;

  double _latitude = 0.0;
  double _longitude = 0.0;
  double _altitudeAmsl = 0.0;
  double _altitudeRelative = 0.0;
  double _headingDeg = 0.0;
  bool _hasGlobalPosition = false;

  double _groundSpeed = 0.0;
  double _climbRate = 0.0;
  double _throttlePercent = 0.0;
  bool _hasVfrHud = false;

  double _homeLatitude = 0.0;
  double _homeLongitude = 0.0;
  double _homeAltitudeAmsl = 0.0;
  bool _hasHomePosition = false;

  bool _armed = false;
  // Whether sendJoystickAuxRcOverride() has channels overridden that still
  // need releasing.
  bool _joystickAuxRcOverrideActive = false;
  quint8 _baseMode = 0;
  quint32 _customMode = 0;
  quint8 _autopilotType = 0;
  quint8 _vehicleType = 0;
  quint8 _systemStatus = 0;
  bool _hasVehicleState = false;

  QString _firmwareVersion;
  bool _hasFirmwareVersion = false;
  QString _uuidVersion;

  struct ChunkedStatusTextInfo
  {
    quint16 chunkId = 0;
    quint8 severity = 0;
    QStringList chunks;
  };
  QMap<quint8, ChunkedStatusTextInfo> _chunkedStatusTextInfo;

  bool _hasTarget = false;
  quint8 _targetSystem = 0;
  quint8 _targetComponent = 0;
};
