#include "mavlink_receiver.h"

#include <cmath>
#include <cstring>

namespace
{
// PX4/ArduPilot pack non-float parameters into the wire's float slot as a
// raw bit pattern (mavlink_param_union_t), not as a numeric float cast -
// e.g. an INT32 value of 2 is NOT sent as 2.0f, its bytes are reinterpreted
// as a float. Encode/decode accordingly, mirroring
// ParameterManager::_sendParamSetToVehicle in FlyDynamics3/QGC.

float encodeParamValue(double value, quint8 paramType)
{
  mavlink_param_union_t u{};
  switch (paramType)
  {
    case MAV_PARAM_TYPE_UINT8:
      u.param_uint8 = static_cast<uint8_t>(value);
      break;
    case MAV_PARAM_TYPE_INT8:
      u.param_int8 = static_cast<int8_t>(value);
      break;
    case MAV_PARAM_TYPE_UINT16:
      u.param_uint16 = static_cast<uint16_t>(value);
      break;
    case MAV_PARAM_TYPE_INT16:
      u.param_int16 = static_cast<int16_t>(value);
      break;
    case MAV_PARAM_TYPE_UINT32:
      u.param_uint32 = static_cast<uint32_t>(value);
      break;
    case MAV_PARAM_TYPE_INT32:
      u.param_int32 = static_cast<int32_t>(value);
      break;
    case MAV_PARAM_TYPE_REAL32:
    default:
      u.param_float = static_cast<float>(value);
      break;
  }
  return u.param_float;
}

double decodeParamValue(float wireValue, quint8 paramType)
{
  mavlink_param_union_t u{};
  u.param_float = wireValue;
  switch (paramType)
  {
    case MAV_PARAM_TYPE_UINT8:
      return u.param_uint8;
    case MAV_PARAM_TYPE_INT8:
      return u.param_int8;
    case MAV_PARAM_TYPE_UINT16:
      return u.param_uint16;
    case MAV_PARAM_TYPE_INT16:
      return u.param_int16;
    case MAV_PARAM_TYPE_UINT32:
      return u.param_uint32;
    case MAV_PARAM_TYPE_INT32:
      return u.param_int32;
    case MAV_PARAM_TYPE_REAL32:
    default:
      return u.param_float;
  }
}
}  // namespace

MavlinkReceiver::MavlinkReceiver(QObject* parent) : QObject(parent)
{
  _everUpdated.fill(false);
  _clock.start();

  // Many autopilots (PX4 included) throttle or withhold some streams -
  // STATUSTEXT among them - until they've seen a heartbeat from a GCS,
  // exactly like QGroundControl does. Send one immediately and then every
  // kHeartbeatIntervalMs for as long as this receiver exists.
  connect(&_heartbeatTimer, &QTimer::timeout, this, &MavlinkReceiver::sendHeartbeat);
  _heartbeatTimer.start(kHeartbeatIntervalMs);
  // Deferred rather than called directly: emitting bytesToSend from inside
  // the constructor would fire before the caller (MainWindow) has had a
  // chance to connect it to the link, silently dropping the first send.
  QTimer::singleShot(0, this, &MavlinkReceiver::sendHeartbeat);
}

void MavlinkReceiver::sendHeartbeat()
{
  mavlink_message_t msg;
  mavlink_msg_heartbeat_pack(kOwnSystemId, kOwnComponentId, &msg,
                              MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID,
                              0,  // base_mode
                              0,  // custom_mode
                              MAV_STATE_ACTIVE);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

qint64 MavlinkReceiver::msSinceLastChange(Group group) const
{
  if (!_everUpdated[group])
  {
    return -1;
  }
  return _lastChangeTimer[group].elapsed();
}

double MavlinkReceiver::displayValue(Group group) const
{
  return _displayValue[group];
}

bool MavlinkReceiver::hasDisplayValue(Group group) const
{
  return _hasDisplayValue[group];
}

double MavlinkReceiver::stdValue(Group group) const
{
  return _stdValue[group];
}

bool MavlinkReceiver::hasStdValue(Group group) const
{
  return _hasStdValue[group];
}

int MavlinkReceiver::escRpm(int motorNumber) const
{
  const int index = motorNumber - 1;
  if (index < 0 || index >= kMaxEscCount)
  {
    return 0;
  }
  return _escRpm[index];
}

bool MavlinkReceiver::hasEscRpm(int motorNumber) const
{
  const int index = motorNumber - 1;
  if (index < 0 || index >= kMaxEscCount)
  {
    return false;
  }
  return _hasEscRpm[index];
}

void MavlinkReceiver::pushHistorySample(Group group, double value)
{
  const qint64 now = _clock.elapsed();
  auto& history = _history[group];

  history.emplace_back(now, value);
  while (!history.empty() && now - history.front().first > kStdWindowMs)
  {
    history.pop_front();
  }

  double mean = 0.0;
  for (const auto& sample : history)
  {
    mean += sample.second;
  }
  mean /= static_cast<double>(history.size());

  double variance = 0.0;
  for (const auto& sample : history)
  {
    const double diff = sample.second - mean;
    variance += diff * diff;
  }
  variance /= static_cast<double>(history.size());

  _stdValue[group] = std::sqrt(variance);
  _hasStdValue[group] = true;
}

void MavlinkReceiver::feed(const QByteArray& data)
{
  for (unsigned char byte : data)
  {
    if (mavlink_parse_char(MAVLINK_COMM_0, byte, &_message, &_status))
    {
      emit messageReceived(_message);

      if (_message.msgid == MAVLINK_MSG_ID_HIGHRES_IMU)
      {
        handleHighresImu(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_DISTANCE_SENSOR)
      {
        handleDistanceSensor(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_BATTERY_STATUS)
      {
        handleBatteryStatus(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_ESC_STATUS)
      {
        handleEscStatus(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_ATTITUDE)
      {
        handleAttitude(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
      {
        handleGlobalPosition(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_HOME_POSITION)
      {
        handleHomePosition(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_COMMAND_ACK)
      {
        handleCommandAck(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_VFR_HUD)
      {
        handleVfrHud(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_AUTOPILOT_VERSION)
      {
        handleAutopilotVersion(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_HEARTBEAT)
      {
        handleHeartbeat(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_PARAM_VALUE)
      {
        handleParamValue(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_LOG_ENTRY)
      {
        handleLogEntry(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_LOG_DATA)
      {
        handleLogData(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_STATUSTEXT)
      {
        handleStatusText(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_SERIAL_CONTROL)
      {
        handleSerialControl(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_FILE_TRANSFER_PROTOCOL)
      {
        handleFileTransferProtocol(_message);
      }
    }
  }
}

void MavlinkReceiver::markIfChanged(Group group, bool changed)
{
  if (changed || !_everUpdated[group])
  {
    _lastChangeTimer[group].start();
    _everUpdated[group] = true;
  }
}

void MavlinkReceiver::handleHighresImu(const mavlink_message_t& msg)
{
  mavlink_highres_imu_t imu{};
  mavlink_msg_highres_imu_decode(&msg, &imu);

  const bool accelChanged = !_hasPrevious || imu.xacc != _previous.xacc || imu.yacc != _previous.yacc ||
                             imu.zacc != _previous.zacc;
  const bool gyroChanged = !_hasPrevious || imu.xgyro != _previous.xgyro || imu.ygyro != _previous.ygyro ||
                            imu.zgyro != _previous.zgyro;
  const bool magChanged = !_hasPrevious || imu.xmag != _previous.xmag || imu.ymag != _previous.ymag ||
                           imu.zmag != _previous.zmag;
  const bool pressureAltChanged = !_hasPrevious || imu.pressure_alt != _previous.pressure_alt;

  markIfChanged(Accel, accelChanged);
  markIfChanged(Gyro, gyroChanged);
  markIfChanged(Mag, magChanged);
  markIfChanged(PressureAlt, pressureAltChanged);

  _displayValue[Accel] = std::sqrt(static_cast<double>(imu.xacc) * imu.xacc + static_cast<double>(imu.yacc) * imu.yacc +
                                    static_cast<double>(imu.zacc) * imu.zacc);
  _displayValue[Gyro] = std::sqrt(static_cast<double>(imu.xgyro) * imu.xgyro +
                                   static_cast<double>(imu.ygyro) * imu.ygyro +
                                   static_cast<double>(imu.zgyro) * imu.zgyro);
  _displayValue[Mag] = std::sqrt(static_cast<double>(imu.xmag) * imu.xmag + static_cast<double>(imu.ymag) * imu.ymag +
                                  static_cast<double>(imu.zmag) * imu.zmag);
  _displayValue[PressureAlt] = imu.pressure_alt;
  _hasDisplayValue[Accel] = true;
  _hasDisplayValue[Gyro] = true;
  _hasDisplayValue[Mag] = true;
  _hasDisplayValue[PressureAlt] = true;

  pushHistorySample(Accel, _displayValue[Accel]);
  pushHistorySample(Gyro, _displayValue[Gyro]);
  pushHistorySample(Mag, _displayValue[Mag]);
  pushHistorySample(PressureAlt, _displayValue[PressureAlt]);

  _previous = imu;
  _hasPrevious = true;

  emit highresImuUpdated();
}

void MavlinkReceiver::handleDistanceSensor(const mavlink_message_t& msg)
{
  mavlink_distance_sensor_t distance{};
  mavlink_msg_distance_sensor_decode(&msg, &distance);

  _displayValue[DistanceSensor] = distance.current_distance;
  _hasDisplayValue[DistanceSensor] = true;

  // current_distance rarely changes value-to-value while looking at the same
  // object, so freshness is judged by "did we just receive a valid reading"
  // rather than "did the value change". 65535 (UINT16_MAX) is the MAVLink
  // sentinel for an out-of-range/invalid measurement.
  const bool valid = distance.current_distance != UINT16_MAX;
  if (valid)
  {
    _lastChangeTimer[DistanceSensor].start();
    _everUpdated[DistanceSensor] = true;
  }
  else
  {
    // Invalid reading: treat as immediately stale rather than waiting for
    // the 1s timeout, so it turns red right away.
    _everUpdated[DistanceSensor] = false;
  }

  emit distanceSensorUpdated();
}

void MavlinkReceiver::handleBatteryStatus(const mavlink_message_t& msg)
{
  mavlink_battery_status_t battery{};
  mavlink_msg_battery_status_decode(&msg, &battery);

  _displayValue[BatteryComm] = battery.id;
  _hasDisplayValue[BatteryComm] = true;

  // id == 123 is this vehicle's sentinel for "the smart battery is
  // actually talking to the autopilot"; any other id means it isn't.
  if (battery.id == 123)
  {
    _lastChangeTimer[BatteryComm].start();
    _everUpdated[BatteryComm] = true;
  }
  else
  {
    _everUpdated[BatteryComm] = false;
  }

  _displayValue[BatteryLockLeft] = battery.fault_bitmask;
  _displayValue[BatteryLockRight] = battery.fault_bitmask;
  _hasDisplayValue[BatteryLockLeft] = true;
  _hasDisplayValue[BatteryLockRight] = true;

  // fault_bitmask == 1 (only the lowest fault bit set) means both locks are
  // ok. fault_bitmask == 5 means one or both locks actually faulted, and
  // battery_function says which: 0 = both bad, 1 = left bad, 2 = right bad.
  // Any other fault_bitmask is an unrecognized fault state and is treated
  // as both bad, same as the previous single-indicator behavior.
  bool leftOk = false;
  bool rightOk = false;
  if (battery.fault_bitmask == 1)
  {
    leftOk = true;
    rightOk = true;
  }
  else if (battery.fault_bitmask == 5)
  {
    switch (battery.battery_function)
    {
      case 1:
        rightOk = true;
        break;
      case 2:
        leftOk = true;
        break;
      default:
        break;  // 0 (or anything unrecognized): both bad
    }
  }

  if (leftOk)
  {
    _lastChangeTimer[BatteryLockLeft].start();
    _everUpdated[BatteryLockLeft] = true;
  }
  else
  {
    _everUpdated[BatteryLockLeft] = false;
  }

  if (rightOk)
  {
    _lastChangeTimer[BatteryLockRight].start();
    _everUpdated[BatteryLockRight] = true;
  }
  else
  {
    _everUpdated[BatteryLockRight] = false;
  }

  emit batteryStatusUpdated();
}

void MavlinkReceiver::handleEscStatus(const mavlink_message_t& msg)
{
  mavlink_esc_status_t esc{};
  mavlink_msg_esc_status_decode(&msg, &esc);

  // ESCs are indexed in motor order; "index" is the motor number (0-based)
  // of rpm[0] in this particular message, since a vehicle with more than 4
  // ESCs reports them across multiple ESC_STATUS messages.
  for (int i = 0; i < 4; ++i)
  {
    const int motorIndex = esc.index + i;
    if (motorIndex >= 0 && motorIndex < kMaxEscCount)
    {
      _escRpm[motorIndex] = esc.rpm[i];
      _hasEscRpm[motorIndex] = true;
    }
  }

  emit escStatusUpdated();
}

void MavlinkReceiver::handleAttitude(const mavlink_message_t& msg)
{
  mavlink_attitude_t attitude{};
  mavlink_msg_attitude_decode(&msg, &attitude);

  _roll = attitude.roll;
  _pitch = attitude.pitch;
  _yaw = attitude.yaw;
  _hasAttitude = true;

  emit attitudeUpdated();
}

void MavlinkReceiver::handleGlobalPosition(const mavlink_message_t& msg)
{
  mavlink_global_position_int_t position{};
  mavlink_msg_global_position_int_decode(&msg, &position);

  _latitude = position.lat * 1e-7;
  _longitude = position.lon * 1e-7;
  _altitudeAmsl = position.alt * 1e-3;
  _altitudeRelative = position.relative_alt * 1e-3;
  // hdg is centidegrees, or UINT16_MAX when the vehicle has no heading.
  if (position.hdg != UINT16_MAX)
  {
    _headingDeg = position.hdg * 1e-2;
  }
  // A position of exactly 0/0 is what an estimator without a fix reports,
  // not a place off the coast of Africa.
  _hasGlobalPosition = std::abs(_latitude) > 1e-9 || std::abs(_longitude) > 1e-9;

  emit globalPositionUpdated();
}

void MavlinkReceiver::handleHomePosition(const mavlink_message_t& msg)
{
  mavlink_home_position_t home{};
  mavlink_msg_home_position_decode(&msg, &home);

  _homeLatitude = home.latitude * 1e-7;
  _homeLongitude = home.longitude * 1e-7;
  _homeAltitudeAmsl = home.altitude * 1e-3;
  _hasHomePosition = true;

  emit homePositionUpdated();
}

void MavlinkReceiver::handleCommandAck(const mavlink_message_t& msg)
{
  mavlink_command_ack_t ack{};
  mavlink_msg_command_ack_decode(&msg, &ack);
  emit commandAckReceived(ack.command, ack.result);
}

void MavlinkReceiver::handleVfrHud(const mavlink_message_t& msg)
{
  mavlink_vfr_hud_t hud{};
  mavlink_msg_vfr_hud_decode(&msg, &hud);

  _groundSpeed = hud.groundspeed;
  _climbRate = hud.climb;
  _throttlePercent = hud.throttle;
  _hasVfrHud = true;

  emit vfrHudUpdated();
}

void MavlinkReceiver::handleHeartbeat(const mavlink_message_t& msg)
{
  // Track the vehicle that is talking to us so param requests/sets have a
  // destination. Ignore heartbeats from other ground control stations.
  if (msg.compid == MAV_COMP_ID_AUTOPILOT1 || !_hasTarget)
  {
    const bool isFirstDiscovery = !_hasTarget;
    _targetSystem = msg.sysid;
    _targetComponent = msg.compid;
    _hasTarget = true;

    mavlink_heartbeat_t heartbeat{};
    mavlink_msg_heartbeat_decode(&msg, &heartbeat);
    const bool wasArmed = _armed;
    const quint32 previousMode = _customMode;
    _armed = (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
    _baseMode = heartbeat.base_mode;
    _customMode = heartbeat.custom_mode;
    _autopilotType = heartbeat.autopilot;
    _vehicleType = heartbeat.type;
    _systemStatus = heartbeat.system_status;
    _hasVehicleState = true;

    if (isFirstDiscovery)
    {
      emit vehicleDiscovered();
      requestAutopilotVersion();
    }
    if (isFirstDiscovery || wasArmed != _armed || previousMode != _customMode)
    {
      emit vehicleStateChanged();
    }
  }
}

void MavlinkReceiver::requestAutopilotVersion()
{
  mavlink_message_t msg;
  mavlink_msg_command_long_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent,
                                 MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES,
                                 0,     // confirmation
                                 1.0f,  // param1: request autopilot version
                                 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

namespace
{
// One AUTOPILOT_VERSION byte array as text.
//
// The spec has these carrying a git hash and a binary chip UID, but our
// firmware writes printable ASCII across them, so that is what is shown.
// A field that turns out not to be text is rendered as hex instead of as
// mojibake - a stock PX4 board really does put binary here, and a row of
// replacement characters would look like a decoding bug rather than like
// the board simply not using the field this way.
//
// The array is NUL-padded rather than NUL-terminated, so trailing NULs
// end the text but the field is still read in full first.
QString versionFieldText(const uint8_t* bytes, size_t size)
{
  size_t used = size;
  while (used > 0 && bytes[used - 1] == 0)
  {
    --used;
  }
  if (used == 0)
  {
    return QString();
  }

  QString text;
  text.reserve(static_cast<int>(used));
  for (size_t i = 0; i < used; ++i)
  {
    const uint8_t byte = bytes[i];
    if (byte < 0x20 || byte > 0x7e)
    {
      // Not text after all - hex for the whole field, so what is shown is
      // unambiguous rather than half-decoded.
      return QString::fromLatin1(
          QByteArray(reinterpret_cast<const char*>(bytes), static_cast<int>(size)).toHex().toUpper());
    }
    text.append(QLatin1Char(static_cast<char>(byte)));
  }
  return text;
}
}  // namespace

void MavlinkReceiver::handleAutopilotVersion(const mavlink_message_t& msg)
{
  mavlink_autopilot_version_t version{};
  mavlink_msg_autopilot_version_decode(&msg, &version);

  // PX4 packs the custom (git-hash-derived) major/minor/patch version into
  // the lower 3 bytes of flight_custom_version, matching
  // InitialConnectStateMachine::_autopilotVersionRequestMessageHandler and
  // AirframeComponentSummary.qml's "Custom Fw. Ver." row in FlyDynamics3/QGC
  // (ArduPilot instead stores the git hash as plain ASCII text here, but
  // this tool targets PX4).
  const int majorVersion = version.flight_custom_version[2];
  const int minorVersion = version.flight_custom_version[1];
  const int patchVersion = version.flight_custom_version[0];
  _firmwareVersion = QString("%1.%2.%3").arg(majorVersion).arg(minorVersion).arg(patchVersion);
  _hasFirmwareVersion = true;

  // The identity string spans two fields end to end: os_custom_version's
  // 8 bytes then uid2's 18. Each is decoded on its own rather than as one
  // 26-byte run, so a short, NUL-padded os_custom_version cannot swallow
  // the uid2 half that follows it.
  _uuidVersion = versionFieldText(version.os_custom_version, sizeof(version.os_custom_version)) +
                 versionFieldText(version.uid2, sizeof(version.uid2));

  emit firmwareVersionReceived(_firmwareVersion);
  emit uuidVersionReceived(_uuidVersion);
}

void MavlinkReceiver::handleStatusText(const mavlink_message_t& msg)
{
  // Mirrors Vehicle::_handleStatusText/_chunkedStatusTextCompleted in
  // FlyDynamics3/QGC: STATUSTEXT's 50-char text field can be split across
  // multiple messages sharing a non-zero "id", reassembled in "chunk_seq"
  // order; id == 0 means a complete, unchunked message.
  mavlink_statustext_t statustext{};
  mavlink_msg_statustext_decode(&msg, &statustext);

  char buffer[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN + 1] = {};
  std::strncpy(buffer, statustext.text, MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN);
  buffer[sizeof(buffer) - 1] = '\0';
  const QString chunkText = QString::fromUtf8(buffer);
  const bool includesNullTerminator = chunkText.length() < MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN;

  const quint8 compId = msg.compid;

  if (_chunkedStatusTextInfo.contains(compId) && _chunkedStatusTextInfo[compId].chunkId != statustext.id)
  {
    // An incomplete chunk sequence was abandoned (a new id showed up before
    // the old one finished) - flush what we have rather than dropping it.
    completeChunkedStatusText(compId);
  }

  if (statustext.id == 0)
  {
    ChunkedStatusTextInfo info;
    info.chunkId = 0;
    info.severity = statustext.severity;
    info.chunks.append(chunkText);
    _chunkedStatusTextInfo[compId] = info;
  }
  else if (_chunkedStatusTextInfo.contains(compId))
  {
    QStringList& chunks = _chunkedStatusTextInfo[compId].chunks;
    for (int i = chunks.size(); i < statustext.chunk_seq; ++i)
    {
      chunks.append(QString());  // fill in gaps as missing chunks
    }
    chunks.append(chunkText);
  }
  else
  {
    ChunkedStatusTextInfo info;
    info.chunkId = statustext.id;
    info.severity = statustext.severity;
    info.chunks.append(chunkText);
    _chunkedStatusTextInfo[compId] = info;
  }

  if (statustext.id == 0 || includesNullTerminator)
  {
    completeChunkedStatusText(compId);
  }
}

void MavlinkReceiver::completeChunkedStatusText(quint8 compId)
{
  if (!_chunkedStatusTextInfo.contains(compId))
  {
    return;
  }

  const ChunkedStatusTextInfo info = _chunkedStatusTextInfo.take(compId);

  QString messageText;
  for (const QString& chunk : info.chunks)
  {
    messageText += chunk.isEmpty() ? QStringLiteral(" ... ") : chunk;
  }

  emit statusTextReceived(messageText, info.severity);
}

void MavlinkReceiver::handleSerialControl(const mavlink_message_t& msg)
{
  mavlink_serial_control_t serial{};
  mavlink_msg_serial_control_decode(&msg, &serial);

  if (serial.device != SERIAL_CONTROL_DEV_SHELL)
  {
    return;
  }

  if (static_cast<size_t>(serial.count) > sizeof(serial.data))
  {
    // Matches Vehicle.cc's guard against a malformed/oversized count.
    return;
  }

  emit consoleDataReceived(QByteArray(reinterpret_cast<const char*>(serial.data), serial.count));
}

void MavlinkReceiver::handleFileTransferProtocol(const mavlink_message_t& msg)
{
  mavlink_file_transfer_protocol_t ftp{};
  mavlink_msg_file_transfer_protocol_decode(&msg, &ftp);

  // Matches mavftp.py's __mavlink_packet: discard replies not addressed to us.
  if (ftp.target_system != kOwnSystemId || ftp.target_component != kOwnComponentId)
  {
    return;
  }

  emit fileTransferProtocolReceived(QByteArray(reinterpret_cast<const char*>(ftp.payload), sizeof(ftp.payload)));
}

void MavlinkReceiver::sendFileTransferProtocol(const QByteArray& opPayload)
{
  if (!_hasTarget)
  {
    return;
  }

  QByteArray payload = opPayload;
  // The wire payload field is a fixed 251 bytes regardless of the FTP_OP's
  // actual size - matches mavftp.py's __send zero-padding to HDR_Len+MAX_Payload.
  if (payload.size() < 251)
  {
    payload.append(251 - payload.size(), '\0');
  }

  mavlink_message_t msg;
  mavlink_msg_file_transfer_protocol_pack(kOwnSystemId, kOwnComponentId, &msg,
                                           0,  // target_network: broadcast, matches mavftp.py's self.network = 0
                                           _targetSystem, _targetComponent,
                                           reinterpret_cast<const uint8_t*>(payload.constData()));

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::sendConsoleCommand(const QString& command)
{
  if (!_hasTarget)
  {
    return;
  }

  QByteArray remaining = command.toUtf8();
  do
  {
    QByteArray chunk = remaining.left(MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN);
    remaining.remove(0, chunk.size());

    const int dataSize = chunk.size();
    // The parser expects exactly MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN
    // bytes in the data field regardless of count.
    chunk.append(MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN - chunk.size(), '\0');

    mavlink_message_t msg;
    mavlink_msg_serial_control_pack(kOwnSystemId, kOwnComponentId, &msg, SERIAL_CONTROL_DEV_SHELL,
                                     SERIAL_CONTROL_FLAG_EXCLUSIVE | SERIAL_CONTROL_FLAG_RESPOND |
                                         SERIAL_CONTROL_FLAG_MULTI,
                                     0,  // timeout
                                     0,  // baudrate: no change
                                     static_cast<uint8_t>(dataSize), reinterpret_cast<uint8_t*>(chunk.data()),
                                     _targetSystem, _targetComponent);

    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
    emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
  } while (!remaining.isEmpty());
}

void MavlinkReceiver::handleParamValue(const mavlink_message_t& msg)
{
  mavlink_param_value_t param{};
  mavlink_msg_param_value_decode(&msg, &param);

  char idBuffer[17] = {};
  std::memcpy(idBuffer, param.param_id, 16);
  const QString paramId = QString::fromLatin1(idBuffer);

  const double value = decodeParamValue(param.param_value, param.param_type);
  emit paramValueReceived(paramId, value, param.param_type);
  emit paramListEntryReceived(paramId, value, param.param_type, param.param_index, param.param_count);
}

void MavlinkReceiver::requestAllParams()
{
  if (!_hasTarget)
  {
    return;
  }

  mavlink_message_t msg;
  mavlink_msg_param_request_list_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::requestLogList()
{
  if (!_hasTarget)
  {
    return;
  }

  mavlink_message_t msg;
  mavlink_msg_log_request_list_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent,
                                     0,       // start: first available
                                     0xffff);  // end: last available

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::requestLogEnd()
{
  if (!_hasTarget)
  {
    return;
  }

  mavlink_message_t msg;
  mavlink_msg_log_request_end_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::sendMavlinkMessage(mavlink_message_t& message)
{
  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &message);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::setFlightMode(quint32 customMode)
{
  if (!_hasTarget)
  {
    return;
  }

  // The base mode keeps whatever the vehicle last reported about itself
  // (armed state and the rest) with the custom-mode flag set, exactly as
  // QGC's Vehicle::setFlightMode does - sending a bare flag would ask the
  // vehicle to drop the other states.
  const quint8 baseMode =
      static_cast<quint8>((_baseMode & ~MAV_MODE_FLAG_DECODE_POSITION_CUSTOM_MODE) | MAV_MODE_FLAG_CUSTOM_MODE_ENABLED);

  mavlink_message_t msg;
  if (_autopilotType == MAV_AUTOPILOT_ARDUPILOTMEGA)
  {
    // ArduPilot answers MAV_CMD_DO_SET_MODE with a COMMAND_ACK, so QGC
    // prefers it there (APMFirmwarePlugin::MAV_CMD_DO_SET_MODE_is_supported).
    // Its custom_mode is a plain mode number and goes in param2 whole.
    mavlink_msg_command_long_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent,
                                  MAV_CMD_DO_SET_MODE, 0, static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
                                  static_cast<float>(customMode), 0, 0, 0, 0, 0);
  }
  else
  {
    // PX4 does NOT accept MAV_CMD_DO_SET_MODE from a ground station the
    // way this was first written: its FirmwarePlugin leaves
    // MAV_CMD_DO_SET_MODE_is_supported() false, and QGC sends the SET_MODE
    // message instead. PX4's own commander does read the command's
    // param2/param3 as main mode and sub mode separately - not as halves
    // of custom_mode - which is why splitting custom_mode into 16-bit
    // pieces set neither and nothing switched.
    //
    // SET_MODE carries the whole packed custom_mode (main mode in bits
    // 16-23, sub mode in 24-31), which is what the vehicle reports back in
    // its heartbeat, so the two always agree.
    mavlink_msg_set_mode_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, baseMode, customMode);
  }

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::armDisarm(bool arm, bool force)
{
  if (!_hasTarget)
  {
    return;
  }

  // param2 = 21196 is the "force" magic number from the MAVLink spec, which
  // skips the vehicle's own arming checks. It is only ever sent when the
  // caller asked for it explicitly.
  mavlink_message_t msg;
  mavlink_msg_command_long_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent,
                                MAV_CMD_COMPONENT_ARM_DISARM, 0, arm ? 1.0f : 0.0f, force ? 21196.0f : 0.0f, 0, 0, 0, 0,
                                0);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::sendManualControl(int x, int y, int z, int r, quint16 buttons)
{
  if (!_hasTarget)
  {
    return;
  }

  // MANUAL_CONTROL, as QGC's Joystick sends it: pitch/roll/yaw are
  // -1000..1000 and throttle 0..1000 (or -1000..1000 where the vehicle
  // accepts it). The axes have already been scaled by the caller.
  const auto clamp = [](int v) { return static_cast<int16_t>(std::max(-1000, std::min(1000, v))); };
  mavlink_message_t msg;
  // The extension fields (buttons2, the s/t sticks and aux1-6) are not
  // used: enabled_extensions = 0 tells the vehicle to ignore them.
  mavlink_msg_manual_control_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, clamp(x), clamp(y), clamp(z),
                                  clamp(r), buttons, /*buttons2=*/0, /*enabled_extensions=*/0, /*s=*/0, /*t=*/0,
                                  /*aux1=*/0, /*aux2=*/0, /*aux3=*/0, /*aux4=*/0, /*aux5=*/0, /*aux6=*/0);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::eraseAllLogs()
{
  if (!_hasTarget)
  {
    return;
  }

  // LOG_ERASE, as QGC's OnboardLogController::eraseAll() sends it. The
  // vehicle answers nothing at all - the only way to see what happened is
  // to ask for the list again, which the caller does.
  mavlink_message_t msg;
  mavlink_msg_log_erase_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::requestLogData(quint16 logId, quint32 offset, quint32 count)
{
  if (!_hasTarget)
  {
    return;
  }

  mavlink_message_t msg;
  mavlink_msg_log_request_data_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent, logId,
                                     offset, count);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::handleLogEntry(const mavlink_message_t& msg)
{
  mavlink_log_entry_t entry{};
  mavlink_msg_log_entry_decode(&msg, &entry);

  emit logEntryReceived(entry.id, entry.size, entry.time_utc, entry.num_logs, entry.last_log_num);
}

void MavlinkReceiver::handleLogData(const mavlink_message_t& msg)
{
  mavlink_log_data_t data{};
  mavlink_msg_log_data_decode(&msg, &data);

  emit logDataReceived(data.id, data.ofs, QByteArray(reinterpret_cast<const char*>(data.data), data.count));
}

void MavlinkReceiver::requestParam(const QString& paramId)
{
  if (!_hasTarget)
  {
    return;
  }

  char idBuffer[16] = {};
  const QByteArray idBytes = paramId.toLatin1().left(16);
  std::memcpy(idBuffer, idBytes.constData(), idBytes.size());

  mavlink_message_t msg;
  mavlink_msg_param_request_read_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent, idBuffer,
                                       -1);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::setParam(const QString& paramId, double value, quint8 paramType)
{
  if (!_hasTarget)
  {
    return;
  }

  char idBuffer[16] = {};
  const QByteArray idBytes = paramId.toLatin1().left(16);
  std::memcpy(idBuffer, idBytes.constData(), idBytes.size());

  const float wireValue = encodeParamValue(value, paramType);

  mavlink_message_t msg;
  mavlink_msg_param_set_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent, idBuffer,
                              wireValue, paramType);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::testMotor(int motorNumber, double percent, int timeoutSecs)
{
  if (!_hasTarget)
  {
    return;
  }

  const double clampedPercent = qBound(0.0, percent, 100.0);

  mavlink_message_t msg;
  mavlink_msg_command_long_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent,
                                 MAV_CMD_DO_MOTOR_TEST,
                                 0,  // confirmation
                                 static_cast<float>(motorNumber), MOTOR_TEST_THROTTLE_PERCENT,
                                 static_cast<float>(clampedPercent), static_cast<float>(timeoutSecs),
                                 0.0f,  // motor count: unused
                                 0.0f,  // unused
                                 0.0f   // motor test order: unused
  );

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}

void MavlinkReceiver::stopMotor(int motorNumber)
{
  if (!_hasTarget)
  {
    return;
  }

  // Mirrors mavftp_gui.py's stop_all_motors exactly: 0% throttle, 0s
  // timeout. A 0s timeout/duration means "stop immediately" rather than
  // "hold 0% for 0 seconds", which is what makes this different from (and
  // more reliable than) testMotor(motor, 0.0).
  mavlink_message_t msg;
  mavlink_msg_command_long_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent,
                                 MAV_CMD_DO_MOTOR_TEST,
                                 0,  // confirmation
                                 static_cast<float>(motorNumber), MOTOR_TEST_THROTTLE_PERCENT,
                                 0.0f,  // 0% throttle
                                 0.0f,  // 0s timeout: stop immediately
                                 0.0f, 0.0f, 0.0f);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}
