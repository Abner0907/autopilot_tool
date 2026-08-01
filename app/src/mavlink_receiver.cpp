#include "mavlink_receiver.h"

#include <cstring>

MavlinkReceiver::MavlinkReceiver(QObject* parent) : QObject(parent)
{
  _everUpdated.fill(false);
}

qint64 MavlinkReceiver::msSinceLastChange(Group group) const
{
  if (!_everUpdated[group])
  {
    return -1;
  }
  return _lastChangeTimer[group].elapsed();
}

void MavlinkReceiver::feed(const QByteArray& data)
{
  for (unsigned char byte : data)
  {
    if (mavlink_parse_char(MAVLINK_COMM_0, byte, &_message, &_status))
    {
      if (_message.msgid == MAVLINK_MSG_ID_HIGHRES_IMU)
      {
        handleHighresImu(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_DISTANCE_SENSOR)
      {
        handleDistanceSensor(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_HEARTBEAT)
      {
        handleHeartbeat(_message);
      }
      else if (_message.msgid == MAVLINK_MSG_ID_PARAM_VALUE)
      {
        handleParamValue(_message);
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

  _previous = imu;
  _hasPrevious = true;

  emit highresImuUpdated();
}

void MavlinkReceiver::handleDistanceSensor(const mavlink_message_t& msg)
{
  mavlink_distance_sensor_t distance{};
  mavlink_msg_distance_sensor_decode(&msg, &distance);

  const bool distanceChanged =
      !_hasPreviousDistance || distance.current_distance != _previousDistance.current_distance;

  markIfChanged(DistanceSensor, distanceChanged);

  _previousDistance = distance;
  _hasPreviousDistance = true;

  emit distanceSensorUpdated();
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

    if (isFirstDiscovery)
    {
      emit vehicleDiscovered();
    }
  }
}

void MavlinkReceiver::handleParamValue(const mavlink_message_t& msg)
{
  mavlink_param_value_t param{};
  mavlink_msg_param_value_decode(&msg, &param);

  char idBuffer[17] = {};
  std::memcpy(idBuffer, param.param_id, 16);
  const QString paramId = QString::fromLatin1(idBuffer);

  emit paramValueReceived(paramId, param.param_value, param.param_type);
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

void MavlinkReceiver::setParam(const QString& paramId, float value, quint8 paramType)
{
  if (!_hasTarget)
  {
    return;
  }

  char idBuffer[16] = {};
  const QByteArray idBytes = paramId.toLatin1().left(16);
  std::memcpy(idBuffer, idBytes.constData(), idBytes.size());

  mavlink_message_t msg;
  mavlink_msg_param_set_pack(kOwnSystemId, kOwnComponentId, &msg, _targetSystem, _targetComponent, idBuffer, value,
                              paramType);

  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  emit bytesToSend(QByteArray(reinterpret_cast<const char*>(buffer), length));
}
