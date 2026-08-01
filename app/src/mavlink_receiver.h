#pragma once

#include <QObject>
#include <QByteArray>
#include <QElapsedTimer>
#include <array>

#include <mavlink.h>

// Tracks whether each field-group of HIGHRES_IMU (and DISTANCE_SENSOR's
// current_distance) is actively changing. A group is "fresh" if its
// value(s) changed the last time the corresponding message was received;
// the timestamp of that last change is exposed so the UI can decide when
// a group has gone stale (> 1s).
class MavlinkReceiver : public QObject
{
  Q_OBJECT
public:
  enum Group
  {
    Accel = 0,
    Gyro,
    Mag,
    PressureAlt,
    DistanceSensor,
    GroupCount
  };

  explicit MavlinkReceiver(QObject* parent = nullptr);

  // Milliseconds since the given group's values last changed.
  // Returns -1 if no data has ever been received for that group.
  qint64 msSinceLastChange(Group group) const;

public slots:
  void feed(const QByteArray& data);

signals:
  void highresImuUpdated();
  void distanceSensorUpdated();

private:
  void handleHighresImu(const mavlink_message_t& msg);
  void handleDistanceSensor(const mavlink_message_t& msg);
  void markIfChanged(Group group, bool changed);

  mavlink_message_t _message{};
  mavlink_status_t _status{};

  bool _hasPrevious = false;
  mavlink_highres_imu_t _previous{};

  bool _hasPreviousDistance = false;
  mavlink_distance_sensor_t _previousDistance{};

  std::array<QElapsedTimer, GroupCount> _lastChangeTimer;
  std::array<bool, GroupCount> _everUpdated{};
};
