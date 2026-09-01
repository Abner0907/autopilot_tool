#pragma once

#include <QObject>
#include <QTimer>
#include <QVector>

#include "mavlink_receiver.h"

// One mission item, in the terms the wire uses. Only what a waypoint
// mission needs: the app builds NAV_WAYPOINT items and reads back whatever
// the vehicle holds, without pretending to understand every MAV_CMD.
struct MissionItem
{
  quint16 command = MAV_CMD_NAV_WAYPOINT;
  // Relative to the vehicle's home altitude, which is what a waypoint
  // altitude means to anyone planning a flight.
  quint8 frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
  double latitude = 0.0;
  double longitude = 0.0;
  double altitude = 0.0;  // metres
  float param1 = 0.0f;    // NAV_WAYPOINT: hold time, seconds
  float param2 = 0.0f;    // acceptance radius, metres
  float param3 = 0.0f;    // pass-through radius
  float param4 = NAN;     // yaw; NaN = whatever the vehicle likes
  bool autoContinue = true;
};

// The MAVLink mission protocol - upload, download and clear - following
// QGroundControl's src/MissionManager/PlanManager.cc.
//
// Both directions are a strict request/response dance driven by the other
// end, so this is a small state machine rather than a pair of loops:
//
//   upload    MISSION_COUNT -> (MISSION_REQUEST[_INT] -> MISSION_ITEM_INT)*
//             -> MISSION_ACK
//   download  MISSION_REQUEST_LIST -> MISSION_COUNT
//             -> (MISSION_REQUEST_INT -> MISSION_ITEM_INT)* -> MISSION_ACK
//
// Nothing here is acknowledged at the transport level, so every step is
// under a timeout and is retried, exactly as PlanManager does it: a lost
// request otherwise leaves both ends waiting on each other for good.
class MissionManager : public QObject
{
  Q_OBJECT
public:
  explicit MissionManager(MavlinkReceiver* receiver, QObject* parent = nullptr);

  // Reads the vehicle's mission into items(), then emits downloaded().
  void download();
  // Writes `items` to the vehicle, replacing whatever is there.
  void upload(const QVector<MissionItem>& items);
  // Deletes the vehicle's mission (MISSION_CLEAR_ALL).
  void clearVehicleMission();
  // True while a transfer is in flight; another cannot be started.
  bool busy() const { return _state != Idle; }
  // What the last download read, or what the last upload wrote.
  const QVector<MissionItem>& items() const { return _items; }

signals:
  // Human-readable progress, for a status line: "Downloading item 3/12".
  void progress(const QString& message);
  void downloaded(const QVector<MissionItem>& items);
  void uploaded();
  void cleared();
  void failed(const QString& error);

private slots:
  void onMessageReceived(const mavlink_message_t& message);
  void onTimeout();

private:
  enum State
  {
    Idle,
    RequestingList,   // sent MISSION_REQUEST_LIST, expecting MISSION_COUNT
    RequestingItems,  // requesting each item in turn
    SendingCount,     // sent MISSION_COUNT, expecting the first request
    SendingItems,     // answering requests, expecting MISSION_ACK at the end
    Clearing,         // sent MISSION_CLEAR_ALL, expecting MISSION_ACK
  };

  void send(mavlink_message_t& message);
  void requestItem(int index);
  void sendCount();
  void sendItem(int index);
  void sendAck(quint8 type);
  void finish(State from);
  void fail(const QString& error);
  void restartTimeout();
  // What the last step was, so a timeout can repeat exactly that step.
  void retryCurrentStep();

  MavlinkReceiver* _receiver;
  QTimer _timeoutTimer;

  State _state = Idle;
  QVector<MissionItem> _items;      // downloaded, or being uploaded
  int _expectedCount = 0;
  int _nextIndex = 0;               // item being requested (download)
  int _lastRequestedIndex = -1;     // item last asked of us (upload)
  int _retries = 0;

  // PlanManager's own figures: a step is given 1.5 s and five retries
  // before the transfer is called off.
  static constexpr int kTimeoutMs = 1500;
  static constexpr int kMaxRetries = 5;
};
