#include "mission_manager.h"

#include <cmath>

namespace
{
// Only plain waypoint missions are handled; fences and rally points are
// separate mission types on the same protocol.
constexpr quint8 kMissionType = MAV_MISSION_TYPE_MISSION;

QString missionResultText(quint8 result)
{
  switch (result)
  {
    case MAV_MISSION_ACCEPTED: return "accepted";
    case MAV_MISSION_ERROR: return "generic error";
    case MAV_MISSION_UNSUPPORTED_FRAME: return "unsupported frame";
    case MAV_MISSION_UNSUPPORTED: return "unsupported command";
    case MAV_MISSION_NO_SPACE: return "no space for that many items";
    case MAV_MISSION_INVALID: return "invalid item";
    case MAV_MISSION_INVALID_PARAM1: return "invalid param1";
    case MAV_MISSION_INVALID_PARAM2: return "invalid param2";
    case MAV_MISSION_INVALID_PARAM3: return "invalid param3";
    case MAV_MISSION_INVALID_PARAM4: return "invalid param4";
    case MAV_MISSION_INVALID_PARAM5_X: return "invalid latitude";
    case MAV_MISSION_INVALID_PARAM6_Y: return "invalid longitude";
    case MAV_MISSION_INVALID_PARAM7: return "invalid altitude";
    case MAV_MISSION_INVALID_SEQUENCE: return "items arrived out of order";
    case MAV_MISSION_DENIED: return "denied";
    case MAV_MISSION_OPERATION_CANCELLED: return "cancelled";
    default: return QString("result %1").arg(result);
  }
}
}  // namespace

MissionManager::MissionManager(MavlinkReceiver* receiver, QObject* parent) : QObject(parent), _receiver(receiver)
{
  _timeoutTimer.setSingleShot(true);
  connect(&_timeoutTimer, &QTimer::timeout, this, &MissionManager::onTimeout);
  connect(_receiver, &MavlinkReceiver::messageReceived, this, &MissionManager::onMessageReceived);
}

void MissionManager::send(mavlink_message_t& message)
{
  _receiver->sendMavlinkMessage(message);
  restartTimeout();
}

void MissionManager::restartTimeout()
{
  _timeoutTimer.start(kTimeoutMs);
}

void MissionManager::download()
{
  if (busy() || !_receiver->hasVehicle())
  {
    return;
  }
  _items.clear();
  _expectedCount = 0;
  _nextIndex = 0;
  _retries = 0;
  _state = RequestingList;

  mavlink_message_t msg;
  mavlink_msg_mission_request_list_pack(_receiver->ownSystemId(), _receiver->ownComponentId(), &msg,
                                        _receiver->targetSystem(), _receiver->targetComponent(), kMissionType);
  emit progress("Asking the vehicle for its mission...");
  send(msg);
}

void MissionManager::upload(const QVector<MissionItem>& items)
{
  if (busy() || !_receiver->hasVehicle())
  {
    return;
  }
  _items = items;
  _retries = 0;
  _lastRequestedIndex = -1;
  _state = SendingCount;
  sendCount();
}

void MissionManager::clearVehicleMission()
{
  if (busy() || !_receiver->hasVehicle())
  {
    return;
  }
  _retries = 0;
  _state = Clearing;

  mavlink_message_t msg;
  mavlink_msg_mission_clear_all_pack(_receiver->ownSystemId(), _receiver->ownComponentId(), &msg,
                                     _receiver->targetSystem(), _receiver->targetComponent(), kMissionType);
  emit progress("Clearing the vehicle's mission...");
  send(msg);
}

void MissionManager::sendCount()
{
  mavlink_message_t msg;
  mavlink_msg_mission_count_pack(_receiver->ownSystemId(), _receiver->ownComponentId(), &msg,
                                 _receiver->targetSystem(), _receiver->targetComponent(),
                                 static_cast<quint16>(_items.size()), kMissionType, /*opaque_id=*/0);
  emit progress(QString("Uploading %1 mission item(s)...").arg(_items.size()));
  send(msg);
}

void MissionManager::requestItem(int index)
{
  mavlink_message_t msg;
  mavlink_msg_mission_request_int_pack(_receiver->ownSystemId(), _receiver->ownComponentId(), &msg,
                                       _receiver->targetSystem(), _receiver->targetComponent(),
                                       static_cast<quint16>(index), kMissionType);
  emit progress(QString("Downloading item %1/%2...").arg(index + 1).arg(_expectedCount));
  send(msg);
}

void MissionManager::sendItem(int index)
{
  if (index < 0 || index >= _items.size())
  {
    return;
  }
  const MissionItem& item = _items[index];

  // Latitude and longitude go on the wire as 1e7 degrees, except in
  // MAV_FRAME_MISSION where those slots are plain parameters.
  const bool geographic = item.frame != MAV_FRAME_MISSION;
  mavlink_message_t msg;
  mavlink_msg_mission_item_int_pack(
      _receiver->ownSystemId(), _receiver->ownComponentId(), &msg, _receiver->targetSystem(),
      _receiver->targetComponent(), static_cast<quint16>(index), item.frame, item.command,
      /*current=*/index == 0 ? 1 : 0, item.autoContinue ? 1 : 0, item.param1, item.param2, item.param3, item.param4,
      geographic ? static_cast<qint32>(std::lround(item.latitude * 1e7)) : static_cast<qint32>(item.latitude),
      geographic ? static_cast<qint32>(std::lround(item.longitude * 1e7)) : static_cast<qint32>(item.longitude),
      static_cast<float>(item.altitude), kMissionType);
  emit progress(QString("Uploading item %1/%2...").arg(index + 1).arg(_items.size()));
  send(msg);
}

void MissionManager::sendAck(quint8 type)
{
  mavlink_message_t msg;
  mavlink_msg_mission_ack_pack(_receiver->ownSystemId(), _receiver->ownComponentId(), &msg,
                               _receiver->targetSystem(), _receiver->targetComponent(), type, kMissionType,
                               /*opaque_id=*/0);
  _receiver->sendMavlinkMessage(msg);  // the end of a transfer: nothing to wait for
}

void MissionManager::finish(State from)
{
  _timeoutTimer.stop();
  _state = Idle;
  _retries = 0;

  switch (from)
  {
    case RequestingItems:
    case RequestingList:
      emit progress(QString("Mission downloaded: %1 item(s).").arg(_items.size()));
      emit downloaded(_items);
      break;
    case SendingCount:
    case SendingItems:
      emit progress(QString("Mission uploaded: %1 item(s).").arg(_items.size()));
      emit uploaded();
      break;
    case Clearing:
      _items.clear();
      emit progress("The vehicle's mission was cleared.");
      emit cleared();
      break;
    default:
      break;
  }
}

void MissionManager::fail(const QString& error)
{
  _timeoutTimer.stop();
  _state = Idle;
  _retries = 0;
  emit failed(error);
}

void MissionManager::retryCurrentStep()
{
  switch (_state)
  {
    case RequestingList:
    {
      mavlink_message_t msg;
      mavlink_msg_mission_request_list_pack(_receiver->ownSystemId(), _receiver->ownComponentId(), &msg,
                                            _receiver->targetSystem(), _receiver->targetComponent(), kMissionType);
      send(msg);
      break;
    }
    case RequestingItems:
      requestItem(_nextIndex);
      break;
    case SendingCount:
      sendCount();
      break;
    case SendingItems:
      // The vehicle drives this direction; all that can be repeated is the
      // last item it asked for.
      if (_lastRequestedIndex >= 0)
      {
        sendItem(_lastRequestedIndex);
      }
      else
      {
        sendCount();
      }
      break;
    case Clearing:
    {
      mavlink_message_t msg;
      mavlink_msg_mission_clear_all_pack(_receiver->ownSystemId(), _receiver->ownComponentId(), &msg,
                                         _receiver->targetSystem(), _receiver->targetComponent(), kMissionType);
      send(msg);
      break;
    }
    case Idle:
      break;
  }
}

void MissionManager::onTimeout()
{
  if (_state == Idle)
  {
    return;
  }
  if (++_retries > kMaxRetries)
  {
    fail("The vehicle stopped answering during the mission transfer.");
    return;
  }
  emit progress(QString("No answer - retrying (%1/%2)...").arg(_retries).arg(kMaxRetries));
  retryCurrentStep();
}

void MissionManager::onMessageReceived(const mavlink_message_t& message)
{
  if (_state == Idle || message.sysid != _receiver->targetSystem())
  {
    return;
  }

  switch (message.msgid)
  {
    case MAVLINK_MSG_ID_MISSION_COUNT:
    {
      if (_state != RequestingList)
      {
        return;
      }
      mavlink_mission_count_t count{};
      mavlink_msg_mission_count_decode(&message, &count);
      if (count.mission_type != kMissionType)
      {
        return;
      }
      _retries = 0;
      _expectedCount = count.count;
      _items.clear();
      if (_expectedCount == 0)
      {
        // Nothing to fetch, but the transfer still has to be closed off.
        sendAck(MAV_MISSION_ACCEPTED);
        finish(RequestingItems);
        return;
      }
      _items.reserve(_expectedCount);
      _nextIndex = 0;
      _state = RequestingItems;
      requestItem(_nextIndex);
      break;
    }

    case MAVLINK_MSG_ID_MISSION_ITEM_INT:
    {
      if (_state != RequestingItems)
      {
        return;
      }
      mavlink_mission_item_int_t wire{};
      mavlink_msg_mission_item_int_decode(&message, &wire);
      if (wire.mission_type != kMissionType)
      {
        return;
      }
      // Anything but the item just asked for is a duplicate of an earlier
      // answer; ignoring it keeps the sequence in step.
      if (wire.seq != _nextIndex)
      {
        return;
      }
      _retries = 0;

      MissionItem item;
      item.command = wire.command;
      item.frame = wire.frame;
      const bool geographic = wire.frame != MAV_FRAME_MISSION;
      item.latitude = geographic ? wire.x * 1e-7 : wire.x;
      item.longitude = geographic ? wire.y * 1e-7 : wire.y;
      item.altitude = wire.z;
      item.param1 = wire.param1;
      item.param2 = wire.param2;
      item.param3 = wire.param3;
      item.param4 = wire.param4;
      item.autoContinue = wire.autocontinue != 0;
      _items.append(item);

      ++_nextIndex;
      if (_nextIndex >= _expectedCount)
      {
        sendAck(MAV_MISSION_ACCEPTED);
        finish(RequestingItems);
        return;
      }
      requestItem(_nextIndex);
      break;
    }

    // Both spellings arrive in practice: MISSION_REQUEST_INT from a
    // vehicle that has understood the int protocol, MISSION_REQUEST from
    // one that has not.
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
    case MAVLINK_MSG_ID_MISSION_REQUEST:
    {
      if (_state != SendingCount && _state != SendingItems)
      {
        return;
      }
      int seq = 0;
      if (message.msgid == MAVLINK_MSG_ID_MISSION_REQUEST_INT)
      {
        mavlink_mission_request_int_t request{};
        mavlink_msg_mission_request_int_decode(&message, &request);
        if (request.mission_type != kMissionType)
        {
          return;
        }
        seq = request.seq;
      }
      else
      {
        mavlink_mission_request_t request{};
        mavlink_msg_mission_request_decode(&message, &request);
        if (request.mission_type != kMissionType)
        {
          return;
        }
        seq = request.seq;
      }

      if (seq < 0 || seq >= _items.size())
      {
        fail(QString("The vehicle asked for mission item %1, which was never offered.").arg(seq));
        return;
      }
      _retries = 0;
      _state = SendingItems;
      _lastRequestedIndex = seq;
      sendItem(seq);
      break;
    }

    case MAVLINK_MSG_ID_MISSION_ACK:
    {
      mavlink_mission_ack_t ack{};
      mavlink_msg_mission_ack_decode(&message, &ack);
      if (ack.mission_type != kMissionType)
      {
        return;
      }
      if (_state != SendingItems && _state != SendingCount && _state != Clearing)
      {
        return;  // the ack that closes a download is ours, not theirs
      }
      if (ack.type != MAV_MISSION_ACCEPTED)
      {
        fail(QString("The vehicle rejected the mission: %1.").arg(missionResultText(ack.type)));
        return;
      }
      finish(_state);
      break;
    }

    default:
      break;
  }
}
