#include "mavlink_inspector.h"

#include <algorithm>
#include <cstring>

namespace
{
constexpr int kRateTimerIntervalMs = 1000;

// MAVLink2 trims trailing all-zero bytes from a message before it's
// considered "sent" (msg.len shrinks accordingly), and the CRC checksum is
// then written *directly into that trimmed region* of payload64
// (mavlink_ck_a/mavlink_ck_b in mavlink_types.h: "checksum is immediately
// after the payload bytes"). So any field whose bytes fall at or past
// msg.len isn't really there anymore - reading it back out of payload64
// returns checksum bytes, not the field's (untransmitted, implicitly
// zero) value. The generated mavlink_msg_..._decode() functions guard
// against this (returning 0 for such fields); this must too, since it
// reads directly from payload64 instead of going through those functions
// (matching QGCMAVLinkMessage::_updateFields in FlyDynamics3/QGC, which
// reads directly from message.payload64 the same way - but does NOT
// appear to guard against this trimmed-checksum-aliasing case).
bool fieldWasTransmitted(unsigned int offset, unsigned int size, uint8_t msgLen)
{
  return offset + size <= msgLen;
}

// Reads a single numeric field out of a message's raw payload at the given
// wire_offset. Caller must have already checked fieldWasTransmitted().
double readNumeric(const uint8_t* payload, unsigned int offset, uint8_t mavlinkType)
{
  switch (mavlinkType)
  {
    case MAVLINK_TYPE_UINT8_T:
      return *(payload + offset);
    case MAVLINK_TYPE_INT8_T:
      return *reinterpret_cast<const int8_t*>(payload + offset);
    case MAVLINK_TYPE_UINT16_T:
    {
      uint16_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    case MAVLINK_TYPE_INT16_T:
    {
      int16_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    case MAVLINK_TYPE_UINT32_T:
    {
      uint32_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    case MAVLINK_TYPE_INT32_T:
    {
      int32_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    case MAVLINK_TYPE_UINT64_T:
    {
      uint64_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return static_cast<double>(v);
    }
    case MAVLINK_TYPE_INT64_T:
    {
      int64_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return static_cast<double>(v);
    }
    case MAVLINK_TYPE_FLOAT:
    {
      float v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    case MAVLINK_TYPE_DOUBLE:
    {
      double v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    default:
      return 0.0;
  }
}

int typeSize(uint8_t mavlinkType)
{
  switch (mavlinkType)
  {
    case MAVLINK_TYPE_CHAR:
    case MAVLINK_TYPE_UINT8_T:
    case MAVLINK_TYPE_INT8_T:
      return 1;
    case MAVLINK_TYPE_UINT16_T:
    case MAVLINK_TYPE_INT16_T:
      return 2;
    case MAVLINK_TYPE_UINT32_T:
    case MAVLINK_TYPE_INT32_T:
    case MAVLINK_TYPE_FLOAT:
      return 4;
    case MAVLINK_TYPE_UINT64_T:
    case MAVLINK_TYPE_INT64_T:
    case MAVLINK_TYPE_DOUBLE:
      return 8;
    default:
      return 1;
  }
}
}  // namespace

MavlinkInspector::MavlinkInspector(QObject* parent) : QObject(parent)
{
  connect(&_rateTimer, &QTimer::timeout, this, &MavlinkInspector::refreshRates);
  _rateTimer.start(kRateTimerIntervalMs);
}

void MavlinkInspector::onMessageReceived(const mavlink_message_t& message)
{
  auto it = _entries.find(message.msgid);
  if (it == _entries.end())
  {
    const mavlink_message_info_t* info = mavlink_get_message_info(&message);
    Entry entry;
    entry.name = info ? QString::fromLatin1(info->name) : QString("MSG_%1").arg(message.msgid);
    entry.lastMessage = message;
    entry.countSinceLastTick = 1;
    _entries.insert(message.msgid, entry);
    emit newMessageSeen();
    return;
  }

  it->lastMessage = message;
  ++it->countSinceLastTick;
}

void MavlinkInspector::refreshRates()
{
  for (auto it = _entries.begin(); it != _entries.end(); ++it)
  {
    // Exponential moving average, matching QGCMAVLinkMessage::updateFreq.
    it->rateHz = (0.2 * it->rateHz) + (0.8 * it->countSinceLastTick);
    it->countSinceLastTick = 0;
  }
  emit ratesUpdated();
}

QStringList MavlinkInspector::messageLabels() const
{
  QStringList labels;
  for (auto it = _entries.constBegin(); it != _entries.constEnd(); ++it)
  {
    labels.append(QString("%1 (%2)").arg(it->name).arg(it.key()));
  }
  labels.sort();
  return labels;
}

quint32 MavlinkInspector::msgidForLabel(const QString& label) const
{
  const int open = label.lastIndexOf('(');
  const int close = label.lastIndexOf(')');
  if (open < 0 || close < 0 || close <= open)
  {
    return 0;
  }
  return label.mid(open + 1, close - open - 1).toUInt();
}

double MavlinkInspector::rateHz(quint32 msgid) const
{
  auto it = _entries.constFind(msgid);
  return it == _entries.constEnd() ? 0.0 : it->rateHz;
}

QVector<MavlinkInspector::Field> MavlinkInspector::fields(quint32 msgid) const
{
  QVector<Field> result;

  auto it = _entries.constFind(msgid);
  if (it == _entries.constEnd())
  {
    return result;
  }

  const mavlink_message_t& msg = it->lastMessage;
  const mavlink_message_info_t* info = mavlink_get_message_info(&msg);
  if (!info)
  {
    return result;
  }

  const uint8_t* payload = reinterpret_cast<const uint8_t*>(&msg.payload64[0]);

  for (unsigned int i = 0; i < info->num_fields; ++i)
  {
    const mavlink_field_info_t& fieldInfo = info->fields[i];

    if (fieldInfo.type == MAVLINK_TYPE_CHAR)
    {
      const unsigned int length = fieldInfo.array_length > 0 ? fieldInfo.array_length : 1;
      const unsigned int transmittedLength =
          fieldInfo.wire_offset >= msg.len ? 0 : std::min<unsigned int>(length, msg.len - fieldInfo.wire_offset);

      char buffer[MAVLINK_MAX_PAYLOAD_LEN + 1] = {};
      std::memcpy(buffer, payload + fieldInfo.wire_offset, transmittedLength);
      buffer[length] = '\0';

      Field field;
      field.name = QString::fromLatin1(fieldInfo.name);
      field.displayValue = QString::fromLatin1(buffer);
      field.isNumeric = false;
      result.append(field);
      continue;
    }

    const unsigned int elementSize = typeSize(fieldInfo.type);

    if (fieldInfo.array_length > 0)
    {
      for (unsigned int index = 0; index < fieldInfo.array_length; ++index)
      {
        const unsigned int offset = fieldInfo.wire_offset + index * elementSize;
        const double value =
            fieldWasTransmitted(offset, elementSize, msg.len) ? readNumeric(payload, offset, fieldInfo.type) : 0.0;

        Field field;
        field.name = QString("%1[%2]").arg(fieldInfo.name).arg(index);
        field.numericValue = value;
        field.isNumeric = true;
        field.displayValue = QString::number(value);
        result.append(field);
      }
    }
    else
    {
      const double value = fieldWasTransmitted(fieldInfo.wire_offset, elementSize, msg.len)
                                ? readNumeric(payload, fieldInfo.wire_offset, fieldInfo.type)
                                : 0.0;

      Field field;
      field.name = QString::fromLatin1(fieldInfo.name);
      field.numericValue = value;
      field.isNumeric = true;
      field.displayValue = QString::number(value);
      result.append(field);
    }
  }

  return result;
}
