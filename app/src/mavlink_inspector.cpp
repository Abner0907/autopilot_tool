#include "mavlink_inspector.h"

#include "mavlink_fields.h"

#include <algorithm>
#include <cstring>

namespace
{
constexpr int kRateTimerIntervalMs = 1000;

// Field reads go through mavlink_fields.h, which explains the MAVLink 2
// payload trimming these have to account for.
using ::mavlinkFieldWasTransmitted;
using ::mavlinkReadNumeric;
using ::mavlinkTypeSize;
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

    const unsigned int elementSize = mavlinkTypeSize(fieldInfo.type);

    if (fieldInfo.array_length > 0)
    {
      for (unsigned int index = 0; index < fieldInfo.array_length; ++index)
      {
        const unsigned int offset = fieldInfo.wire_offset + index * elementSize;
        const double value =
            mavlinkFieldWasTransmitted(offset, elementSize, msg.len) ? mavlinkReadNumeric(payload, offset, fieldInfo.type) : 0.0;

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
      const double value = mavlinkFieldWasTransmitted(fieldInfo.wire_offset, elementSize, msg.len)
                                ? mavlinkReadNumeric(payload, fieldInfo.wire_offset, fieldInfo.type)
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
