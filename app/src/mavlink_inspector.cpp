#include "mavlink_inspector.h"

#include "mavlink_fields.h"

#include <algorithm>
#include <chrono>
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

MavlinkInspector::~MavlinkInspector()
{
  stopTlogRecording();
}

bool MavlinkInspector::startTlogRecording(const QString& filePath, QString* errorMessage)
{
  if (_tlogFile.isOpen())
  {
    stopTlogRecording();
  }

  _tlogFile.setFileName(filePath);
  if (!_tlogFile.open(QIODevice::WriteOnly | QIODevice::Truncate))
  {
    if (errorMessage)
    {
      *errorMessage = _tlogFile.errorString();
    }
    return false;
  }

  _tlogFilePath = filePath;
  _recordedMessageCount = 0;
  _recordedBytes = 0;
  emit tlogRecordingChanged(true);
  return true;
}

void MavlinkInspector::stopTlogRecording()
{
  if (!_tlogFile.isOpen())
  {
    return;
  }

  _tlogFile.flush();
  _tlogFile.close();
  emit tlogRecordingChanged(false);
}

void MavlinkInspector::writeTlogMessage(const mavlink_message_t& message)
{
  if (!_tlogFile.isOpen())
  {
    return;
  }

  // Standard .tlog record: 8-byte big-endian UNIX microsecond timestamp
  // followed by the raw MAVLink packet on the wire.
  const auto now = std::chrono::system_clock::now();
  const uint64_t timestampUSecs = static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count());

  constexpr int kTimestampSize = 8;
  uint8_t record[kTimestampSize + MAVLINK_MAX_PACKET_LEN];
  for (int i = 0; i < kTimestampSize; ++i)
  {
    record[i] = static_cast<uint8_t>((timestampUSecs >> ((7 - i) * 8)) & 0xFFu);
  }

  // Reconstruct the received packet with its original wire length rather
  // than calling mavlink_msg_to_send_buffer() (which trims trailing zeros
  // on MAVLink 2 and could invalidate the received checksum if the sender
  // had not trimmed them).
  uint8_t* pkt = record + kTimestampSize;
  uint16_t packetLen = 0;
  if (message.magic == MAVLINK_STX_MAVLINK1)
  {
    pkt[0] = message.magic;
    pkt[1] = message.len;
    pkt[2] = message.seq;
    pkt[3] = message.sysid;
    pkt[4] = message.compid;
    pkt[5] = static_cast<uint8_t>(message.msgid & 0xFFu);
    std::memcpy(pkt + 6, _MAV_PAYLOAD(&message), message.len);
    uint8_t* ck = pkt + 6 + message.len;
    ck[0] = static_cast<uint8_t>(message.checksum & 0xFFu);
    ck[1] = static_cast<uint8_t>((message.checksum >> 8) & 0xFFu);
    packetLen = static_cast<uint16_t>(8 + message.len);
  }
  else
  {
    pkt[0] = message.magic;
    pkt[1] = message.len;
    pkt[2] = message.incompat_flags;
    pkt[3] = message.compat_flags;
    pkt[4] = message.seq;
    pkt[5] = message.sysid;
    pkt[6] = message.compid;
    pkt[7] = static_cast<uint8_t>(message.msgid & 0xFFu);
    pkt[8] = static_cast<uint8_t>((message.msgid >> 8) & 0xFFu);
    pkt[9] = static_cast<uint8_t>((message.msgid >> 16) & 0xFFu);
    std::memcpy(pkt + 10, _MAV_PAYLOAD(&message), message.len);
    uint8_t* ck = pkt + 10 + message.len;
    ck[0] = static_cast<uint8_t>(message.checksum & 0xFFu);
    ck[1] = static_cast<uint8_t>((message.checksum >> 8) & 0xFFu);
    const uint8_t signatureLen =
        (message.incompat_flags & MAVLINK_IFLAG_SIGNED) ? MAVLINK_SIGNATURE_BLOCK_LEN : 0;
    if (signatureLen > 0)
    {
      std::memcpy(ck + 2, message.signature, signatureLen);
    }
    packetLen = static_cast<uint16_t>(12 + message.len + signatureLen);
  }

  const qint64 totalLen = kTimestampSize + packetLen;
  const qint64 written = _tlogFile.write(reinterpret_cast<const char*>(record), totalLen);
  if (written != totalLen)
  {
    const QString error = _tlogFile.errorString();
    stopTlogRecording();
    emit tlogRecordingError(QString("Failed writing telemetry log: %1").arg(error));
    return;
  }

  ++_recordedMessageCount;
  _recordedBytes += static_cast<quint64>(written);
}

void MavlinkInspector::onMessageReceived(const mavlink_message_t& message)
{
  writeTlogMessage(message);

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
  if (_tlogFile.isOpen())
  {
    _tlogFile.flush();
  }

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
