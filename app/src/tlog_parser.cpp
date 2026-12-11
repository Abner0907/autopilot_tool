#include "tlog_parser.h"

#include "mavlink_fields.h"

#include <QDateTime>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <optional>
#include <set>
#include <stdexcept>

namespace
{
constexpr size_t kTimestampSize = sizeof(uint64_t);

// Parsing a file must not disturb the channels the live link uses:
// MAVLINK_COMM_0 belongs to MavlinkReceiver.
constexpr mavlink_channel_t kParseChannel = MAVLINK_COMM_3;

// A tlog timestamp is UNIX microseconds. Anything outside "somewhere
// between 2000 and tomorrow" is not one - which is how a log written
// little-endian is recognised, and how a garbage record is caught.
constexpr uint64_t kEarliestPlausibleUSecs = 946684800ULL * 1000000ULL;  // 2000-01-01

uint64_t latestPlausibleUSecs()
{
  return static_cast<uint64_t>(QDateTime::currentSecsSinceEpoch() + 86400) * 1000000ULL;
}

uint64_t readBigEndian64(const char* p)
{
  uint64_t value = 0;
  for (int i = 0; i < 8; ++i)
  {
    value = (value << 8) | static_cast<uint8_t>(p[i]);
  }
  return value;
}

uint64_t byteSwap64(uint64_t v)
{
  uint64_t out = 0;
  for (int i = 0; i < 8; ++i)
  {
    out = (out << 8) | ((v >> (8 * i)) & 0xFFu);
  }
  return out;
}

// Returns 0 when neither byte order gives a plausible time.
uint64_t parseTimestamp(const char* p)
{
  const uint64_t latest = latestPlausibleUSecs();
  const uint64_t big = readBigEndian64(p);
  if (big >= kEarliestPlausibleUSecs && big <= latest)
  {
    return big;
  }
  // Some recorders wrote the timestamp in the host's byte order.
  const uint64_t little = byteSwap64(big);
  if (little >= kEarliestPlausibleUSecs && little <= latest)
  {
    return little;
  }
  return 0;
}

const char* paramTypeName(uint8_t type)
{
  switch (type)
  {
    case MAV_PARAM_TYPE_UINT8:
      return "uint8_t";
    case MAV_PARAM_TYPE_INT8:
      return "int8_t";
    case MAV_PARAM_TYPE_UINT16:
      return "uint16_t";
    case MAV_PARAM_TYPE_INT16:
      return "int16_t";
    case MAV_PARAM_TYPE_UINT32:
      return "uint32_t";
    case MAV_PARAM_TYPE_INT32:
      return "int32_t";
    case MAV_PARAM_TYPE_UINT64:
      return "uint64_t";
    case MAV_PARAM_TYPE_INT64:
      return "int64_t";
    case MAV_PARAM_TYPE_REAL32:
      return "float";
    case MAV_PARAM_TYPE_REAL64:
      return "double";
    default:
      return "float";
  }
}

// PX4 and ArduPilot both pack a non-float parameter's bits into the wire's
// float slot rather than converting it (mavlink_param_union_t), so an
// INT32 of 2 arrives as the float whose bits are 2 - see the same decode in
// mavlink_receiver.cpp.
double decodeParamValue(float wireValue, uint8_t type)
{
  mavlink_param_union_t u{};
  u.param_float = wireValue;
  switch (type)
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
      return wireValue;
  }
}
}  // namespace

bool TlogParser::looksLikeTlog(const char* data, size_t size)
{
  if (size < kTimestampSize + 8)
  {
    return false;
  }
  if (parseTimestamp(data) == 0)
  {
    return false;
  }
  const uint8_t magic = static_cast<uint8_t>(data[kTimestampSize]);
  return magic == 0xFD || magic == 0xFE || magic == 0x55;  // MAVLink 2, 1, 0.9
}

TlogParser::TlogParser(const char* data, size_t size)
{
  if (!looksLikeTlog(data, size))
  {
    throw std::runtime_error("Not a MAVLink telemetry log");
  }

  mavlink_reset_channel_status(kParseChannel);

  // Samples are collected per (message id, sending system) and only named
  // at the end. A log has more than one sender in it - the ground station
  // heartbeats too, and it is the one that sends MANUAL_CONTROL - so
  // interleaving them into one topic would mix two vehicles' data, while
  // naming topics as they appear would hand the plain name to whichever
  // system happened to transmit first. The vehicle's topics get the plain
  // names; everyone else's are suffixed.
  struct Source
  {
    uint32_t msgid = 0;
    uint8_t sysid = 0;
    uint8_t compid = 0;
    std::string messageName;
    Timeseries series;
  };
  std::map<uint64_t, Source> sources;  // key: msgid << 16 | sysid << 8 | compid
  struct PendingStatusText
  {
    uint16_t id = 0;
    MessageLog entry;
    std::vector<std::optional<std::string>> chunks;
  };
  std::map<uint16_t, PendingStatusText> pendingTexts;
  const auto saveStatusText = [this](PendingStatusText& text, bool complete) {
    for (const auto& chunk : text.chunks)
    {
      text.entry.message += chunk ? *chunk : " ... ";
    }
    if (!complete)
    {
      text.entry.message += " ...";
    }
    _logs.push_back(std::move(text.entry));
  };
  int vehicleSysid = -1;
  std::set<uint8_t> systems;
  std::set<uint32_t> unknownIds;
  size_t messageCount = 0;
  bool sawMavlink2 = false;
  uint64_t firstTimeUSecs = 0;
  uint64_t lastTimeUSecs = 0;
  uint64_t lastGoodTimeUSecs = 0;

  size_t pos = 0;
  while (pos + kTimestampSize < size)
  {
    uint64_t timestamp = parseTimestamp(data + pos);
    pos += kTimestampSize;
    if (timestamp == 0)
    {
      // A record whose timestamp did not survive - keep the message on the
      // previous one rather than dropping it or moving the whole log's
      // time origin to a garbage value.
      timestamp = lastGoodTimeUSecs;
    }

    mavlink_message_t message{};
    mavlink_status_t status{};
    bool complete = false;
    while (pos < size && !complete)
    {
      complete = mavlink_parse_char(kParseChannel, static_cast<uint8_t>(data[pos]), &message, &status);
      ++pos;
    }
    if (!complete)
    {
      break;  // trailing bytes that never finish a message
    }
    if (timestamp == 0)
    {
      continue;  // nothing before it to borrow a time from
    }
    lastGoodTimeUSecs = timestamp;
    if (firstTimeUSecs == 0)
    {
      firstTimeUSecs = timestamp;
    }
    lastTimeUSecs = timestamp;
    ++messageCount;
    systems.insert(message.sysid);
    sawMavlink2 = sawMavlink2 || (message.magic == MAVLINK_STX);

    const mavlink_message_info_t* info = mavlink_get_message_info(&message);
    if (!info)
    {
      // A message from a dialect this build does not know. Counted, so the
      // Info tab can say so, but there is no way to name its fields.
      unknownIds.insert(message.msgid);
      continue;
    }

    if (message.msgid == MAVLINK_MSG_ID_PARAM_VALUE)
    {
      mavlink_param_value_t param{};
      mavlink_msg_param_value_decode(&message, &param);
      char name[17] = {};
      std::memcpy(name, param.param_id, sizeof(param.param_id));
      const std::string paramName(name);
      const double value = decodeParamValue(param.param_value, param.param_type);
      // A log holds the whole parameter set, often more than once; the
      // last value seen is the one that was in force.
      auto existing = std::find_if(_parameters.begin(), _parameters.end(),
                                   [&](const Parameter& p) { return p.name == paramName; });
      if (existing != _parameters.end())
      {
        existing->value = value;
      }
      else
      {
        _parameters.push_back({ paramName, paramTypeName(param.param_type), value });
      }
    }
    else if (message.msgid == MAVLINK_MSG_ID_STATUSTEXT)
    {
      mavlink_statustext_t text{};
      mavlink_msg_statustext_decode(&message, &text);
      char buffer[sizeof(text.text) + 1] = {};
      std::memcpy(buffer, text.text, sizeof(text.text));
      const char level = text.severity <= MAV_SEVERITY_DEBUG ? static_cast<char>('0' + text.severity) : '?';
      const uint16_t sender = (static_cast<uint16_t>(message.sysid) << 8) | message.compid;
      const auto pending = pendingTexts.find(sender);
      if (pending != pendingTexts.end() && pending->second.id != text.id)
      {
        saveStatusText(pending->second, false);
        pendingTexts.erase(pending);
      }
      if (text.id == 0)
      {
        _logs.push_back({ level, timestamp, buffer });
      }
      else
      {
        auto& entry = pendingTexts[sender];
        if (entry.chunks.empty())
        {
          entry.id = text.id;
          entry.entry.level = level;
        }
        entry.entry.timestamp = timestamp;
        const size_t index = text.chunk_seq;
        if (entry.chunks.size() <= index)
        {
          entry.chunks.resize(index + 1);
        }
        entry.chunks[index] = buffer;
        if (entry.chunks[index]->size() < sizeof(text.text))
        {
          saveStatusText(entry, true);
          pendingTexts.erase(sender);
        }
      }
    }

    if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT && vehicleSysid < 0)
    {
      mavlink_heartbeat_t heartbeat{};
      mavlink_msg_heartbeat_decode(&message, &heartbeat);
      // Not a ground station and not a peripheral announcing itself: this
      // is the system whose topics are the interesting ones.
      if (heartbeat.autopilot != MAV_AUTOPILOT_INVALID && heartbeat.type != MAV_TYPE_GCS)
      {
        vehicleSysid = message.sysid;
      }
    }

    // --- the message as a topic ---------------------------------------
    const uint64_t key = (static_cast<uint64_t>(message.msgid) << 16) |
                         (static_cast<uint64_t>(message.sysid) << 8) | message.compid;
    Source& source = sources[key];
    if (source.messageName.empty())
    {
      source.msgid = message.msgid;
      source.sysid = message.sysid;
      source.compid = message.compid;
      source.messageName = info->name;
    }

    Timeseries& ts = source.series;
    const bool firstSample = ts.timestamps.empty();
    ts.timestamps.push_back(timestamp);

    const uint8_t* payload = reinterpret_cast<const uint8_t*>(&message.payload64[0]);
    size_t column = 0;
    for (unsigned int i = 0; i < info->num_fields; ++i)
    {
      const mavlink_field_info_t& field = info->fields[i];
      if (field.type == MAVLINK_TYPE_CHAR)
      {
        continue;  // a string is not a curve; STATUSTEXT and PARAM_VALUE
                   // carry the ones that matter, handled above
      }
      const unsigned int elementSize = static_cast<unsigned int>(mavlinkTypeSize(field.type));
      const unsigned int elements = field.array_length > 0 ? field.array_length : 1;
      for (unsigned int index = 0; index < elements; ++index)
      {
        const unsigned int offset = field.wire_offset + index * elementSize;
        // Untransmitted (MAVLink 2 trims trailing zeros) reads as zero,
        // which is what it means on the wire.
        const double value = mavlinkFieldWasTransmitted(offset, elementSize, message.len)
                                 ? mavlinkReadNumeric(payload, offset, field.type)
                                 : 0.0;
        if (firstSample)
        {
          std::string columnName = std::string("/") + field.name;
          if (field.array_length > 0)
          {
            columnName += "[" + std::to_string(index) + "]";
          }
          ts.data.emplace_back(columnName, std::vector<double>());
          ts.data.back().second.reserve(64);
        }
        if (column < ts.data.size())
        {
          ts.data[column].second.push_back(value);
        }
        ++column;
      }
    }
  }

  if (messageCount == 0)
  {
    throw std::runtime_error("No MAVLink messages found in the telemetry log");
  }
  for (auto& pending : pendingTexts)
  {
    saveStatusText(pending.second, false);
  }
  const auto byTimestamp = [](const MessageLog& a, const MessageLog& b) { return a.timestamp < b.timestamp; };
  if (!std::is_sorted(_logs.begin(), _logs.end(), byTimestamp))
  {
    std::stable_sort(_logs.begin(), _logs.end(), byTimestamp);
  }

  // Name the topics now that the vehicle is known: its own get the plain
  // message name, another system's the same name plus who sent it.
  std::map<uint32_t, bool> plainNameTaken;
  for (auto& [key, source] : sources)
  {
    (void)key;
    const bool isVehicle = (vehicleSysid < 0) || (source.sysid == vehicleSysid);
    if (isVehicle && !plainNameTaken[source.msgid])
    {
      plainNameTaken[source.msgid] = true;
      _timeseries[source.messageName] = std::move(source.series);
    }
    else
    {
      _timeseries[source.messageName + "." + std::to_string(source.sysid) + "_" + std::to_string(source.compid)] =
          std::move(source.series);
    }
  }

  const double durationSecs = (lastTimeUSecs - firstTimeUSecs) / 1e6;
  _info["log_format"] = "MAVLink telemetry log (.tlog)";
  _info["mavlink_version"] = sawMavlink2 ? "2" : "1";
  _info["messages"] = std::to_string(messageCount);
  _info["message_types"] = std::to_string(_timeseries.size());
  _info["duration_s"] = std::to_string(durationSecs);
  _info["recorded_utc"] =
      QDateTime::fromMSecsSinceEpoch(static_cast<qint64>(firstTimeUSecs / 1000), Qt::UTC)
          .toString("yyyy-MM-dd hh:mm:ss")
          .toStdString();
  std::string systemList;
  for (uint8_t sysid : systems)
  {
    systemList += (systemList.empty() ? "" : ", ") + std::to_string(sysid);
  }
  _info["mavlink_systems"] = systemList;
  if (!unknownIds.empty())
  {
    _info["unknown_message_ids"] = std::to_string(unknownIds.size());
  }
}
