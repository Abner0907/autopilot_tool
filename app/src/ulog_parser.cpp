#include "ulog_parser.h"

#include <cstdio>
#include <cmath>
#include "math_constants.h"
#include <functional>
#include <limits>

namespace
{
// ULog on-disk message layout, from ulog_messages.h in PlotJuggler's
// DataLoadULog plugin / the PX4 ULog spec.
#pragma pack(push, 1)
struct FileHeader
{
  uint8_t magic[8];
  uint64_t timestamp;
};
#pragma pack(pop)

constexpr int kMsgHeaderLen = 3;  // uint16_t msg_size + uint8_t msg_type

enum class MsgType : uint8_t
{
  Format = 'F',
  Data = 'D',
  Info = 'I',
  InfoMultiple = 'M',
  Parameter = 'P',
  ParameterDefault = 'Q',
  AddLoggedMsg = 'A',
  RemoveLoggedMsg = 'R',
  Sync = 'S',
  Dropout = 'O',
  Logging = 'L',
  LoggingTagged = 'C',
  FlagBits = 'B',
};

// Ported verbatim in behaviour from PlotJuggler's DataLoadULog
// ulog_parser.cpp: [w,x,y,z] quaternion -> roll/pitch/yaw in radians.
struct RPY
{
  double roll;
  double pitch;
  double yaw;
};

RPY quaternionToRPY(double w, double x, double y, double z)
{
  RPY rpy;
  const double norm2 = w * w + x * x + y * y + z * z;
  if (std::abs(norm2 - 1.0) > std::numeric_limits<double>::epsilon() && norm2 > 0.0)
  {
    const double mult = 1.0 / std::sqrt(norm2);
    w *= mult;
    x *= mult;
    y *= mult;
    z *= mult;
  }

  const double sinr_cosp = 2 * (w * x + y * z);
  const double cosr_cosp = 1 - 2 * (x * x + y * y);
  rpy.roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = 2 * (w * y - z * x);
  rpy.pitch = (std::abs(sinp) >= 1) ? std::copysign(HALF_PI, sinp) : std::asin(sinp);

  const double siny_cosp = 2 * (w * z + x * y);
  const double cosy_cosp = 1 - 2 * (y * y + z * z);
  rpy.yaw = std::atan2(siny_cosp, cosy_cosp);
  return rpy;
}

bool startsWith(const std::string& s, const char* prefix)
{
  const size_t len = std::strlen(prefix);
  return s.size() >= len && s.compare(0, len, prefix) == 0;
}

bool endsWith(const std::string& s, char suffix)
{
  return !s.empty() && s.back() == suffix;
}

std::vector<std::string> splitString(const std::string& s, char delim)
{
  std::vector<std::string> parts;
  size_t pos = 0;
  while (pos <= s.size())
  {
    size_t next = s.find(delim, pos);
    if (next == std::string::npos)
    {
      next = s.size();
    }
    parts.push_back(s.substr(pos, next - pos));
    pos = next + 1;
  }
  return parts;
}
}  // namespace

ULogParser::ULogParser(DataStream& datastream, bool parseData)
{
  if (!readFileHeader(datastream))
  {
    throw std::runtime_error("ULog: wrong header");
  }
  if (!readFileDefinitions(datastream))
  {
    throw std::runtime_error("ULog: error loading definitions");
  }

  datastream.offset = _dataSectionStart;

  while (datastream)
  {
    if (datastream.offset + kMsgHeaderLen > datastream._length)
    {
      break;  // truncated trailing header - stop rather than read out of bounds
    }
    uint16_t msgSize;
    uint8_t msgType;
    {
      char header[kMsgHeaderLen];
      datastream.read(header, kMsgHeaderLen);
      memcpy(&msgSize, header, sizeof(uint16_t));
      msgType = static_cast<uint8_t>(header[2]);
    }
    if (datastream.offset + msgSize > datastream._length)
    {
      break;  // truncated trailing message - stop rather than read out of bounds
    }

    _readBuffer.resize(static_cast<size_t>(msgSize) + 1);
    char* message = _readBuffer.data();
    datastream.read(message, msgSize);
    message[msgSize] = '\0';

    switch (static_cast<MsgType>(msgType))
    {
      case MsgType::AddLoggedMsg:
      {
        Subscription sub;
        sub.multi_id = static_cast<uint8_t>(message[0]);
        memcpy(&sub.msg_id, message + 1, sizeof(uint16_t));
        sub.message_name.assign(message + 3, static_cast<size_t>(msgSize) - 3);

        const auto it = _formats.find(sub.message_name);
        if (it != _formats.end())
        {
          sub.format = &it->second;
        }
        if (sub.multi_id > 0)
        {
          _messageNamesWithMultiId.insert(sub.message_name);
        }
        _subscriptions[sub.msg_id] = sub;
      }
      break;

      case MsgType::RemoveLoggedMsg:
      {
        uint16_t msgId;
        memcpy(&msgId, message, sizeof(uint16_t));
        _subscriptions.erase(msgId);
      }
      break;

      case MsgType::Data:
      {
        if (!parseData)
        {
          break;
        }
        uint16_t msgId;
        memcpy(&msgId, message, sizeof(uint16_t));
        const auto subIt = _subscriptions.find(msgId);
        if (subIt == _subscriptions.end() || !subIt->second.format)
        {
          continue;
        }
        parseDataMessage(subIt->second, message + 2);
      }
      break;

      case MsgType::Parameter:
      {
        // key: 1-byte length + "<type> <name>", then the value bytes.
        const uint8_t keyLen = static_cast<uint8_t>(message[0]);
        std::string key(message + 1, keyLen);
        const size_t spacePos = key.find(' ');
        if (spacePos != std::string::npos)
        {
          Parameter param;
          param.name = key.substr(spacePos + 1);
          const std::string type = key.substr(0, spacePos);
          const char* valuePtr = message + 1 + keyLen;
          if (type == "float")
          {
            float v;
            memcpy(&v, valuePtr, sizeof(float));
            param.value = v;
          }
          else
          {
            int32_t v;
            memcpy(&v, valuePtr, sizeof(int32_t));
            param.value = v;
          }
          bool found = false;
          for (Parameter& existing : _parameters)
          {
            if (existing.name == param.name)
            {
              existing = param;
              found = true;
              break;
            }
          }
          if (!found)
          {
            _parameters.push_back(param);
          }
        }
      }
      break;

      case MsgType::Logging:
      {
        // level(1) + timestamp(8) + message text (remainder)
        if (msgSize >= 9)
        {
          MessageLog log;
          log.level = message[0];
          memcpy(&log.timestamp, message + 1, sizeof(uint64_t));
          log.message.assign(message + 9, static_cast<size_t>(msgSize) - 9);
          _messageLogs.push_back(std::move(log));
        }
      }
      break;

      case MsgType::InfoMultiple:
        // The post-flight `perf top` dump is written here, after the
        // flight, rather than in the definitions section.
        readInfoMultiple(message, msgSize);
        break;

      default:
        break;  // SYNC/DROPOUT/PARAMETER_DEFAULT: not needed for plotting
    }
  }
}

void ULogParser::parseDataMessage(const Subscription& sub, const char* message)
{
  std::string tsName = sub.message_name;
  if (_messageNamesWithMultiId.count(tsName) > 0)
  {
    char buf[16];
    snprintf(buf, sizeof(buf), ".%02d", sub.multi_id);
    tsName += buf;
  }

  auto it = _timeseries.find(tsName);
  if (it == _timeseries.end())
  {
    it = _timeseries.insert({ tsName, createTimeseries(*sub.format) }).first;
  }

  size_t index = 0;
  parseSimpleDataMessage(it->second, *sub.format, message, &index);
  addEulerAngleData(it->second);
}

void ULogParser::addEulerAngleData(Timeseries& ts)
{
  if (ts.quatColumn < 0 || ts.eulerColumn < 0)
  {
    return;
  }
  const size_t q = static_cast<size_t>(ts.quatColumn);
  const size_t e = static_cast<size_t>(ts.eulerColumn);
  if (e + 2 >= ts.data.size() || q + 3 >= ts.data.size())
  {
    return;
  }
  // Every quaternion component must have received this message's sample.
  for (size_t k = 0; k < 4; ++k)
  {
    if (ts.data[q + k].second.empty())
    {
      return;
    }
  }

  const RPY rpy = quaternionToRPY(ts.data[q + 0].second.back(), ts.data[q + 1].second.back(),
                                   ts.data[q + 2].second.back(), ts.data[q + 3].second.back());
  constexpr double kRadToDeg = 57.29577951308232;
  ts.data[e + 0].second.push_back(kRadToDeg * rpy.roll);
  ts.data[e + 1].second.push_back(kRadToDeg * rpy.pitch);
  ts.data[e + 2].second.push_back(kRadToDeg * rpy.yaw);
}

const char* ULogParser::parseSimpleDataMessage(Timeseries& ts, const Format& format, const char* message,
                                                size_t* index)
{
  bool timestampPushed = false;
  for (const Field& field : format.fields)
  {
    if (startsWith(field.field_name, "_padding"))
    {
      message += field.array_size;
      continue;
    }

    for (int arrayPos = 0; arrayPos < field.array_size; ++arrayPos)
    {
      if (format.timestamp_idx >= 0 && static_cast<int>(*index) == format.timestamp_idx && !timestampPushed)
      {
        timestampPushed = true;
        uint64_t t;
        memcpy(&t, message, sizeof(uint64_t));
        ts.timestamps.push_back(t);
        message += sizeof(uint64_t);
      }

      double value = 0.0;
      switch (field.type)
      {
        case UINT8:
        {
          uint8_t v;
          memcpy(&v, message, 1);
          value = v;
          message += 1;
        }
        break;
        case INT8:
        {
          int8_t v;
          memcpy(&v, message, 1);
          value = v;
          message += 1;
        }
        break;
        case UINT16:
        {
          uint16_t v;
          memcpy(&v, message, 2);
          value = v;
          message += 2;
        }
        break;
        case INT16:
        {
          int16_t v;
          memcpy(&v, message, 2);
          value = v;
          message += 2;
        }
        break;
        case UINT32:
        {
          uint32_t v;
          memcpy(&v, message, 4);
          value = v;
          message += 4;
        }
        break;
        case INT32:
        {
          int32_t v;
          memcpy(&v, message, 4);
          value = v;
          message += 4;
        }
        break;
        case UINT64:
        {
          uint64_t v;
          memcpy(&v, message, 8);
          value = static_cast<double>(v);
          message += 8;
        }
        break;
        case INT64:
        {
          int64_t v;
          memcpy(&v, message, 8);
          value = static_cast<double>(v);
          message += 8;
        }
        break;
        case FLOAT:
        {
          float v;
          memcpy(&v, message, 4);
          value = v;
          message += 4;
        }
        break;
        case DOUBLE:
        {
          double v;
          memcpy(&v, message, 8);
          value = v;
          message += 8;
        }
        break;
        case CHAR:
        {
          value = static_cast<double>(message[0]);
          message += 1;
        }
        break;
        case BOOL:
        {
          value = message[0] != 0 ? 1.0 : 0.0;
          message += 1;
        }
        break;
        case OTHER:
        {
          const auto formatIt = _formats.find(field.other_type_id);
          if (formatIt == _formats.end())
          {
            break;  // unknown nested type - can't safely continue decoding this message
          }
          message += sizeof(uint64_t);  // nested struct's own (unused) timestamp field
          message = parseSimpleDataMessage(ts, formatIt->second, message, index);
        }
        break;
      }

      if (field.type != OTHER)
      {
        ts.data[(*index)++].second.push_back(value);
      }
    }
  }
  return message;
}

ULogParser::Timeseries ULogParser::createTimeseries(const Format& format)
{
  Timeseries ts;

  std::function<void(const Format&, const std::string&)> appendFields = [&](const Format& fmt,
                                                                              const std::string& prefix) {
    for (const Field& field : fmt.fields)
    {
      if (startsWith(field.field_name, "_padding"))
      {
        continue;
      }
      const std::string newPrefix = prefix + "/" + field.field_name;
      for (int i = 0; i < field.array_size; ++i)
      {
        std::string suffix;
        if (field.array_size > 1)
        {
          char buf[16];
          snprintf(buf, sizeof(buf), ".%02d", i);
          suffix = buf;
        }
        if (field.type != OTHER)
        {
          ts.data.push_back({ newPrefix + suffix, std::vector<double>() });
        }
        else
        {
          const auto it = _formats.find(field.other_type_id);
          if (it != _formats.end())
          {
            appendFields(it->second, newPrefix + suffix);
          }
        }
      }
    }
  };
  appendFields(format, {});

  // A `q`/`q_d` quaternion (4 elements) also gets roll/pitch/yaw columns
  // derived from it, as PlotJuggler's DataLoadULog does - Euler angles are
  // far more useful to plot than raw quaternion components.
  size_t flatIndex = 0;
  for (const Field& field : format.fields)
  {
    if (startsWith(field.field_name, "_padding"))
    {
      continue;
    }
    if ((field.field_name == "q" || field.field_name == "q_d") && field.array_size == 4)
    {
      ts.quatColumn = static_cast<int>(flatIndex);
      ts.eulerColumn = static_cast<int>(ts.data.size());
      const std::string prefix = "/" + field.field_name + "_euler";
      ts.data.push_back({ prefix + "/roll_deg", std::vector<double>() });
      ts.data.push_back({ prefix + "/pitch_deg", std::vector<double>() });
      ts.data.push_back({ prefix + "/yaw_deg", std::vector<double>() });
      break;
    }
    // OTHER (nested struct) fields expand to a variable number of columns,
    // so stop counting rather than guess a wrong flat index.
    if (field.type == OTHER)
    {
      break;
    }
    flatIndex += static_cast<size_t>(field.array_size);
  }

  return ts;
}

bool ULogParser::readFileHeader(DataStream& ds)
{
  FileHeader header;
  ds.read(reinterpret_cast<char*>(&header), sizeof(header));
  if (!ds)
  {
    return false;
  }
  static const uint8_t magic[7] = { 'U', 'L', 'o', 'g', 0x01, 0x12, 0x35 };
  if (memcmp(magic, header.magic, sizeof(magic)) != 0)
  {
    return false;
  }
  _headerTimestamp = header.timestamp;
  return true;
}

bool ULogParser::readFileDefinitions(DataStream& ds)
{
  while (true)
  {
    if (ds.offset + kMsgHeaderLen > ds._length)
    {
      return false;
    }
    uint16_t msgSize;
    uint8_t msgType;
    {
      char header[kMsgHeaderLen];
      ds.read(header, kMsgHeaderLen);
      memcpy(&msgSize, header, sizeof(uint16_t));
      msgType = static_cast<uint8_t>(header[2]);
    }
    if (ds.offset + msgSize > ds._length)
    {
      return false;
    }

    switch (static_cast<MsgType>(msgType))
    {
      case MsgType::FlagBits:
        if (!readFlagBits(ds, msgSize))
        {
          return false;
        }
        break;
      case MsgType::Format:
        if (!readFormat(ds, msgSize))
        {
          return false;
        }
        break;
      case MsgType::Parameter:
        if (!readParameter(ds, msgSize))
        {
          return false;
        }
        break;
      case MsgType::Info:
        if (!readInfo(ds, msgSize))
        {
          return false;
        }
        break;
      case MsgType::InfoMultiple:
      {
        _readBuffer.resize(msgSize);
        ds.read(_readBuffer.data(), msgSize);
        if (!ds)
        {
          return false;
        }
        readInfoMultiple(_readBuffer.data(), msgSize);
        break;
      }
      case MsgType::AddLoggedMsg:
        _dataSectionStart = ds.offset - kMsgHeaderLen;
        return true;
      default:
        ds.offset += msgSize;  // PARAMETER_DEFAULT/unknown: skip
        break;
    }
  }
}

bool ULogParser::readFlagBits(DataStream& ds, uint16_t msgSize)
{
  ds.offset += msgSize;  // appended-data handling not needed for plotting
  return true;
}

bool ULogParser::readFormat(DataStream& ds, uint16_t msgSize)
{
  _readBuffer.resize(static_cast<size_t>(msgSize) + 1);
  char* buffer = _readBuffer.data();
  ds.read(buffer, msgSize);
  if (!ds)
  {
    return false;
  }
  buffer[msgSize] = '\0';

  const std::string str(buffer);
  const size_t colonPos = str.find(':');
  if (colonPos == std::string::npos)
  {
    return false;
  }

  Format format;
  format.name = str.substr(0, colonPos);

  for (std::string fieldSection : splitString(str.substr(colonPos + 1), ';'))
  {
    if (fieldSection.empty())
    {
      continue;
    }
    const std::vector<std::string> pair = splitString(fieldSection, ' ');
    if (pair.size() < 2)
    {
      continue;
    }
    std::string typeStr = pair[0];
    const std::string& fieldName = pair[1];

    Field field;
    struct TypeEntry
    {
      const char* prefix;
      FormatType type;
    };
    static const TypeEntry kTypes[] = {
      { "int8_t", INT8 },   { "int16_t", INT16 },   { "int32_t", INT32 },   { "int64_t", INT64 },
      { "uint8_t", UINT8 }, { "uint16_t", UINT16 }, { "uint32_t", UINT32 }, { "uint64_t", UINT64 },
      { "double", DOUBLE }, { "float", FLOAT },     { "bool", BOOL },       { "char", CHAR },
    };

    bool matched = false;
    for (const TypeEntry& entry : kTypes)
    {
      if (startsWith(typeStr, entry.prefix))
      {
        field.type = entry.type;
        typeStr = typeStr.substr(std::strlen(entry.prefix));
        matched = true;
        break;
      }
    }
    if (!matched)
    {
      field.type = OTHER;
      const size_t bracketPos = typeStr.find('[');
      if (bracketPos != std::string::npos && endsWith(typeStr, ']'))
      {
        field.other_type_id = typeStr.substr(0, bracketPos);
        typeStr = typeStr.substr(bracketPos);
      }
      else
      {
        field.other_type_id = typeStr;
        typeStr.clear();
      }
    }

    field.array_size = 1;
    if (!typeStr.empty() && typeStr[0] == '[')
    {
      field.array_size = 0;
      size_t i = 1;
      while (i < typeStr.size() && typeStr[i] != ']')
      {
        field.array_size = field.array_size * 10 + (typeStr[i] - '0');
        ++i;
      }
    }

    if (field.type == UINT64 && fieldName == "timestamp")
    {
      format.timestamp_idx = static_cast<int>(format.fields.size());
    }
    else
    {
      field.field_name = fieldName;
      format.fields.push_back(field);
    }
  }

  _formats[format.name] = std::move(format);
  return true;
}

bool ULogParser::readInfo(DataStream& ds, uint16_t msgSize)
{
  _readBuffer.resize(msgSize);
  char* message = _readBuffer.data();
  ds.read(message, msgSize);
  if (!ds)
  {
    return false;
  }

  const uint8_t keyLen = static_cast<uint8_t>(message[0]);
  if (static_cast<size_t>(1 + keyLen) > msgSize)
  {
    return true;  // malformed - skip rather than read out of bounds
  }
  const std::string rawKey(message + 1, keyLen);
  const char* valuePtr = message + 1 + keyLen;
  const size_t valueLen = static_cast<size_t>(msgSize) - 1 - keyLen;

  const size_t spacePos = rawKey.find(' ');
  if (spacePos == std::string::npos)
  {
    return true;
  }
  const std::string type = rawKey.substr(0, spacePos);
  const std::string key = rawKey.substr(spacePos + 1);

  std::string value;
  if (startsWith(type, "char["))
  {
    value.assign(valuePtr, valueLen);
  }
  else if (type == "bool" && valueLen >= 1)
  {
    value = (*reinterpret_cast<const uint8_t*>(valuePtr) != 0) ? "true" : "false";
  }
  else if (type == "uint8_t" && valueLen >= 1)
  {
    value = std::to_string(*reinterpret_cast<const uint8_t*>(valuePtr));
  }
  else if (type == "int8_t" && valueLen >= 1)
  {
    value = std::to_string(*reinterpret_cast<const int8_t*>(valuePtr));
  }
  else if (type == "uint16_t" && valueLen >= 2)
  {
    uint16_t v;
    memcpy(&v, valuePtr, 2);
    value = std::to_string(v);
  }
  else if (type == "int16_t" && valueLen >= 2)
  {
    int16_t v;
    memcpy(&v, valuePtr, 2);
    value = std::to_string(v);
  }
  else if (type == "uint32_t" && valueLen >= 4)
  {
    uint32_t v;
    memcpy(&v, valuePtr, 4);
    value = std::to_string(v);
  }
  else if (type == "int32_t" && valueLen >= 4)
  {
    int32_t v;
    memcpy(&v, valuePtr, 4);
    value = std::to_string(v);
  }
  else if (type == "uint64_t" && valueLen >= 8)
  {
    uint64_t v;
    memcpy(&v, valuePtr, 8);
    value = std::to_string(v);
  }
  else if (type == "int64_t" && valueLen >= 8)
  {
    int64_t v;
    memcpy(&v, valuePtr, 8);
    value = std::to_string(v);
  }
  else if (type == "float" && valueLen >= 4)
  {
    float v;
    memcpy(&v, valuePtr, 4);
    value = std::to_string(v);
  }
  else if (type == "double" && valueLen >= 8)
  {
    double v;
    memcpy(&v, valuePtr, 8);
    value = std::to_string(v);
  }
  else
  {
    return true;  // unknown/unsupported type - skip rather than misinterpret bytes
  }

  _info[key] = value;
  return true;
}

// message_info_multiple_header_s: is_continued(1) + key_len(1) + key +
// value. A message with is_continued set carries the rest of the value
// its predecessor with the same key began, so the pieces are joined back
// together here - what a reader wants is the console output, not the
// 1200-byte chunks it was written in.
void ULogParser::readInfoMultiple(const char* message, uint16_t msgSize)
{
  if (msgSize < 2)
  {
    return;
  }
  const bool isContinued = static_cast<uint8_t>(message[0]) != 0;
  const uint8_t keyLen = static_cast<uint8_t>(message[1]);
  if (static_cast<size_t>(2) + keyLen > msgSize)
  {
    return;  // malformed - skip rather than read out of bounds
  }

  const std::string rawKey(message + 2, keyLen);
  const size_t spacePos = rawKey.find(' ');
  if (spacePos == std::string::npos)
  {
    return;
  }
  const std::string type = rawKey.substr(0, spacePos);
  const std::string key = rawKey.substr(spacePos + 1);
  // Every INFO_MULTIPLE PX4 writes is text. A numeric one would need the
  // same type dispatch readInfo() does, per chunk, which no log exercises
  // - so it is skipped rather than guessed at.
  if (!startsWith(type, "char["))
  {
    return;
  }

  const std::string value(message + 2 + keyLen, static_cast<size_t>(msgSize) - 2 - keyLen);
  std::vector<std::string>& values = _infoMultiple[key];
  if (isContinued && !values.empty())
  {
    // Two different things arrive as continuations. The console output is
    // one long text cut into fixed-size chunks, and joining those with
    // anything would break words in half. The perf dumps write one
    // counter per message with no line ending of its own, so joined
    // as-is they come out as a single unreadable run. Which it is, is
    // decided by the first chunk: text that carries its own newlines is
    // put back together untouched, and text that carries none gets one
    // per chunk.
    if (_infoMultipleLineJoin[key])
    {
      values.back() += '\n';
    }
    values.back() += value;
  }
  else
  {
    _infoMultipleLineJoin[key] = value.find('\n') == std::string::npos;
    values.push_back(value);
  }
}

bool ULogParser::readParameter(DataStream& ds, uint16_t msgSize)
{
  _readBuffer.resize(msgSize);
  char* message = _readBuffer.data();
  ds.read(message, msgSize);
  if (!ds)
  {
    return false;
  }

  const uint8_t keyLen = static_cast<uint8_t>(message[0]);
  std::string key(message + 1, keyLen);
  const size_t spacePos = key.find(' ');
  if (spacePos == std::string::npos)
  {
    return true;
  }

  Parameter param;
  param.name = key.substr(spacePos + 1);
  const std::string type = key.substr(0, spacePos);
  param.type = type;
  const char* valuePtr = message + 1 + keyLen;
  if (type == "float")
  {
    float v;
    memcpy(&v, valuePtr, sizeof(float));
    param.value = v;
  }
  else
  {
    int32_t v;
    memcpy(&v, valuePtr, sizeof(int32_t));
    param.value = v;
  }
  _parameters.push_back(param);
  return true;
}
