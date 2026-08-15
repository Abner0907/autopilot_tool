#include "dataflash_parser.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace
{
constexpr uint8_t kHead1 = 0xA3;
constexpr uint8_t kHead2 = 0x95;
constexpr int kPacketHeaderLen = 3;  // 0xA3 0x95 <type>

// The FMT packet describes every other type - including itself - but
// something has to bootstrap it, so its own layout is fixed by the format:
// type 0x80, 89 bytes, "BBnNZ" over Type,Length,Name,Format,Columns.
constexpr uint8_t kFmtType = 0x80;
constexpr size_t kFmtLength = 89;

struct CodeInfo
{
  size_t size;
  double mult;
  bool numeric;
};

// Format-char table, mirroring pymavlink's FORMAT_TO_STRUCT.
bool codeInfo(char code, CodeInfo* out)
{
  switch (code)
  {
    case 'b': *out = { 1, 1.0, true }; return true;    // int8
    case 'B': *out = { 1, 1.0, true }; return true;    // uint8
    case 'M': *out = { 1, 1.0, true }; return true;    // uint8 flight mode
    case 'h': *out = { 2, 1.0, true }; return true;    // int16
    case 'H': *out = { 2, 1.0, true }; return true;    // uint16
    case 'c': *out = { 2, 0.01, true }; return true;   // int16 * 100
    case 'C': *out = { 2, 0.01, true }; return true;   // uint16 * 100
    case 'i': *out = { 4, 1.0, true }; return true;    // int32
    case 'I': *out = { 4, 1.0, true }; return true;    // uint32
    case 'e': *out = { 4, 0.01, true }; return true;   // int32 * 100
    case 'E': *out = { 4, 0.01, true }; return true;   // uint32 * 100
    case 'L': *out = { 4, 1e-7, true }; return true;   // int32 lat/lon
    case 'f': *out = { 4, 1.0, true }; return true;    // float
    case 'd': *out = { 8, 1.0, true }; return true;    // double
    case 'q': *out = { 8, 1.0, true }; return true;    // int64
    case 'Q': *out = { 8, 1.0, true }; return true;    // uint64
    case 'n': *out = { 4, 1.0, false }; return true;   // char[4]
    case 'N': *out = { 16, 1.0, false }; return true;  // char[16]
    case 'Z': *out = { 64, 1.0, false }; return true;  // char[64]
    case 'a': *out = { 64, 1.0, false }; return true;  // int16[32]
    default: return false;
  }
}

template <typename T>
T readAs(const char* p)
{
  T value;
  memcpy(&value, p, sizeof(T));
  return value;
}

double readNumeric(const char* p, char code)
{
  switch (code)
  {
    case 'b': return static_cast<double>(readAs<int8_t>(p));
    case 'B':
    case 'M': return static_cast<double>(readAs<uint8_t>(p));
    case 'h':
    case 'c': return static_cast<double>(readAs<int16_t>(p));
    case 'H':
    case 'C': return static_cast<double>(readAs<uint16_t>(p));
    case 'i':
    case 'e':
    case 'L': return static_cast<double>(readAs<int32_t>(p));
    case 'I':
    case 'E': return static_cast<double>(readAs<uint32_t>(p));
    case 'f': return static_cast<double>(readAs<float>(p));
    case 'd': return readAs<double>(p);
    case 'q': return static_cast<double>(readAs<int64_t>(p));
    case 'Q': return static_cast<double>(readAs<uint64_t>(p));
    default: return 0.0;
  }
}

// Dataflash strings are fixed-width and NUL-padded (but not necessarily
// NUL-terminated when they fill the field exactly).
std::string readString(const char* p, size_t maxLen)
{
  size_t len = 0;
  while (len < maxLen && p[len] != '\0')
  {
    ++len;
  }
  return std::string(p, len);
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

bool DataflashParser::looksLikeDataflash(const char* data, size_t length)
{
  return length >= 3 && static_cast<uint8_t>(data[0]) == kHead1 && static_cast<uint8_t>(data[1]) == kHead2;
}

DataflashParser::DataflashParser(const char* data, size_t length, bool parseData)
{
  if (!looksLikeDataflash(data, length))
  {
    throw std::runtime_error("Dataflash: wrong header");
  }

  // Bootstrap: FMT describes itself, so it must be known before the first
  // packet is read.
  {
    MsgFormat fmt;
    fmt.name = "FMT";
    fmt.length = kFmtLength;
    const char* codes = "BBnNZ";
    const char* names[] = { "Type", "Length", "Name", "Format", "Columns" };
    size_t offset = 0;
    for (int i = 0; i < 5; ++i)
    {
      CodeInfo ci{};
      codeInfo(codes[i], &ci);
      Column column;
      column.name = names[i];
      column.code = codes[i];
      column.offset = offset;
      column.size = ci.size;
      column.mult = ci.mult;
      column.numeric = ci.numeric;
      fmt.columns.push_back(column);
      offset += ci.size;
    }
    _formats[kFmtType] = fmt;
  }

  size_t pos = 0;
  while (pos + kPacketHeaderLen <= length)
  {
    if (static_cast<uint8_t>(data[pos]) != kHead1 || static_cast<uint8_t>(data[pos + 1]) != kHead2)
    {
      // Corrupt or truncated packet (dataflash logs are commonly cut off
      // mid-write on power loss): step forward until the next header.
      ++pos;
      continue;
    }

    const uint8_t type = static_cast<uint8_t>(data[pos + 2]);
    const auto fmtIt = _formats.find(type);
    if (fmtIt == _formats.end())
    {
      // No FMT seen for this type yet, so its length is unknown and the
      // stream can only be picked up again at the next header.
      ++pos;
      continue;
    }

    const MsgFormat& fmt = fmtIt->second;
    if (pos + fmt.length > length)
    {
      break;
    }
    const char* body = data + pos + kPacketHeaderLen;
    pos += fmt.length;
    ++_packetCount;

    if (type == kFmtType)
    {
      registerFormat(fmt, body);
      continue;
    }
    if (fmt.name == "FMTU")
    {
      applyUnitIds(body, fmt);
      continue;
    }
    if (fmt.name == "UNIT" || fmt.name == "MULT")
    {
      // Self-description of the unit/multiplier ids FMTU refers to - no
      // flight data, so it has no business in the curve tree.
      continue;
    }
    if (fmt.name == "PARM")
    {
      readParameter(body, fmt);
      continue;
    }
    if (fmt.name == "MSG")
    {
      readMessageLog(body, fmt);
    }
    else if (fmt.name == "VER")
    {
      readVersion(body, fmt);
    }

    if (fmt.plottable && fmt.timeIdx >= 0)
    {
      const uint64_t t = static_cast<uint64_t>(readNumeric(body + fmt.columns[fmt.timeIdx].offset,
                                                            fmt.columns[fmt.timeIdx].code));
      if (!_haveTime)
      {
        _firstTimeUsec = t;
        _lastTimeUsec = t;
        _haveTime = true;
      }
      _firstTimeUsec = std::min(_firstTimeUsec, t);
      _lastTimeUsec = std::max(_lastTimeUsec, t);

      if (parseData)
      {
        appendSample(type, fmt, body);
      }
    }
  }

  _info["log_format"] = "ArduPilot dataflash";
  _info["packets"] = std::to_string(_packetCount);
  _info["message_types"] = std::to_string(_formats.size());
  if (_haveTime && _lastTimeUsec >= _firstTimeUsec)
  {
    const double seconds = static_cast<double>(_lastTimeUsec - _firstTimeUsec) / 1e6;
    _info["duration_s"] = std::to_string(seconds);
  }
}

void DataflashParser::registerFormat(const MsgFormat& fmtFormat, const char* body)
{
  // FMT: Type, Length, Name(char[4]), Format(char[16]), Columns(char[64]).
  const auto& c = fmtFormat.columns;
  if (c.size() < 5)
  {
    return;
  }
  const uint8_t type = static_cast<uint8_t>(readNumeric(body + c[0].offset, c[0].code));
  const size_t declaredLength = static_cast<size_t>(readNumeric(body + c[1].offset, c[1].code));
  const std::string name = readString(body + c[2].offset, c[2].size);
  const std::string format = readString(body + c[3].offset, c[3].size);
  const std::string labels = readString(body + c[4].offset, c[4].size);
  if (name.empty() || declaredLength < static_cast<size_t>(kPacketHeaderLen))
  {
    return;
  }

  const std::vector<std::string> columnNames = splitString(labels, ',');

  MsgFormat fmt;
  fmt.name = name;
  fmt.length = declaredLength;

  size_t offset = 0;
  for (size_t i = 0; i < format.size(); ++i)
  {
    CodeInfo ci{};
    if (!codeInfo(format[i], &ci))
    {
      // An unknown format char makes every field after it land at the
      // wrong offset, so the whole type has to be dropped.
      return;
    }
    Column column;
    column.name = (i < columnNames.size()) ? columnNames[i] : ("field" + std::to_string(i));
    column.code = format[i];
    column.offset = offset;
    column.size = ci.size;
    column.mult = ci.mult;
    column.numeric = ci.numeric;
    if (column.name == "TimeUS" && fmt.timeIdx < 0)
    {
      fmt.timeIdx = static_cast<int>(fmt.columns.size());
    }
    if (column.numeric && column.name != "TimeUS")
    {
      fmt.plottable = true;
    }
    fmt.columns.push_back(column);
    offset += ci.size;
  }

  // The declared length must cover the fields the format string implies,
  // otherwise decoding it would read past the packet.
  if (offset + kPacketHeaderLen > declaredLength)
  {
    return;
  }
  fmt.plottable = fmt.plottable && fmt.timeIdx >= 0;
  _formats[type] = fmt;
}

void DataflashParser::applyUnitIds(const char* body, const MsgFormat& fmtuFormat)
{
  // FMTU: TimeUS, FmtType, UnitIds(char[16]), MultIds(char[16]). A '#'
  // unit marks the message's instance field; the rest is display metadata
  // this viewer does not use.
  const Column* typeCol = nullptr;
  const Column* unitCol = nullptr;
  for (const Column& column : fmtuFormat.columns)
  {
    if (column.name == "FmtType") typeCol = &column;
    else if (column.name == "UnitIds") unitCol = &column;
  }
  if (!typeCol || !unitCol)
  {
    return;
  }

  const uint8_t target = static_cast<uint8_t>(readNumeric(body + typeCol->offset, typeCol->code));
  const std::string unitIds = readString(body + unitCol->offset, unitCol->size);

  const auto it = _formats.find(target);
  if (it == _formats.end())
  {
    return;
  }
  const size_t hash = unitIds.find('#');
  if (hash != std::string::npos && hash < it->second.columns.size())
  {
    it->second.instanceIdx = static_cast<int>(hash);
  }
}

void DataflashParser::readParameter(const char* body, const MsgFormat& fmt)
{
  const Column* nameCol = nullptr;
  const Column* valueCol = nullptr;
  for (const Column& column : fmt.columns)
  {
    if (column.name == "Name") nameCol = &column;
    else if (column.name == "Value") valueCol = &column;
  }
  if (!nameCol || !valueCol)
  {
    return;
  }

  Parameter param;
  param.name = readString(body + nameCol->offset, nameCol->size);
  param.type = "float";
  param.value = readNumeric(body + valueCol->offset, valueCol->code) * valueCol->mult;
  if (param.name.empty())
  {
    return;
  }

  // Parameters are dumped at the start of the log and re-logged whenever
  // one changes in flight; the last value is the one that was in effect.
  for (Parameter& existing : _parameters)
  {
    if (existing.name == param.name)
    {
      existing.value = param.value;
      return;
    }
  }
  _parameters.push_back(param);
}

void DataflashParser::readMessageLog(const char* body, const MsgFormat& fmt)
{
  const Column* textCol = nullptr;
  for (const Column& column : fmt.columns)
  {
    if (column.name == "Message")
    {
      textCol = &column;
    }
  }
  if (!textCol)
  {
    return;
  }

  MessageLog entry;
  entry.level = 'I';  // dataflash MSG carries no severity
  if (fmt.timeIdx >= 0)
  {
    const Column& timeCol = fmt.columns[static_cast<size_t>(fmt.timeIdx)];
    entry.timestamp = static_cast<uint64_t>(readNumeric(body + timeCol.offset, timeCol.code));
  }
  entry.message = readString(body + textCol->offset, textCol->size);
  _messageLogs.push_back(entry);
}

void DataflashParser::readVersion(const char* body, const MsgFormat& fmt)
{
  // VER: firmware/board identification, the closest dataflash equivalent
  // of ULog's INFO section.
  std::map<std::string, const Column*> byName;
  for (const Column& column : fmt.columns)
  {
    byName[column.name] = &column;
  }
  const auto value = [&](const char* name) -> double {
    const auto it = byName.find(name);
    return it == byName.end() ? 0.0 : readNumeric(body + it->second->offset, it->second->code);
  };
  const auto text = [&](const char* name) -> std::string {
    const auto it = byName.find(name);
    return it == byName.end() ? std::string() : readString(body + it->second->offset, it->second->size);
  };

  if (byName.count("FWS"))
  {
    _info["firmware_string"] = text("FWS");
  }
  if (byName.count("Maj") && byName.count("Min") && byName.count("Pat"))
  {
    _info["firmware_version"] = std::to_string(static_cast<int>(value("Maj"))) + "." +
                                std::to_string(static_cast<int>(value("Min"))) + "." +
                                std::to_string(static_cast<int>(value("Pat")));
  }
  if (byName.count("GH"))
  {
    char hash[16];
    snprintf(hash, sizeof(hash), "%08x", static_cast<uint32_t>(value("GH")));
    _info["git_hash"] = hash;
  }
  if (byName.count("BT"))
  {
    _info["board_type"] = std::to_string(static_cast<int>(value("BT")));
  }
  if (byName.count("BST"))
  {
    _info["board_subtype"] = std::to_string(static_cast<int>(value("BST")));
  }
  if (byName.count("APJ"))
  {
    _info["apj_board_id"] = std::to_string(static_cast<int>(value("APJ")));
  }
}

void DataflashParser::appendSample(uint8_t type, const MsgFormat& fmt, const char* body)
{
  int instance = 0;
  if (fmt.instanceIdx >= 0)
  {
    const Column& instanceCol = fmt.columns[static_cast<size_t>(fmt.instanceIdx)];
    instance = static_cast<int>(readNumeric(body + instanceCol.offset, instanceCol.code));
  }

  const uint32_t key = (static_cast<uint32_t>(type) << 8) | static_cast<uint32_t>(instance & 0xFF);
  Timeseries* series = nullptr;
  const auto keyIt = _seriesByKey.find(key);
  if (keyIt != _seriesByKey.end())
  {
    series = keyIt->second;
  }
  else
  {
    std::string topic = fmt.name;
    if (fmt.instanceIdx >= 0)
    {
      topic += "[" + std::to_string(instance) + "]";
    }
    // std::map nodes are stable, so the cached pointer stays valid.
    series = &_timeseries[topic];
    for (size_t i = 0; i < fmt.columns.size(); ++i)
    {
      const Column& column = fmt.columns[i];
      if (column.numeric && static_cast<int>(i) != fmt.timeIdx)
      {
        series->data.emplace_back("/" + column.name, std::vector<double>());
      }
    }
    _seriesByKey[key] = series;
  }

  const Column& timeCol = fmt.columns[static_cast<size_t>(fmt.timeIdx)];
  series->timestamps.push_back(static_cast<uint64_t>(readNumeric(body + timeCol.offset, timeCol.code)));

  size_t out = 0;
  for (size_t i = 0; i < fmt.columns.size(); ++i)
  {
    const Column& column = fmt.columns[i];
    if (!column.numeric || static_cast<int>(i) == fmt.timeIdx)
    {
      continue;
    }
    series->data[out].second.push_back(readNumeric(body + column.offset, column.code) * column.mult);
    ++out;
  }
}
