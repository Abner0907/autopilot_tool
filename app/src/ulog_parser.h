#pragma once

#include <cstdint>
#include <cstring>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "log_source.h"

// Minimal PX4 ULog (.ulg) file parser, ported from PlotJuggler's
// DataLoadULog plugin (plotjuggler_plugins/DataLoadULog/ulog_parser.{h,cpp})
// - same message layout, same two-pass approach (read FORMAT/PARAMETER/INFO
// definitions first, then walk the data section turning each subscribed
// topic into a Timeseries) - trimmed to just what's needed to plot logged
// fields: no on-disk streaming, no appended-data/hardfault handling beyond
// skipping it.
class ULogParser : public LogSource
{
public:
  // The shared types live in LogSource; keep the ULogParser::X spellings
  // working for existing call sites.
  using Parameter = LogSource::Parameter;
  using MessageLog = LogSource::MessageLog;
  using Timeseries = LogSource::Timeseries;

  struct DataStream
  {
    const char* _data;
    const size_t _length;
    size_t offset;

    DataStream(const char* data, size_t len) : _data(data), _length(len), offset(0) {}

    void read(char* dst, size_t len)
    {
      memcpy(dst, &_data[offset], len);
      offset += len;
    }

    operator bool() const { return offset < _length; }
  };

  enum FormatType
  {
    UINT8,
    UINT16,
    UINT32,
    UINT64,
    INT8,
    INT16,
    INT32,
    INT64,
    FLOAT,
    DOUBLE,
    BOOL,
    CHAR,
    OTHER
  };

  struct Field
  {
    FormatType type = UINT8;
    std::string field_name;
    std::string other_type_id;
    int array_size = 1;
  };

  struct Format
  {
    std::string name;
    std::vector<Field> fields;
    int timestamp_idx = -1;
  };

  struct Subscription
  {
    uint16_t msg_id = 0;
    uint8_t multi_id = 0;
    std::string message_name;
    const Format* format = nullptr;
  };

  // parseData=false skips decoding DATA messages into timeseries (the
  // most expensive part of a large log) - use it when only info()/logs()
  // are needed, e.g. the ULog Viewer's Info/Message Logs tabs.
  explicit ULogParser(DataStream& datastream, bool parseData = true);

  const std::map<std::string, Timeseries>& timeseries() const override { return _timeseries; }
  const std::vector<Parameter>& parameters() const override { return _parameters; }
  const std::map<std::string, std::string>& info() const override { return _info; }
  const std::map<std::string, std::vector<std::string>>& infoMultiple() const override { return _infoMultiple; }
  const std::vector<MessageLog>& logs() const override { return _messageLogs; }
  uint64_t recordedStartUsec() const override { return _headerTimestamp; }

private:
  bool readFileHeader(DataStream& ds);
  bool readFileDefinitions(DataStream& ds);
  bool readFormat(DataStream& ds, uint16_t msgSize);
  bool readFlagBits(DataStream& ds, uint16_t msgSize);
  bool readInfo(DataStream& ds, uint16_t msgSize);
  // INFO_MULTIPLE, from either section of the file: the definitions
  // section carries the ones written at startup, the data section the
  // ones written later (the post-flight perf dump). `message` is the
  // message body, without its header.
  void readInfoMultiple(const char* message, uint16_t msgSize);
  bool readParameter(DataStream& ds, uint16_t msgSize);

  void parseDataMessage(const Subscription& sub, const char* message);
  // Appends roll/pitch/yaw (degrees) derived from the topic's quaternion.
  void addEulerAngleData(Timeseries& ts);
  const char* parseSimpleDataMessage(Timeseries& ts, const Format& format, const char* message, size_t* index);
  Timeseries createTimeseries(const Format& format);

  std::vector<char> _readBuffer;
  size_t _dataSectionStart = 0;
  // The file header's timestamp: when logging started.
  uint64_t _headerTimestamp = 0;

  std::map<std::string, Format> _formats;
  std::map<std::string, std::string> _info;
  std::map<std::string, std::vector<std::string>> _infoMultiple;
  // Per key: whether its chunks are separate lines rather than pieces of
  // one - see readInfoMultiple().
  std::map<std::string, bool> _infoMultipleLineJoin;
  std::vector<Parameter> _parameters;
  std::map<uint16_t, Subscription> _subscriptions;
  std::map<std::string, Timeseries> _timeseries;
  std::set<std::string> _messageNamesWithMultiId;
  std::vector<MessageLog> _messageLogs;
};
