#pragma once

#include <cstdint>
#include <cstring>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

// Minimal PX4 ULog (.ulg) file parser, ported from PlotJuggler's
// DataLoadULog plugin (plotjuggler_plugins/DataLoadULog/ulog_parser.{h,cpp})
// - same message layout, same two-pass approach (read FORMAT/PARAMETER/INFO
// definitions first, then walk the data section turning each subscribed
// topic into a Timeseries) - trimmed to just what's needed to plot logged
// fields: no on-disk streaming, no appended-data/hardfault handling beyond
// skipping it.
class ULogParser
{
public:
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

  struct Parameter
  {
    std::string name;
    std::string type;  // as logged: "float", "int32_t", ...
    double value = 0.0;
  };

  struct Subscription
  {
    uint16_t msg_id = 0;
    uint8_t multi_id = 0;
    std::string message_name;
    const Format* format = nullptr;
  };

  struct MessageLog
  {
    char level = 'I';
    uint64_t timestamp = 0;  // microseconds
    std::string message;
  };

  // One timeseries per subscribed topic instance (multi-instance topics get
  // a ".NN" suffix). All columns in `data` share the same `timestamps`
  // vector, indexed together - column j's k-th sample was logged at
  // timestamps[k].
  struct Timeseries
  {
    std::vector<uint64_t> timestamps;  // microseconds, absolute (as logged)
    std::vector<std::pair<std::string, std::vector<double>>> data;

    // Set when the topic carries a `q`/`q_d` quaternion (array_size 4), so
    // roll/pitch/yaw columns can be derived from it - see
    // addEulerAngleData(), ported from PlotJuggler's DataLoadULog. -1 when
    // the topic has no quaternion.
    int quatColumn = -1;   // flat index of the quaternion's first component
    int eulerColumn = -1;  // flat index of the derived roll column
  };

  // parseData=false skips decoding DATA messages into timeseries (the
  // most expensive part of a large log) - use it when only info()/logs()
  // are needed, e.g. the ULog Viewer's Info/Message Logs tabs.
  explicit ULogParser(DataStream& datastream, bool parseData = true);

  const std::map<std::string, Timeseries>& timeseries() const { return _timeseries; }
  const std::vector<Parameter>& parameters() const { return _parameters; }
  const std::map<std::string, std::string>& info() const { return _info; }
  const std::vector<MessageLog>& logs() const { return _messageLogs; }

private:
  bool readFileHeader(DataStream& ds);
  bool readFileDefinitions(DataStream& ds);
  bool readFormat(DataStream& ds, uint16_t msgSize);
  bool readFlagBits(DataStream& ds, uint16_t msgSize);
  bool readInfo(DataStream& ds, uint16_t msgSize);
  bool readParameter(DataStream& ds, uint16_t msgSize);

  void parseDataMessage(const Subscription& sub, const char* message);
  // Appends roll/pitch/yaw (degrees) derived from the topic's quaternion.
  void addEulerAngleData(Timeseries& ts);
  const char* parseSimpleDataMessage(Timeseries& ts, const Format& format, const char* message, size_t* index);
  Timeseries createTimeseries(const Format& format);

  std::vector<char> _readBuffer;
  size_t _dataSectionStart = 0;

  std::map<std::string, Format> _formats;
  std::map<std::string, std::string> _info;
  std::vector<Parameter> _parameters;
  std::map<uint16_t, Subscription> _subscriptions;
  std::map<std::string, Timeseries> _timeseries;
  std::set<std::string> _messageNamesWithMultiId;
  std::vector<MessageLog> _messageLogs;
};
