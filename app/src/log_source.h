#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

// Read-only view over a parsed flight log.
//
// The viewer only ever needs four things out of a log - the timeseries to
// plot, the logged parameters, the file's info properties and its textual
// messages - so the supported formats expose exactly that:
//   - MCAP (.mcap)                   -> McapParser
//   - PX4 ULog (.ulg)                  -> ULogParser
//   - ArduPilot dataflash (.bin/.BIN)  -> DataflashParser
class LogSource
{
public:
  struct Parameter
  {
    std::string name;
    std::string type;  // as logged: "float", "int32_t", ...
    double value = 0.0;
  };

  struct MessageLog
  {
    char level = 'I';
    uint64_t timestamp = 0;  // microseconds
    std::string message;

    static const char* levelName(char level)
    {
      switch (level)
      {
        case '0': return "EMERGENCY";
        case '1': return "ALERT";
        case '2': return "CRITICAL";
        case '3':
        case 'E': return "ERROR";
        case '4':
        case 'W': return "WARNING";
        case '5': return "NOTICE";
        case '6':
        case 'I': return "INFO";
        case '7': return "DEBUG";
        default: return "UNKNOWN";
      }
    }
  };

  // One timeseries per logged topic instance (multi-instance topics get a
  // ".NN" suffix in ULog, an "[N]" suffix in dataflash logs). All columns
  // in `data` share the same `timestamps` vector, indexed together -
  // column j's k-th sample was logged at timestamps[k]. Field names carry
  // a leading '/', so a curve is identified by "<topic>/<field>".
  struct Timeseries
  {
    std::vector<uint64_t> timestamps;  // microseconds, absolute (as logged)
    std::vector<std::pair<std::string, std::vector<double>>> data;

    // Set when the topic carries a `q`/`q_d` quaternion (array_size 4), so
    // roll/pitch/yaw columns can be derived from it - see ULogParser's
    // addEulerAngleData(). -1 when the topic has no quaternion.
    int quatColumn = -1;   // flat index of the quaternion's first component
    int eulerColumn = -1;  // flat index of the derived roll column
  };

  virtual ~LogSource() = default;

  virtual const std::map<std::string, Timeseries>& timeseries() const = 0;
  virtual const std::vector<Parameter>& parameters() const = 0;
  virtual const std::map<std::string, std::string>& info() const = 0;
  virtual const std::vector<MessageLog>& logs() const = 0;

  // When logging started, on the same clock as the timestamps
  // (microseconds), for a format that records it - a ULog file header does.
  // 0 when the format does not.
  //
  // This, not the earliest sample, is where a log begins: PX4 writes each
  // message's last value, with its original timestamp, the moment it
  // subscribes, and some are stamped 0 because they were never set. So a
  // log started 20 minutes after boot still has samples from 0 s on.
  virtual uint64_t recordedStartUsec() const { return 0; }

  // ULog INFO_MULTIPLE ('M') records: information too long for one
  // message, written across several of them - the boot console output,
  // the pre- and post-flight `perf top` dumps, the hardware description.
  // One key can carry several such values (PX4 logs `perf_top_preflight`
  // once per run), so each maps to a list, each entry already
  // reassembled from its continuation messages.
  //
  // Not every format has them - a dataflash or telemetry log has none -
  // so this is answered with an empty map rather than left abstract.
  virtual const std::map<std::string, std::vector<std::string>>& infoMultiple() const
  {
    static const std::map<std::string, std::vector<std::string>> none;
    return none;
  }
};
