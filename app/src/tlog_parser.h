#pragma once

#include "log_source.h"

#include <cstddef>
#include <map>
#include <string>
#include <vector>

// QGroundControl telemetry log (.tlog), read as a LogSource so the viewer
// plots, the Trajectory map and the Replay tab work on one exactly as they
// do on a ULog or a dataflash log.
//
// The format is MAVLink on the wire with an 8-byte big-endian microsecond
// UNIX timestamp in front of every message:
//
//   [ 8-byte timestamp ][ MAVLink message ][ 8-byte timestamp ][ ... ]
//
// There is no schema in the file: what a message contains comes from the
// MAVLink dialect's own field tables (MAVLINK_USE_MESSAGE_INFO), which is
// what lets every message type turn into a topic without a line of code
// per message. A message becomes one topic named after it, and each of its
// numeric fields one column - "ATTITUDE/roll", "GLOBAL_POSITION_INT/lat" -
// so curves are named the way the MAVLink Inspector names them.
//
// Two message types are also lifted out into the places the viewer expects
// them: PARAM_VALUE into the parameter table, STATUSTEXT into the messages
// table.
class TlogParser : public LogSource
{
public:
  // Throws std::runtime_error when nothing in the buffer parses as a
  // timestamped MAVLink stream.
  TlogParser(const char* data, size_t size);

  // True when the buffer starts with a plausible timestamp followed by a
  // MAVLink start byte. Telemetry logs have no magic number of their own,
  // so this is the only way to tell one from any other binary.
  static bool looksLikeTlog(const char* data, size_t size);

  const std::map<std::string, Timeseries>& timeseries() const override { return _timeseries; }
  const std::vector<Parameter>& parameters() const override { return _parameters; }
  const std::map<std::string, std::string>& info() const override { return _info; }
  const std::vector<MessageLog>& logs() const override { return _logs; }

private:
  std::map<std::string, Timeseries> _timeseries;
  std::vector<Parameter> _parameters;
  std::map<std::string, std::string> _info;
  std::vector<MessageLog> _logs;
};
