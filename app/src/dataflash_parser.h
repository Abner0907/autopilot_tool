#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "log_source.h"

// ArduPilot dataflash log (.bin/.BIN) parser.
//
// A dataflash log is a flat stream of packets, each introduced by the
// 0xA3 0x95 header and a one-byte message type. The log is
// self-describing: FMT packets (type 0x80) declare the name, on-disk
// length, format string and column labels of every other type, so the
// parser registers formats as it walks the file and decodes the packets
// that follow with them. FMTU packets add per-column unit/multiplier ids;
// the only one that changes decoding is the '#' unit, which marks a
// message's instance field (IMU, BARO, GPS, ESC, ... are logged as one
// type with an instance column) - those are split into separate
// "NAME[N]" timeseries, as MAVExplorer/pymavlink do.
//
// Field scaling follows pymavlink's FORMAT_TO_STRUCT: the format char
// itself carries the multiplier (c/C/e/E are hundredths, L is 1e-7
// degrees), so the values handed to the plots are already in the units the
// ArduPilot log documentation quotes. FMTU MultIds are metadata only and
// are deliberately not applied on top.
class DataflashParser : public LogSource
{
public:
  // parseData=false skips decoding data packets into timeseries - use it
  // when only info()/logs()/parameters() are needed.
  DataflashParser(const char* data, size_t length, bool parseData = true);

  // True if the buffer starts with a dataflash packet header.
  static bool looksLikeDataflash(const char* data, size_t length);

  const std::map<std::string, Timeseries>& timeseries() const override { return _timeseries; }
  const std::vector<Parameter>& parameters() const override { return _parameters; }
  const std::map<std::string, std::string>& info() const override { return _info; }
  const std::vector<MessageLog>& logs() const override { return _messageLogs; }

private:
  struct Column
  {
    std::string name;
    char code = 'B';
    size_t offset = 0;  // from the start of the packet body
    size_t size = 0;
    double mult = 1.0;  // implied by the format char (0.01, 1e-7, ...)
    bool numeric = false;
  };

  struct MsgFormat
  {
    std::string name;
    size_t length = 0;  // whole packet, including the 3-byte header
    std::vector<Column> columns;
    int timeIdx = -1;      // column holding TimeUS, or -1 if the type has none
    int instanceIdx = -1;  // column flagged '#' by FMTU, or -1
    bool plottable = false;
  };

  void registerFormat(const MsgFormat& fmt, const char* body);
  void applyUnitIds(const char* body, const MsgFormat& fmtuFormat);
  void readParameter(const char* body, const MsgFormat& fmt);
  void readMessageLog(const char* body, const MsgFormat& fmt);
  void readVersion(const char* body, const MsgFormat& fmt);
  void appendSample(uint8_t type, const MsgFormat& fmt, const char* body);

  // Bookkeeping for the Info tab.
  uint64_t _firstTimeUsec = 0;
  uint64_t _lastTimeUsec = 0;
  bool _haveTime = false;
  size_t _packetCount = 0;

  std::map<uint8_t, MsgFormat> _formats;
  // "type << 8 | instance" -> the timeseries it feeds, so the per-packet
  // path never rebuilds the topic name or re-searches the map by string.
  std::map<uint32_t, Timeseries*> _seriesByKey;

  std::map<std::string, Timeseries> _timeseries;
  std::vector<Parameter> _parameters;
  std::map<std::string, std::string> _info;
  std::vector<MessageLog> _messageLogs;
};
