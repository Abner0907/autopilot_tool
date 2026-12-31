#pragma once

#include "log_source.h"
#include "mcap_continuity.h"

#include <QByteArray>
#include <QMap>
#include <QSet>
#include <QString>
#include <functional>
#include <QCache>
#include <QFile>

// MCAP v0 data records, including logs without a summary or message index.
// All retained columns are numeric. Image payloads are never kept in the log.
class McapParser final : public LogSource
{
public:
  // A direct payload range or a range inside an uncompressed chunk.
  // Both clocks use exactly the same origin and units as Timeseries.
  struct Frame
  {
    quint64 usec;
    quint32 sequence;
    qint64 fileOffset;
    quint32 chunkBytes;
    quint32 payloadOffset;
    quint32 payloadBytes;
  };
  using Frames = std::vector<Frame>;
  using Cameras = std::map<QString, Frames>;
  const continuity::Report& continuityReport() const { return _continuity; }
  const Cameras& cameras() const { return _cameras; }
  static const Frame* nearest(const Frames& frames, quint64 usec, quint64 toleranceUs = 50000);

  struct Options
  {
    QSet<QString> topics; // empty = all, including late channel definitions
    bool useLogTime = false;
    bool indexImages = true; // independent of the numeric topic selection
    continuity::Settings continuity;
    bool allowIncomplete = false; // Log Viewer only. Calibration and batch jobs stay strict.
    bool continuityOnly = false; // Scan all log timestamps and sensor timing, without plot columns or playback indexes.
    size_t maxNumericCells = 64'000'000; // Includes timestamps and padding for sparse fields.
  };
  using Progress = std::function<bool(int)>; // false cancels the load
  static bool matches(const QByteArray& prefix);
  // Decode a complete MCAP Chunk payload and validate its declared size and CRC.
  static QByteArray decodeChunk(const QByteArray& block);
  static QMap<QString, QString> catalog(const QString& path, bool* incomplete = nullptr);
  bool incomplete() const { return _incomplete; }
  explicit McapParser(const QString& path, const Options& options, const Progress& progress = {});

  const std::map<std::string, Timeseries>& timeseries() const override { return _series; }
  const std::map<std::string, std::string>& info() const override { return _info; }
  const std::vector<Parameter>& parameters() const override { return _parameters; }
  const std::vector<MessageLog>& logs() const override { return _logs; }

private:
  bool _incomplete = false;
  continuity::Report _continuity;
  Cameras _cameras;
  std::map<std::string, Timeseries> _series;
  std::map<std::string, std::string> _info;
  std::vector<Parameter> _parameters;
  std::vector<MessageLog> _logs;
};

// Construct and use on a single decoder thread, independently of the
// lifetime of the parser. Only the last few decompressed chunks are kept.
class McapImageReader
{
public:
  explicit McapImageReader(const QString& path);
  QByteArray imageBytes(const McapParser::Frame& frame);

private:
  QFile _file;
  QCache<qint64, QByteArray> _chunks{32 * 1024 * 1024};
};
