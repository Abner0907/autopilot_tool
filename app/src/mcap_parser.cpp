#include "mcap_parser.h"
#include "quaternion_euler.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>
#include <QtEndian>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <numeric>
#include <stdexcept>
#ifdef ATHENA_HAS_ZSTD
#include <zstd.h>
#endif
#ifdef ATHENA_HAS_LZ4
#include <lz4frame.h>
#endif

namespace
{
constexpr quint64 maxBlock = 256ULL << 20;
constexpr double missing = std::numeric_limits<double>::quiet_NaN();
const QByteArray magic("\x89MCAP0\r\n", 8);
enum Opcode
{
  Header = 1,
  Footer,
  Schema,
  Channel,
  Message,
  Chunk,
  DataEnd = 15
};

void check(bool ok, const char* error = "Truncated MCAP record.")
{
  if (!ok)
    throw std::runtime_error(error);
}

// A view into a record or decompressed chunk. Validate against the remaining
// bytes before narrowing an on-disk uint64 length to a QByteArray size.
struct Cursor
{
  const char* p;
  quint64 left;
  explicit Cursor(const QByteArray& data) : p(data.constData()), left(quint64(data.size())) {}
  const char* take(quint64 n)
  {
    check(n <= left);
    const char* start = p;
    p += n;
    left -= n;
    return start;
  }
  template <typename T> T get() { return qFromLittleEndian<T>(take(sizeof(T))); }
  QByteArray bytes(quint64 n) { return QByteArray::fromRawData(take(n), int(n)); }
  QString string()
  {
    const auto n = get<quint32>();
    check(n <= 65536, "Oversized MCAP string.");
    return QString::fromUtf8(take(n), int(n));
  }
};

QByteArray read(QFile& file, quint64 n)
{
  check(n <= maxBlock, "MCAP record exceeds 256 MiB.");
  const auto data = file.read(qint64(n));
  check(quint64(data.size()) == n);
  return data;
}

struct Record
{
  int op;
  quint64 size;
};
// Only an unfinished final record can be skipped. Do not resynchronise
// past damaged records or suppress decompression / checksum failures.
Record next(QFile& file, qint64 end, bool allowTail = false)
{
  if (allowTail && end - file.pos() < 9)
    return {-1, 0};
  check(end - file.pos() >= 9);
  const auto header = read(file, 9);
  Cursor c(header);
  Record r{c.get<quint8>(), c.get<quint64>()};
  if (allowTail && r.size > quint64(end - file.pos()))
    return {-1, 0};
  check(r.size <= quint64(end - file.pos()));
  return r;
}

quint64 openFile(QFile& file, bool* incomplete = nullptr)
{
  check(file.open(QIODevice::ReadOnly), "Cannot open MCAP.");
  check(file.size() >= 45 && read(file, 8) == magic, "Invalid MCAP header.");
  check(file.seek(file.size() - 37));
  const auto footer = read(file, 37);
  Cursor c(footer);
  const bool complete = c.get<quint8>() == Footer && c.get<quint64>() == 20 && footer.endsWith(magic);
  check(complete || incomplete, "Incomplete MCAP footer. Check that recording has finished.");
  if (incomplete)
    *incomplete = !complete;
  check(file.seek(8));
  return complete ? c.get<quint64>() : 0;
}

quint32 crc32(const QByteArray& data)
{
  static const auto table = []
  {
    std::array<quint32, 256> t{};
    for (quint32 i = 0; i < t.size(); ++i)
    {
      quint32 v = i;
      for (int j = 0; j < 8; ++j)
        v = (v >> 1) ^ ((v & 1) ? 0xedb88320U : 0U);
      t[i] = v;
    }
    return t;
  }();
  quint32 v = 0xffffffffU;
  for (unsigned char byte : data)
    v = table[(v ^ byte) & 255] ^ (v >> 8);
  return ~v;
}

QByteArray decompress(const QString& codec, const QByteArray& data, int size)
{
  if (codec.isEmpty())
  {
    check(data.size() == size, "Invalid uncompressed chunk size.");
    return data;
  }
#ifdef ATHENA_HAS_ZSTD
  if (codec == "zstd")
  {
    QByteArray out(size, Qt::Uninitialized);
    check(ZSTD_decompress(out.data(), size, data.constData(), data.size()) == size_t(size), "Invalid Zstd chunk.");
    return out;
  }
#endif
#ifdef ATHENA_HAS_LZ4
  if (codec == "lz4")
  {
    LZ4F_dctx* ctx = nullptr;
    check(!LZ4F_isError(LZ4F_createDecompressionContext(&ctx, LZ4F_VERSION)), "Cannot initialise LZ4.");
    std::unique_ptr<LZ4F_dctx, decltype(&LZ4F_freeDecompressionContext)> guard(ctx, LZ4F_freeDecompressionContext);
    QByteArray out(size, Qt::Uninitialized);
    size_t pos = 0, used = 0;
    for (;;)
    {
      size_t src = data.size() - pos, dst = size - used;
      const size_t hint = LZ4F_decompress(ctx, out.data() + used, &dst, data.constData() + pos, &src, nullptr);
      check(!LZ4F_isError(hint) && (src || dst), "Invalid LZ4 chunk.");
      pos += src;
      used += dst;
      if (!hint)
        break;
    }
    check(used == size_t(size) && pos == size_t(data.size()), "Invalid LZ4 chunk length.");
    return out;
  }
#endif
  throw std::runtime_error("This build cannot decode MCAP compression: " + codec.toStdString());
}

// Uncompressed chunks borrow block storage. The caller keeps block alive
// until its last use of the view, or detaches it for the playback cache.
QByteArray unpackChunk(const QByteArray& block)
{
  Cursor c(block);
  c.take(16);
  const auto size = c.get<quint64>();
  check(size <= maxBlock, "Decompressed chunk exceeds 256 MiB.");
  const auto crc = c.get<quint32>();
  const auto codec = c.string();
  const auto length = c.get<quint64>();
  check(length == c.left, "Invalid MCAP chunk length.");
  const auto raw = decompress(codec, c.bytes(length), int(size));
  check(!crc || crc == crc32(raw), "MCAP chunk checksum mismatch.");
  return raw;
}

struct ChannelInfo
{
  quint16 schema;
  QString topic, encoding;
};
ChannelInfo channel(Cursor& c)
{
  ChannelInfo ch{c.get<quint16>(), c.string(), c.string()};
  check(!ch.topic.isEmpty() && !ch.topic.contains(QChar::Null), "Invalid MCAP topic name.");
  return ch;
}

// Keep sparse fields aligned with the topic's timestamps. Bound both array
// expansion and total table size, including padding for late-appearing keys.
struct Topic
{
  LogSource::Timeseries& series;
  size_t& remainingCells;
  struct Column
  {
    size_t index;
    bool derived;
  };
  std::map<QString, Column> columns;
  const bool frontendStats;
  quint64 previous = 0;
  bool limited = false;

  Topic(LogSource::Timeseries& data, size_t& budget, const QString& topic)
      : series(data), remainingCells(budget), frontendStats(topic == "/slam/frontend_stats") {}
  void consumeCells(size_t count)
  {
    check(count <= remainingCells, "Too much numeric data. Select fewer MCAP topics.");
    remainingCells -= count;
  }
  void value(const QString& name, double v, bool derived = false)
  {
    auto it = columns.find(name);
    if (it == columns.end())
    {
      if (columns.size() >= 512 || name.size() > 1024)
      {
        limited = true;
        return;
      }
      consumeCells(series.timestamps.size());
      it = columns.emplace(name, Column{series.data.size(), derived}).first;
      series.data.emplace_back(name.toStdString(), std::vector<double>(series.timestamps.size(), missing));
    }
    auto& column = it->second;
    auto& values = series.data[column.index].second;
    // Never mix a recorded field with a derived one, even if it appears late.
    if (column.derived != derived)
    {
      if (derived)
        return;
      column.derived = false;
      std::fill(values.begin(), values.end(), missing);
    }
    values.back() = v;
  }
  void euler(const QString& path, double w, double x, double y, double z)
  {
    const double norm2 = w * w + x * x + y * y + z * z;
    if (!std::isfinite(norm2) || norm2 == 0)
      return; // append() leaves a gap for missing or invalid samples.
    const auto rpy = attitude::quaternionToEulerDegrees(w, x, y, z);
    const auto prefix = path + "_euler/";
    value(prefix + "roll_deg", rpy.roll, true);
    value(prefix + "pitch_deg", rpy.pitch, true);
    value(prefix + "yaw_deg", rpy.yaw, true);
  }
  void flatten(const QString& path, const QJsonValue& v, int depth = 0)
  {
    if (depth > 16 || path.size() > 1024)
    {
      limited = true;
      return;
    }
    if (v.isDouble() || v.isBool())
      value(path, v.isBool() ? double(v.toBool()) : v.toDouble());
    else if (v.isObject())
    {
      const auto obj = v.toObject();
      for (auto it = obj.begin(); it != obj.end(); ++it)
      {
        QString key = it.key();
        key.replace("~", "~0").replace("/", "~1").replace("[", "~2");
        if (depth == 0 && key == "_mcap")
          key = "~3_mcap";
        flatten(path + "/" + key, it.value(), depth + 1);
      }
      if (obj.contains("w"))
      {
        const auto name = path.section('/', -1);
        if (path.isEmpty() || name == "orientation" || name == "rotation" ||
            name == "quaternion" || name == "quat" || name == "q" || name == "q_d")
          euler(path.isEmpty() ? QStringLiteral("/quaternion") : path,
                obj.value("w").toDouble(missing), obj.value("x").toDouble(missing),
                obj.value("y").toDouble(missing), obj.value("z").toDouble(missing));
      }
    }
    else if (v.isArray())
    {
      const auto array = v.toArray();
      if (array.size() > 64)
      {
        limited = true;
        return;
      }
      for (int i = 0; i < array.size(); ++i)
        flatten(path + "[" + QString::number(i) + "]", array.at(i), depth + 1);
      if (array.size() == 4)
      {
        // Octopus FrontendStats writes q_W_B in XYZW order, unlike PX4 q/q_d.
        const auto name = path.section('/', -1);
        const bool xyzw = (frontendStats && path == "/vio/q") || name.endsWith("_xyzw");
        if (xyzw || name.endsWith("_wxyz") || name == "q" || name == "q_d")
        {
          const int i = xyzw ? 0 : 1;
          euler(path, array.at(xyzw ? 3 : 0).toDouble(missing), array.at(i).toDouble(missing),
                array.at(i + 1).toDouble(missing), array.at(i + 2).toDouble(missing));
        }
      }
    }
  }
  // Octopus embeds the frame counters in the last annotation's HUD.
  // Read just the small text suffix, not thousands of point coordinates.
  void stereoHud(const QByteArray& payload, int pair)
  {
    const auto tail = payload.right(4096);
    const auto start = tail.lastIndexOf("\"texts\"");
    if (start < 0)
      return;
    const auto texts = QJsonDocument::fromJson("{" + tail.mid(start)).object().value("texts").toArray();
    static const QRegularExpression pattern(
        R"(^S([01]) CSI([0-3])<->CSI([0-3]) \| M=(\d+) T=(\d+)/(\d+)(?: E=(-?\d+(?:\.\d+)?)deg)?( CAL-SHIFT)?$)");
    for (const auto& text : texts)
    {
      const auto m = pattern.match(text.toObject().value("text").toString());
      if (!m.hasMatch() || m.captured(1).toInt() != pair ||
          m.captured(2).toInt() != pair * 2 || m.captured(3).toInt() != pair * 2 + 1)
        continue;
      value("/stereo/matches", m.captured(4).toDouble());
      value("/stereo/temporal_left", m.captured(5).toDouble());
      value("/stereo/temporal_right", m.captured(6).toDouble());
      if (!m.captured(7).isEmpty() && m.captured(7).toDouble() >= 0)
        value("/stereo/epip_deg", m.captured(7).toDouble());
      value("/stereo/cal_shift", !m.captured(8).isEmpty());
      return;
    }
  }
  // Avoid doubling the capacity of dozens of large columns at the same time.
  template <typename T> static void appendCell(std::vector<T>& column, T value)
  {
    if (column.size() == column.capacity() && column.size() >= 65536)
      column.reserve(column.size() + column.size() / 4);
    column.push_back(value);
  }
  void append(quint64 ns, quint32 sequence)
  {
    consumeCells(1 + series.data.size());
    appendCell(series.timestamps, uint64_t(ns / 1000));
    for (auto& column : series.data)
      appendCell(column.second, missing);
    value("/_mcap/sequence", sequence);
    value("/_mcap/dt_ms", series.timestamps.size() == 1
                              ? missing
                              : (ns >= previous ? double(ns - previous) : -double(previous - ns)) / 1e6);
    previous = ns;
  }
  void sortRows()
  {
    auto& times = series.timestamps;
    if (std::is_sorted(times.begin(), times.end()))
      return;
    std::vector<size_t> order(times.size());
    std::iota(order.begin(), order.end(), size_t(0));
    std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) { return times[a] < times[b]; });
    auto reorder = [&](auto& values)
    {
      auto copy = values;
      for (size_t i = 0; i < order.size(); ++i)
        values[i] = copy[order[i]];
    };
    reorder(times);
    for (auto& col : series.data)
      reorder(col.second);
  }
};
} // namespace

bool McapParser::matches(const QByteArray& prefix)
{
  return prefix.startsWith(magic);
}

QByteArray McapParser::decodeChunk(const QByteArray& block)
{
  auto raw = unpackChunk(block);
  raw.detach(); // An uncompressed view must not outlive the caller's block.
  return raw;
}

QMap<QString, QString> McapParser::catalog(const QString& path, bool* incomplete)
{
  QFile file(path);
  const auto start = openFile(file, incomplete);
  const bool prefix = incomplete && *incomplete;
  // Octopus declares channels before the first chunk. Bound this synchronous
  // probe and defer the full scan to the cancellable import worker.
  const auto end = prefix ? file.size() : file.size() - 37;
  if (!prefix && (!start || start >= quint64(end) || !file.seek(qint64(start))))
    return {};
  QMap<QString, QString> result;
  while (file.pos() < end)
  {
    const auto r = next(file, end, prefix);
    if (prefix && (r.op != Header && r.op != Schema && r.op != Channel))
      break;
    if (prefix && quint64(file.pos()) + r.size > (4ULL << 20))
      break;
    if (r.op != Channel)
    {
      check(file.seek(file.pos() + qint64(r.size)));
      continue;
    }
    const auto data = read(file, r.size);
    Cursor c(data);
    c.get<quint16>();
    const auto ch = channel(c);
    result.insert(ch.topic, ch.encoding);
    check(result.size() <= 4096, "MCAP topic list exceeds 4096 entries.");
  }
  return result;
}

McapParser::McapParser(const QString& path, const Options& options, const Progress& progress)
{
  _continuity.settings = options.continuity;
  QFile file(path);
  openFile(file, options.allowIncomplete ? &_incomplete : nullptr);
  const qint64 end = file.size() - (_incomplete ? 0 : 37);
  qint64 ignoredTail = 0;
  std::map<quint16, QString> schemas;
  std::map<quint16, ChannelInfo> channels;
  std::map<QString, Topic> topics;
  size_t remainingCells = options.maxNumericCells;
  size_t messages = 0, invalid = 0, fallback = 0;
  size_t frameCount = 0;
  auto record = [&](int op, const QByteArray& data, qint64 fileOffset, quint32 chunkBytes, quint32 offset)
  {
    Cursor c(data);
    if (op == Header)
    {
      _info["MCAP profile"] = c.string().toStdString();
      _info["MCAP writer"] = c.string().toStdString();
      return;
    }
    if (op != Schema && op != Channel && op != Message)
      return;
    const auto id = c.get<quint16>();
    if (op == Schema)
    {
      schemas[id] = c.string();
      return;
    }
    if (op == Channel)
    {
      channels[id] = channel(c);
      _continuity.channel(channels[id].topic);
      return;
    }
    const auto it = channels.find(id);
    check(it != channels.end(), "Message references an unknown MCAP channel.");
    const auto& ch = it->second;
    const auto seq = c.get<quint32>();
    const auto log = c.get<quint64>();
    const auto publish = c.get<quint64>();
    const auto time = options.useLogTime || !publish ? log : publish;
    const auto& schema = schemas[ch.schema];
    if (!options.continuityOnly && options.indexImages && ch.encoding == "json" && schema == "foxglove.CompressedImage")
    {
      check(++frameCount <= 4000000, "Too many images. Disable camera playback on import.");
      _cameras[ch.topic].push_back({time / 1000, seq, fileOffset, chunkBytes, offset + 22, quint32(c.left)});
    }
    const bool selected = !options.continuityOnly &&
                          (options.topics.isEmpty() || options.topics.contains(ch.topic));
    const bool json = ch.encoding == "json" && schema != "foxglove.ImageAnnotations";
    QJsonDocument doc;
    QByteArray payload;
    if (json && (selected || _continuity.observes(ch.topic)))
    {
      payload = c.bytes(c.left);
      // Octopus stores a base64 image as the final JSON member. Avoid
      // converting megabytes of pixels to a QString just to discard it.
      if (schema == "foxglove.CompressedImage" && payload.endsWith("\"}"))
      {
        const int pos = payload.left(4096).indexOf(",\"data\":\"");
        if (pos > 0 && payload.indexOf('"', pos + 9) == payload.size() - 2)
          payload = payload.left(pos) + '}';
      }
      if (payload.size() <= 8 * 1024 * 1024)
        doc = QJsonDocument::fromJson(payload);
    }
    // Inspect even unchecked streams, before sortRows() changes file order.
    _continuity.message(ch.topic, log, seq, doc);
    if (options.continuityOnly)
    {
      ++messages;
      return;
    }
    if (!selected)
      return;
    auto entry = topics.find(ch.topic);
    if (entry == topics.end())
    {
      check(topics.size() < 4096, "Too many topics. Select fewer MCAP topics.");
      entry = topics.try_emplace(ch.topic, _series[ch.topic.toStdString()], remainingCells, ch.topic).first;
    }
    auto& topic = entry->second;
    topic.append(time, seq);
    ++messages;
    if (!options.useLogTime && !publish)
      ++fallback;
    if (ch.encoding == "json" && schema == "foxglove.ImageAnnotations" &&
        (ch.topic == "/stereo0/annotations" || ch.topic == "/stereo1/annotations"))
    {
      topic.stereoHud(c.bytes(c.left), ch.topic == "/stereo0/annotations" ? 0 : 1);
      return;
    }
    if (!json)
    {
      _info["Timing only: " + ch.topic.toStdString()] = (ch.encoding + " " + schema).toStdString();
      return;
    }
    if (payload.size() > 8 * 1024 * 1024)
    {
      topic.limited = true;
      return;
    }
    if (doc.isObject())
      topic.flatten({}, doc.object());
    else if (doc.isArray())
      topic.flatten("/value", doc.array());
    else
    {
      // Qt 5 accepts only arrays and objects as document roots. JSON
      // scalar topics are legal, so parse a single wrapped value too.
      const auto scalar = QJsonDocument::fromJson('[' + payload + ']').array();
      if (scalar.size() == 1)
        topic.flatten("/value", scalar.first());
      else
        ++invalid;
    }
  };

  bool finished = false;
  auto update = [&]
  {
    if (progress && !progress(int(99.0 * file.pos() / end)))
      throw std::runtime_error("MCAP loading cancelled.");
  };
  while (file.pos() < end)
  {
    update();
    const bool first = file.pos() == 8;
    const auto begin = file.pos();
    const auto r = next(file, end, _incomplete);
    if (r.op == -1)
    {
      ignoredTail = end - begin;
      break;
    }
    check(!first || r.op == Header, "Missing MCAP header record.");
    if (r.op == DataEnd)
    {
      check(r.size == 4, "Invalid MCAP DataEnd.");
      finished = true;
      break;
    }
    const auto fileOffset = file.pos();
    if (r.op == Chunk)
    {
      const auto block = read(file, r.size);
      const auto raw = unpackChunk(block);
      Cursor inner(raw);
      int count = 0;
      while (inner.left)
      {
        if ((++count % 256) == 0)
          update();
        const auto op = inner.get<quint8>();
        const auto n = inner.get<quint64>();
        check(op != Chunk, "Nested MCAP chunk.");
        const quint32 offset = quint32(inner.p - raw.constData());
        record(op, inner.bytes(n), fileOffset, quint32(r.size), offset);
      }
    }
    else if (r.op == Header || r.op == Schema || r.op == Channel || r.op == Message)
      record(r.op, read(file, r.size), fileOffset, 0, 0);
    else
      check(file.seek(file.pos() + qint64(r.size)));
  }
  check(finished || _incomplete, "Missing MCAP DataEnd.");
  if (_incomplete)
  {
    _info["MCAP recovery"] = "Incomplete file. Read-only scan of complete records. Recording may end early.";
    _info["MCAP skipped tail bytes"] = std::to_string(ignoredTail);
    _info["MCAP DataEnd"] = finished ? "Present" : "Missing";
  }
  check(messages != 0, options.continuityOnly ? "No MCAP messages found in the recording."
                                             : "No MCAP messages found in the selected topics.");
  _continuity.finish();
  for (auto& item : topics)
  {
    update();
    item.second.sortRows();
    if (item.second.limited)
      _info["Partial: " + item.first.toStdString()] = "Array, nesting, field or payload size limit reached";
  }
  for (auto& camera : _cameras)
  {
    update();
    auto& frames = camera.second;
    std::stable_sort(frames.begin(), frames.end(), [](const Frame& a, const Frame& b) { return a.usec < b.usec; });
  }
  _info["MCAP indexed images"] = std::to_string(frameCount);
  _info["MCAP clock"] = options.useLogTime || options.continuityOnly ? "Log time" : "Publish time (log time if zero)";
  _info["MCAP clock fallbacks"] = std::to_string(fallback);
  _info["MCAP messages"] = std::to_string(messages);
  _info["MCAP invalid JSON messages"] = std::to_string(invalid);
}

const McapParser::Frame* McapParser::nearest(const Frames& frames, quint64 usec, quint64 toleranceUs)
{
  auto it = std::lower_bound(frames.begin(), frames.end(), usec,
                             [](const Frame& f, quint64 t) { return f.usec < t; });
  if (it != frames.begin() && (it == frames.end() || usec - (it - 1)->usec <= it->usec - usec))
    --it;
  if (it == frames.end())
    return nullptr;
  const auto distance = it->usec >= usec ? it->usec - usec : usec - it->usec;
  return distance <= toleranceUs ? &*it : nullptr;
}

McapImageReader::McapImageReader(const QString& path) : _file(path)
{
  // Image offsets come from the parser, including its recovered frame index.
  // The footer is irrelevant to a bounded read of one of those frames.
  bool incomplete = false;
  openFile(_file, &incomplete);
}

QByteArray McapImageReader::imageBytes(const McapParser::Frame& frame)
{
  check(frame.payloadBytes <= 32 * 1024 * 1024, "Image payload exceeds 32 MiB.");
  QByteArray payload;
  if (frame.chunkBytes)
  {
    auto* cached = _chunks.object(frame.fileOffset);
    QByteArray raw;
    if (cached)
      raw = *cached;
    else
    {
      check(_file.seek(frame.fileOffset));
      const auto block = read(_file, frame.chunkBytes);
      raw = McapParser::decodeChunk(block);
      if (raw.size() <= _chunks.maxCost())
        _chunks.insert(frame.fileOffset, new QByteArray(raw), int(raw.size()));
    }
    check(quint64(frame.payloadOffset) + frame.payloadBytes <= quint64(raw.size()));
    payload = raw.mid(int(frame.payloadOffset), int(frame.payloadBytes));
  }
  else
  {
    check(_file.seek(frame.fileOffset + frame.payloadOffset));
    payload = read(_file, frame.payloadBytes);
  }
  const auto encoded = QJsonDocument::fromJson(payload).object().value("data").toString().toLatin1();
  check(!encoded.isEmpty(), "Missing camera data.");
  const auto image = QByteArray::fromBase64(encoded, QByteArray::AbortOnBase64DecodingErrors);
  check(!image.isEmpty(), "Invalid image data.");
  return image;
}
