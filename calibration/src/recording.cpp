#include "native.h"
#include "mcap_parser.h"
#include <QtEndian>
#include <cstring>
#include <opencv2/imgcodecs.hpp>
namespace native
{
namespace
{
template <class T> T le(const char* p)
{
  return qFromLittleEndian<T>(reinterpret_cast<const uchar*>(p));
}
bool vector3(const J& j, const string& key, const string& alt, Eigen::Vector3d& v)
{
  if (j.contains(key))
  {
    auto& a = j.at(key);
    if (!a.is_array() || a.size() != 3)
      return false;
    for (int i = 0; i < 3; ++i)
      v[i] = a.at(i).get<double>();
  }
  else if (j.contains(alt))
  {
    auto& a = j.at(alt);
    v << a.at("x").get<double>(), a.at("y").get<double>(), a.at("z").get<double>();
  }
  else
    return false;
  return v.allFinite();
}
Ns integer(const J& j, const char* key, Ns fallback = -1)
{
  auto it = j.find(key);
  return it != j.end() && it->is_number_integer() ? it->get<Ns>() : fallback;
}
} // namespace
Recording::Recording(const J& q, bool metadata)
    : path(str(q, "mcap")), imuTopic(str(q, "topic", "/imu/data")), ids(q.value("cameras", vector<int>{}))
{
  if (metadata)
    ids.clear();
  clock = CaptureClock(path, true);
  dma = clock.find("dma-v1-") == 0;
  trigger = clock.find("fsync-v1-") == 0;
  restricted = clock.find("/stereo-only") != string::npos;
  tolerance = trigger ? 0 : Ns(q.value("tolerance", 10.) * 1e6);
  if (dma)
    tolerance = std::min<Ns>(4000000, tolerance);
  require(tolerance >= 0, "Invalid tolerance");
  frames.resize(ids.size());
  std::map<string, int> cameras;
  for (int i = 0; i < int(ids.size()); i++)
    require(ids[i] >= 0 && cameras.emplace(topic(ids[i]), i).second, "Select distinct cameras");
  QFile f(qt(path));
  require(f.open(QIODevice::ReadOnly) && f.size() >= 45, "Cannot open MCAP");
  require(f.seek(f.size() - 37), "Invalid MCAP");
  auto footer = f.read(37);
  require(footer.size() == 37 && footer.at(0) == char(2) && le<quint64>(footer.data() + 1) == 20 &&
              footer.endsWith(QByteArray("\x89MCAP0\r\n", 8)),
          "Incomplete MCAP footer");
  std::map<int, string> names;
  auto process = [&](int type, const char* p, int size, qint64 offset,
                     qint64 chunkOffset = 0, int chunkBytes = 0)
  {
    if (type == 4)
    {
      require(size >= 8 && le<quint32>(p + 4) <= unsigned(size - 8), "Bad channel");
      names[le<quint16>(p)] = string(p + 8, le<quint32>(p + 4));
      return;
    }
    if (type != 5)
      return;
    require(size >= 22, "Truncated message");
    auto name = names.at(le<quint16>(p));
    Ns t = le<qint64>(p + 14);
    if (!t)
      t = le<qint64>(p + 6);
    require(t >= 0, "Invalid MCAP time");
    start = std::min(start, t);
    end = std::max(end, t);
    ++topics[name];
    if (metadata)
      return;
    p += 22;
    size -= 22;
    offset += 22;
    if (cameras.count(name))
    {
      auto& stream = frames[cameras[name]];
      Image frame{t, 0, -1, offset, size, chunkOffset, chunkBytes};
      if (dma || trigger)
      {
        constexpr char key[] = ",\"data\":";
        const char* last = std::search(p, p + size, key, key + 8);
        string header(p, last);
        if (last != p + size)
          header += '}';
        auto obj = J::parse(header);
        if (dma)
        {
          frame.edge = integer(obj, "dma_fsync_ns");
          frame.seq = integer(obj, "dma_fsync_seq");
          require(!integer(obj, "pulse_id", 0) && !integer(obj, "trigger_ns", 0) &&
                      integer(obj, "dma_done_ns") == t && frame.edge > 0 && frame.edge < t &&
                      frame.seq >= 0 && name == "/" + str(obj, "frame_id") + "/image",
                  "Invalid DMA frame identity or clock");
        }
        else
        {
          frame.edge = integer(obj, "trigger_ns");
          frame.seq = integer(obj, "pulse_id");
          require(frame.seq > 0 && frame.edge == t && integer(obj, "dma_done_ns") > t, "Invalid trigger");
        }
        require(integer(obj, "mono_ns") == t &&
                    (stream.empty() || (t > stream.back().stamp && frame.edge > stream.back().edge)),
                "Non-monotonic frame or clock mismatch");
      }
      stream.push_back(frame);
    }
    else if (name == imuTopic)
    {
      auto obj = J::parse(p, p + size);
      Sample s{};
      s.seq = integer(obj, "seq");
      s.m.stamp = integer(obj, "mono_ns", t);
      if (!obj.contains("gyro_rads"))
      {
        s.seq = -1;
        s.m.stamp = t;
      }
      if (s.m.stamp <= 0)
        s.m.stamp = t;
      s.fsync = obj.value("fsync", false) ? integer(obj, "fsync_seq") : -1;
      s.paired = obj.value("fsync_paired", false) && obj.value("fsync", false);
      s.pulse = integer(obj, "pulse_id16");
      if ((dma || trigger) && imuTopic == "/imu/data" &&
          (integer(obj, "mono_ns") != t || s.seq < 0 || (!samples.empty() && samples.back().m.stamp >= t) ||
           (obj.value("fsync", false) && s.fsync < 0)))
        issue = "Invalid IMU sequence, FSYNC or monotonic timestamp";
      if (!vector3(obj, "accel_mps2", "linear_acceleration", s.m.accel) ||
          !vector3(obj, "gyro_rads", "angular_velocity", s.m.gyro))
      {
        issue = "Invalid IMU vector";
        return;
      }
      samples.push_back(s);
    }
  };
  f.seek(8);
  bool finished = false;
  while (!f.atEnd())
  {
    auto h = f.read(9);
    require(h.size() == 9, "Truncated MCAP header");
    int type = uchar(h[0]);
    auto size = le<quint64>(h.data() + 1);
    require(size <= quint64(f.size() - f.pos()), "Truncated MCAP record");
    if (type == 15)
    {
      finished = true;
      break;
    }
    if (type != 4 && type != 5 && type != 6)
    {
      require(f.seek(f.pos() + size), "MCAP seek failed");
      continue;
    }
    require(size <= 536870912, "Oversize record");
    auto pos = f.pos();
    if (type == 5)
    {
      auto data = f.read(std::min<quint64>(size, 4096));
      if (size > 4096 && data.size() == 4096 && names.at(le<quint16>(data.data())) != imuTopic &&
          data.contains(",\"data\":"))
      {
        process(type, data.constData(), 4096, pos);
        if (!metadata)
        {
          auto name = names.at(le<quint16>(data.data()));
          if (cameras.count(name))
            frames[cameras[name]].back().size = int(size) - 22;
        }
        require(f.seek(pos + size), "MCAP seek failed");
      }
      else
      {
        data += f.read(size - data.size());
        require(data.size() == qint64(size), "Short MCAP read");
        process(type, data.data(), data.size(), pos);
      }
      continue;
    }
    auto data = f.read(size);
    require(data.size() == qint64(size), "Short MCAP read");
    if (type == 4)
    {
      process(type, data.data(), data.size(), pos);
      continue;
    }
    require(size >= 40, "Truncated chunk");
    const bool compressed = le<quint32>(data.constData() + 28) != 0;
    // Direct offsets remain usable for uncompressed chunks. For compressed
    // chunks retain the on-disk block location and the decoded payload offset.
    const auto chunk = McapParser::decodeChunk(data);
    const quint64 bytes = chunk.size();
    for (quint64 i = 0; i < bytes;)
    {
      require(i + 9 <= bytes, "Bad chunk");
      auto n = le<quint64>(chunk.constData() + i + 1);
      require(n <= bytes - i - 9, "Truncated chunk record");
      require(uchar(chunk.at(i)) != 6, "Nested MCAP chunk");
      process(uchar(chunk.at(i)), chunk.constData() + i + 9, int(n),
              (compressed ? 0 : pos + 40) + i + 9, compressed ? pos : 0, compressed ? int(size) : 0);
      i += 9 + n;
    }
  }
  require(finished && end > start, "Incomplete or empty MCAP");
  if (metadata)
    return;
  for (auto& s : frames)
  {
    require(!s.empty(), "Missing camera messages");
    if (!dma && !trigger)
      std::stable_sort(s.begin(), s.end(), [](const Image& a, const Image& b) { return a.stamp < b.stamp; });
  }
  if ((dma || trigger) && ids.size() >= 2 && imuTopic == "/imu/data" && issue.empty())
    align();
}
cv::Mat Recording::gray(const Image& i) const
{
  QByteArray data;
  if (i.chunkBytes)
  {
    // Parallel detection often requests multiple frames in the same chunk.
    // Only the cache and block read are shared. JPEG decoding stays parallel.
    std::lock_guard<std::mutex> lock(chunkMutex);
    QByteArray raw;
    if (auto* cached = chunks.object(i.chunkOffset))
      raw = *cached;
    else
    {
      QFile f(qt(path));
      require(f.open(QIODevice::ReadOnly) && f.seek(i.chunkOffset), "Cannot seek image chunk");
      const auto block = f.read(i.chunkBytes);
      require(block.size() == i.chunkBytes, "Short image chunk");
      raw = McapParser::decodeChunk(block);
      if (raw.size() <= chunks.maxCost())
        chunks.insert(i.chunkOffset, new QByteArray(raw), int(raw.size()));
    }
    require(i.offset >= 0 && i.offset + i.size <= raw.size(), "Invalid image range");
    data = raw.mid(int(i.offset), i.size);
  }
  else
  {
    QFile f(qt(path));
    require(f.open(QIODevice::ReadOnly) && f.seek(i.offset), "Cannot seek image");
    data = f.read(i.size);
  }
  require(data.size() == i.size, "Short image");
  auto at = data.indexOf(",\"data\":\"");
  QByteArray encoded;
  if (at >= 0 && data.endsWith("\"}"))
    encoded = QByteArray::fromRawData(data.data() + at + 9, data.size() - at - 11);
  else
    encoded =
        QByteArray::fromStdString(str(J::parse(data.constData(), data.constData() + data.size()), "data"));
  auto bytes = QByteArray::fromBase64(encoded);
  if (bytes.isEmpty())
    return {};
  return cv::imdecode(cv::Mat(1, bytes.size(), CV_8U, bytes.data()), cv::IMREAD_GRAYSCALE);
}
const Image* Recording::nearest(int c, Ns t, Ns limit) const
{
  auto& v = frames.at(c);
  auto it = std::lower_bound(v.begin(), v.end(), t, [](const Image& a, Ns b) { return a.stamp < b; });
  if (it != v.begin() && (it == v.end() || t - (it - 1)->stamp <= it->stamp - t))
    --it;
  return it != v.end() && std::abs(it->stamp - t) <= limit ? &*it : nullptr;
}
} // namespace native
