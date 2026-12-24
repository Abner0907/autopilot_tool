// Copyright (c) 2026 octopus_hybrid
// Pure C++17 MCAP v0 reader for Octopus IMU streams (/imu/data).
// Zero ROS 2 / rosbag2 dependency.

#include "vio/calibration/bag_source.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace vio::calib {

namespace {

constexpr std::uint8_t kMcapMagic[8] = {0x89, 'M', 'C', 'A', 'P', '0', '\r', '\n'};
constexpr std::uint8_t kOpChannel = 0x04;
constexpr std::uint8_t kOpMessage = 0x05;
constexpr std::uint8_t kOpChunk = 0x06;
constexpr std::uint8_t kOpDataEnd = 0x0F;

template <typename T>
bool ReadLE(const std::uint8_t* data, std::size_t size, std::size_t& offset, T& out) {
  if (offset + sizeof(T) > size) return false;
  std::memcpy(&out, data + offset, sizeof(T));
  offset += sizeof(T);
  return true;
}

bool ReadMcapString(const std::uint8_t* data, std::size_t size, std::size_t& offset,
                    std::string& out) {
  std::uint32_t len = 0;
  if (!ReadLE(data, size, offset, len)) return false;
  if (offset + len > size) return false;
  out.assign(reinterpret_cast<const char*>(data + offset), len);
  offset += len;
  return true;
}

// Parse a 3-element JSON array following a key like `"accel_mps2":[ax,ay,az]`.
bool ExtractJsonVec3Array(std::string_view json, std::string_view key, Eigen::Vector3d& out) {
  const std::string needle = "\"" + std::string(key) + "\"";
  std::size_t pos = json.find(needle);
  if (pos == std::string_view::npos) return false;
  pos = json.find('[', pos + needle.size());
  if (pos == std::string_view::npos) return false;
  ++pos;

  double vals[3] = {0.0, 0.0, 0.0};
  const char* base = json.data();
  const char* end = base + json.size();
  const char* cur = base + pos;

  for (int i = 0; i < 3; ++i) {
    while (cur < end && (std::isspace(static_cast<unsigned char>(*cur)) || *cur == ',')) {
      ++cur;
    }
    if (cur >= end) return false;
    char* next = nullptr;
    vals[i] = std::strtod(cur, &next);
    if (next == cur) return false;
    cur = next;
  }
  out = Eigen::Vector3d(vals[0], vals[1], vals[2]);
  return true;
}

// Parse a ROS/Foxglove JSON object like `"linear_acceleration":{"x":...,"y":...,"z":...}`.
bool ExtractJsonVec3Object(std::string_view json, std::string_view key, Eigen::Vector3d& out) {
  const std::string needle = "\"" + std::string(key) + "\"";
  std::size_t pos = json.find(needle);
  if (pos == std::string_view::npos) return false;
  const std::size_t open = json.find('{', pos + needle.size());
  if (open == std::string_view::npos) return false;
  const std::size_t close = json.find('}', open + 1);
  if (close == std::string_view::npos) return false;
  const std::string_view sub = json.substr(open, close - open + 1);

  auto read_field = [&](const char* f, double& val) -> bool {
    const std::string fn = std::string("\"") + f + "\"";
    std::size_t p = sub.find(fn);
    if (p == std::string_view::npos) return false;
    p = sub.find(':', p + fn.size());
    if (p == std::string_view::npos) return false;
    ++p;
    while (p < sub.size() && std::isspace(static_cast<unsigned char>(sub[p]))) ++p;
    char* next = nullptr;
    val = std::strtod(sub.data() + p, &next);
    return next != (sub.data() + p);
  };

  double x = 0, y = 0, z = 0;
  if (!read_field("x", x) || !read_field("y", y) || !read_field("z", z)) return false;
  out = Eigen::Vector3d(x, y, z);
  return true;
}

void ParseRecordsFromBuffer(const std::uint8_t* data, std::size_t size,
                            const std::string& target_topic,
                            std::unordered_map<std::uint16_t, std::string>& channels,
                            std::vector<ImuMeasurement>& out) {
  std::size_t off = 0;
  while (off + 9 <= size) {
    const std::uint8_t op = data[off];
    std::uint64_t rec_len = 0;
    std::memcpy(&rec_len, data + off + 1, sizeof(rec_len));
    off += 9;
    if (off + rec_len > size) break;

    const std::uint8_t* payload = data + off;
    const std::size_t payload_len = static_cast<std::size_t>(rec_len);
    off += payload_len;

    if (op == kOpDataEnd) break;

    if (op == kOpChannel) {
      std::size_t p = 0;
      std::uint16_t cid = 0, sid = 0;
      std::string topic;
      if (ReadLE(payload, payload_len, p, cid) && ReadLE(payload, payload_len, p, sid) &&
          ReadMcapString(payload, payload_len, p, topic)) {
        channels[cid] = std::move(topic);
      }
    } else if (op == kOpMessage) {
      if (payload_len <= 22) continue;
      std::size_t p = 0;
      std::uint16_t cid = 0;
      std::uint32_t seq = 0;
      std::uint64_t log_time = 0, publish_time = 0;
      if (!ReadLE(payload, payload_len, p, cid) || !ReadLE(payload, payload_len, p, seq) ||
          !ReadLE(payload, payload_len, p, log_time) ||
          !ReadLE(payload, payload_len, p, publish_time)) {
        continue;
      }
      const auto it = channels.find(cid);
      if (it == channels.end() || it->second != target_topic) continue;

      const std::string_view body(reinterpret_cast<const char*>(payload + p), payload_len - p);
      ImuMeasurement sample;
      // Prefer publish_time (sensor/board timestamp) when present; fall back to log_time.
      const std::uint64_t ts_ns = (publish_time > 0) ? publish_time : log_time;
      sample.stamp = static_cast<Timestamp>(ts_ns);

      const bool ok_accel = ExtractJsonVec3Array(body, "accel_mps2", sample.accel) ||
                            ExtractJsonVec3Object(body, "linear_acceleration", sample.accel);
      const bool ok_gyro = ExtractJsonVec3Array(body, "gyro_rads", sample.gyro) ||
                           ExtractJsonVec3Object(body, "angular_velocity", sample.gyro);
      if (ok_accel && ok_gyro) {
        out.push_back(sample);
      }
    } else if (op == kOpChunk) {
      std::size_t p = 0;
      std::uint64_t start_t = 0, end_t = 0, uncomp_size = 0;
      std::uint32_t uncomp_crc = 0;
      std::string compression;
      std::uint64_t comp_len = 0;
      if (!ReadLE(payload, payload_len, p, start_t) || !ReadLE(payload, payload_len, p, end_t) ||
          !ReadLE(payload, payload_len, p, uncomp_size) ||
          !ReadLE(payload, payload_len, p, uncomp_crc) ||
          !ReadMcapString(payload, payload_len, p, compression) ||
          !ReadLE(payload, payload_len, p, comp_len)) {
        continue;
      }
      if (!compression.empty() && compression != "none") {
        throw std::runtime_error("compressed MCAP chunks (" + compression +
                                 ") are not supported directly by C++ ReadImu; record "
                                 "uncompressed MCAP");
      }
      if (p + comp_len <= payload_len) {
        ParseRecordsFromBuffer(payload + p, static_cast<std::size_t>(comp_len), target_topic,
                               channels, out);
      }
    }
  }
}

}  // namespace

std::string CaptureClock(const std::string& path, bool allow_unverified_dma) {
  if (path.empty()) return "unknown";
  std::ifstream in(path, std::ios::binary);
  std::uint8_t op;
  std::uint64_t length;
  auto header = [&]() {
    return in.read(reinterpret_cast<char*>(&op), 1) &&
           in.read(reinterpret_cast<char*>(&length), 8);
  };
  std::uint8_t magic[8];
  if (!in.read(reinterpret_cast<char*>(magic), sizeof magic) ||
      std::memcmp(magic, kMcapMagic, sizeof magic) != 0)
    throw std::runtime_error("Invalid MCAP magic");
  if (!header() || op != 1 || length > 1024 * 1024)
    throw std::runtime_error("Invalid MCAP header");
  in.seekg(length, std::ios::cur);
  if (!header()) throw std::runtime_error("Truncated MCAP record header");
  if (op != 0x0C) return "unknown";
  if (length > 4096) throw std::runtime_error("Oversized clock metadata");
  std::vector<std::uint8_t> data(length);
  if (!in.read(reinterpret_cast<char*>(data.data()), length))
    throw std::runtime_error("Truncated metadata");
  std::size_t p = 0;
  auto str = [&]() {
    std::string s;
    if (!ReadMcapString(data.data(), data.size(), p, s))
      throw std::runtime_error("Invalid MCAP metadata");
    return s;
  };
  if (str() != "octopus.clock") return "unknown";
  std::uint32_t n;
  if (!ReadLE(data.data(), data.size(), p, n) || p + n != length)
    throw std::runtime_error("Invalid clock metadata");
  std::string basis, id;
  std::unordered_map<std::string, std::string> fields;
  while (p < length) {
    const auto key = str();
    const auto value = str();
    if (!fields.emplace(key, value).second)
      throw std::runtime_error("Duplicate clock field");
  }
  basis = fields["timestamp_basis"];
  id = fields["capture_id"];
  if ((basis != "fsync-v1-1080p30" && basis != "dma-v1-1080p30") || id.size() != 32 ||
      id.find_first_not_of("0123456789abcdef") != std::string::npos)
    throw std::runtime_error("Invalid recording clock metadata");
  if (id == std::string(32, '0')) {
    if (basis == "dma-v1-1080p30") {
      if (allow_unverified_dma) return basis + "/stereo-only";
      throw std::runtime_error("DMA recording did not pass IMU/FSYNC verification. "
                               "Use a verified capture for Camera-IMU. See record.log.");
    }
    throw std::runtime_error("Unverified FSYNC trigger recording. See record.log.");
  }
  return basis + "/" + id;
}

std::vector<ImuMeasurement> ReadImu(const std::string& mcap_path, const std::string& topic) {
  std::ifstream ifs(mcap_path, std::ios::binary);
  if (!ifs) {
    throw std::runtime_error("cannot open MCAP file: " + mcap_path);
  }

  std::uint8_t magic[8] = {};
  ifs.read(reinterpret_cast<char*>(magic), 8);
  if (!ifs || std::memcmp(magic, kMcapMagic, 8) != 0) {
    throw std::runtime_error(mcap_path + " is not a valid MCAP v0 file");
  }

  std::unordered_map<std::uint16_t, std::string> channels;
  std::vector<ImuMeasurement> out;
  std::vector<std::uint8_t> buf;

  // Stream records directly from disk so multi-GB MCAP files don't blow RAM.
  while (ifs) {
    std::uint8_t hdr[9] = {};
    ifs.read(reinterpret_cast<char*>(hdr), 9);
    if (ifs.gcount() < 9) break;

    const std::uint8_t op = hdr[0];
    std::uint64_t rec_len = 0;
    std::memcpy(&rec_len, hdr + 1, sizeof(rec_len));

    if (op == kOpDataEnd) break;

    if (op == kOpChannel || op == kOpMessage || op == kOpChunk) {
      // Quick skip for non-IMU messages: peek channel_id (first 2 bytes) before reading payload.
      if (op == kOpMessage && rec_len > 22) {
        std::uint16_t cid = 0;
        ifs.read(reinterpret_cast<char*>(&cid), 2);
        if (!ifs) break;
        const auto it = channels.find(cid);
        if (it == channels.end() || it->second != topic) {
          ifs.seekg(static_cast<std::streamoff>(rec_len - 2), std::ios::cur);
          continue;
        }
        buf.resize(static_cast<std::size_t>(rec_len));
        std::memcpy(buf.data(), &cid, 2);
        ifs.read(reinterpret_cast<char*>(buf.data() + 2),
                 static_cast<std::streamsize>(rec_len - 2));
        if (!ifs) break;

        std::size_t p = 2;
        std::uint32_t seq = 0;
        std::uint64_t log_time = 0, publish_time = 0;
        if (ReadLE(buf.data(), buf.size(), p, seq) &&
            ReadLE(buf.data(), buf.size(), p, log_time) &&
            ReadLE(buf.data(), buf.size(), p, publish_time)) {
          const std::string_view body(reinterpret_cast<const char*>(buf.data() + p),
                                      buf.size() - p);
          ImuMeasurement sample;
          const std::uint64_t ts_ns = (publish_time > 0) ? publish_time : log_time;
          sample.stamp = static_cast<Timestamp>(ts_ns);

          const bool ok_accel = ExtractJsonVec3Array(body, "accel_mps2", sample.accel) ||
                                ExtractJsonVec3Object(body, "linear_acceleration", sample.accel);
          const bool ok_gyro = ExtractJsonVec3Array(body, "gyro_rads", sample.gyro) ||
                               ExtractJsonVec3Object(body, "angular_velocity", sample.gyro);
          if (ok_accel && ok_gyro) {
            out.push_back(sample);
          }
        }
        continue;
      }

      // Channel or Chunk: read record header + payload and dispatch to ParseRecordsFromBuffer.
      buf.resize(9 + static_cast<std::size_t>(rec_len));
      std::memcpy(buf.data(), hdr, 9);
      ifs.read(reinterpret_cast<char*>(buf.data() + 9), static_cast<std::streamsize>(rec_len));
      if (!ifs) break;
      ParseRecordsFromBuffer(buf.data(), buf.size(), topic, channels, out);
    } else {
      ifs.seekg(static_cast<std::streamoff>(rec_len), std::ios::cur);
    }
  }

  if (out.empty()) {
    std::ostringstream oss;
    oss << "no IMU messages on topic " << topic << " in " << mcap_path << " (topics present:";
    for (const auto& [cid, name] : channels) oss << " " << name;
    oss << ")";
    throw std::runtime_error(oss.str());
  }

  std::sort(out.begin(), out.end(),
            [](const ImuMeasurement& a, const ImuMeasurement& b) { return a.stamp < b.stamp; });
  return out;
}

}  // namespace vio::calib
