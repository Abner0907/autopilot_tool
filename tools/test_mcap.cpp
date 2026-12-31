// Standalone parser regression test, including the no-summary streaming path.
#include "mcap_parser.h"
#include <QTemporaryFile>
#include <QtEndian>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace
{
void require(bool ok, const char* reason)
{
  if (!ok)
    throw std::runtime_error(reason);
}
template <typename T> QByteArray le(T value)
{
  value = qToLittleEndian(value);
  return QByteArray(reinterpret_cast<const char*>(&value), sizeof(value));
}
QByteArray text(const QByteArray& s)
{
  return le<quint32>(s.size()) + s;
}
QByteArray record(char op, const QByteArray& data)
{
  return QByteArray(1, op) + le<quint64>(data.size()) + data;
}
QByteArray channel(quint16 id, const QByteArray& name, const QByteArray& encoding)
{
  return record(4, le(id) + le<quint16>(0) + text(name) + text(encoding) + le<quint32>(0));
}
QByteArray message(quint16 id, quint32 seq, quint64 log, quint64 pub, const QByteArray& body)
{
  return record(5, le(id) + le(seq) + le(log) + le(pub) + body);
}
QByteArray wrap(const QByteArray& data, const QByteArray& summary = {})
{
  const QByteArray magic("\x89MCAP0\r\n", 8);
  const auto body = magic + record(1, text("") + text("test")) + data + record(15, le<quint32>(0));
  return body + summary + record(2, le<quint64>(summary.isEmpty() ? 0 : body.size()) + QByteArray(12, 0)) + magic;
}
void write(QTemporaryFile& file, const QByteArray& bytes)
{
  require(file.resize(0) && file.seek(0) && file.write(bytes) == bytes.size() && file.flush(), "fixture write");
}
const std::vector<double>& field(const LogSource::Timeseries& ts, const std::string& name)
{
  for (const auto& col : ts.data)
    if (col.first == name)
      return col.second;
  throw std::runtime_error("Missing " + name);
}
void expectError(const QString& path, const char* reason, const McapParser::Progress& progress = {},
                 const McapParser::Options& options = {})
{
  try
  {
    McapParser log(path, options, progress);
  }
  catch (const std::runtime_error& e)
  {
    require(QByteArray(e.what()).contains(reason), e.what());
    return;
  }
  throw std::runtime_error("Expected MCAP error");
}
} // namespace

int main()
{
  try
  {
    QTemporaryFile file;
    require(file.open(), "temp file");
    const QString path = file.fileName();
    const auto channels = channel(1, "/vio/pose", "json") + channel(2, "/opaque", "cdr");
    const auto data = channels + message(1, 1, 1000000, 3000000, R"({"p":{"x":7},"q":[1,2]})") +
                      message(1, 2, 2000000, 0, R"({"p":{"x":4},"good":true})") +
                      message(2, 7, 4000000, 0, "opaque");
    const auto chunk = [&](quint32 crc)
    {
      return record(6, QByteArray(16, 0) + le<quint64>(data.size()) + le(crc) + text("") +
                           le<quint64>(data.size()) + data);
    };
    write(file, wrap(chunk(0), channels));
    require(McapParser::catalog(path).size() == 2, "catalog");
    McapParser log(path, {});
    const auto& pose = log.timeseries().at("/vio/pose");
    require(pose.timestamps == std::vector<uint64_t>({2000, 3000}), "publish fallback or sorting");
    require(field(pose, "/p/x") == std::vector<double>({4, 7}), "nested field sorting");
    require(std::isnan(field(pose, "/q[1]")[0]) && field(pose, "/q[1]")[1] == 2, "sparse array");
    require(field(pose, "/good")[0] == 1 && std::isnan(field(pose, "/good")[1]), "late bool");
    require(field(pose, "/_mcap/dt_ms")[0] == -1, "signed dt in file order");
    require(field(log.timeseries().at("/opaque"), "/_mcap/sequence")[0] == 7, "opaque timing");
    // Two pose rows of seven cells (including the late /good field), plus three opaque cells.
    McapParser::Options budget;
    budget.maxNumericCells = 17;
    require(McapParser(path, budget).timeseries().size() == 2, "exact numeric budget");
    budget.maxNumericCells = 16;
    expectError(path, "Too much numeric data", {}, budget);
    budget.topics.insert("/vio/pose");
    require(McapParser(path, budget).timeseries().size() == 1, "unselected topics consumed cells");
    budget.maxNumericCells = 13;
    expectError(path, "Too much numeric data", {}, budget);
    write(file, wrap(data));
    require(McapParser::catalog(path).isEmpty(), "no summary");
    McapParser selected(path, {{"/vio/pose"}, true});
    require(selected.timeseries().size() == 1 && selected.timeseries().at("/vio/pose").timestamps.front() == 1000,
            "topic filter or log time");
    expectError(path, "cancelled", [](int) { return false; });
    write(file, wrap(chunk(1)));
    expectError(path, "checksum");
    write(file, wrap(record(5, le<quint16>(1))));
    expectError(path, "unknown MCAP channel");
    write(file, wrap(channels + record(5, le<quint16>(1))));
    expectError(path, "Truncated");
    write(file, wrap(data).chopped(1));
    expectError(path, "footer");
    McapParser::Options recover;
    recover.allowIncomplete = true;
    require(McapParser(path, recover).incomplete(), "damaged footer must be reported");
    write(file, wrap(chunk(1)).chopped(50));
    expectError(path, "checksum", {}, recover);
    write(file, wrap(channels).chopped(50));
    expectError(path, "No MCAP messages", {}, recover);
    write(file, wrap(data).chopped(50) + QByteArray(5, 'x'));
    bool incomplete = false;
    require(McapParser::catalog(path, &incomplete).size() == 2 && incomplete, "unfinished channel list");
    require(McapParser(path, recover).info().at("MCAP skipped tail bytes") == "5", "short record header");
    write(file, wrap(data));
    require(McapParser::catalog(path, &incomplete).isEmpty() && !incomplete, "normal file after recovery");
    require(!McapParser(path, recover).incomplete(), "complete file must stay complete");
    // Camera messages may be interleaved, out of order and outside the
    // numeric topic filter. Verify exact offsets before and after sorting.
    const auto schema = record(3, le<quint16>(8) + text("foxglove.CompressedImage") +
                                     text("jsonschema") + text("{}"));
    const auto camera = record(4, le<quint16>(8) + le<quint16>(8) + text("/cam0/image") +
                                      text("json") + le<quint32>(0));
    const auto images = schema + camera + message(8, 7, 1000000, 50000000, R"({"data":"YWJj"})") +
                        message(8, 8, 2000000, 0, R"({"data":"ZGVm"})");
    McapParser::Options timingOnly;
    timingOnly.continuityOnly = true;
    for (bool chunked : {false, true})
    {
      const auto block = record(6, QByteArray(16, 0) + le<quint64>(images.size()) + le<quint32>(0) +
                                      text("") + le<quint64>(images.size()) + images);
      write(file, wrap(data + (chunked ? block : images)));
      const McapParser timingScan(path, timingOnly);
      require(timingScan.timeseries().empty() && timingScan.cameras().empty(),
              "timing scan must not allocate plot columns or image indexes");
      require(timingScan.continuityReport().streams().at("/cam0/image").samples.size() == 2 &&
              std::abs(timingScan.continuityReport().duration() - .003) < 1e-10,
              "timing scan lost a late camera channel or the full log time range");
      McapParser indexed(path, {{"/vio/pose"}, false});
      require(indexed.timeseries().size() == 1, "numeric field filter");
      const auto& frames = indexed.cameras().at("/cam0/image");
      require(frames.size() == 2 && frames[0].sequence == 8 && frames[0].usec == 2000, "camera sorting");
      require(McapParser::nearest(frames, 26000) == &frames[0], "nearest tie");
      require(McapParser::nearest(frames, 26001) == &frames[1], "nearest right");
      require(!McapParser::nearest(frames, 100001), "frame gap");
      require(!McapParser::nearest({}, 0), "empty camera");
      McapImageReader reader(path);
      require(reader.imageBytes(frames[1]) == "abc" && reader.imageBytes(frames[0]) == "def",
              "random image access");
      McapParser logged(path, {{"/vio/pose"}, true});
      require(logged.cameras().at("/cam0/image").front().usec == 1000, "camera log time");
      require(McapParser(path, {{}, false, false}).cameras().empty(), "disabled camera indexing");
    }
    // An interrupted recorder can end at a complete chunk boundary (before
    // its MessageIndex), or during the next record. Keep all valid frames.
    for (bool chunked : {false, true})
    {
      const auto block = record(6, QByteArray(16, 0) + le<quint64>(images.size()) + le<quint32>(0) +
                                      text("") + le<quint64>(images.size()) + images);
      const auto complete = wrap(data + (chunked ? block : images)).chopped(50); // No DataEnd or footer.
      for (const auto& tail : {QByteArray(), block.chopped(7)})
      {
        write(file, complete + tail);
        expectError(path, "footer");
        McapParser recovered(path, recover);
        require(recovered.incomplete() && recovered.info().at("MCAP DataEnd") == "Missing" &&
                    recovered.info().at("MCAP skipped tail bytes") == std::to_string(tail.size()),
                "missing footer diagnostics");
        const auto& frames = recovered.cameras().at("/cam0/image");
        require(frames.size() == 2 && McapImageReader(path).imageBytes(frames.back()) == "abc",
                "playback of unfinished file");
        require(file.seek(0) && file.readAll() == complete + tail, "recovery modified source");
      }
    }
    // Continuity must inspect all channels in file order, including when
    // playback indexing is disabled and Plot only imports the IMU.
    QByteArray timing = channel(1, "/cam0/image", "json") + channel(2, "/cam1/image", "json") +
                        channel(3, "/cam2/image", "json") + channel(4, "/imu/data", "json");
    const auto frame = [](int cam, int seq, int ms, const QByteArray& json) {
      return message(cam, seq, 1000000000ULL + ms * 1000000ULL, (1000 - ms) * 1000000ULL, json);
    };
    timing += frame(1, 1, 0, R"({"dma_fsync_seq":4294967295,"mono_ns":100})");
    timing += frame(1, 2, 33, R"({"dma_fsync_seq":0,"mono_ns":33000100})");
    timing += frame(1, 3, 100, R"({"dma_fsync_seq":2,"mono_ns":100000100})");
    timing += frame(1, 4, 133, R"({"dma_fsync_seq":2})");
    timing += frame(1, 5, 130, R"({"dma_fsync_seq":1,"mono_ns":130000100})");
    timing += frame(2, 1, 60, R"({"pulse_id":10,"dma_fsync_seq":0,"dma_fsync_ns":0})");
    timing += frame(2, 2, 80, R"({"pulse_id":11,"dma_fsync_seq":0,"dma_fsync_ns":0})");
    for (int i = 0; i < 40; ++i)
      timing += frame(4, i, i * 2, R"({"accel_mps2":[0,0,9.81],"gyro_rads":[0,0,0],"seq":)" +
                                      QByteArray::number(i) + "}");
    timing += frame(4, 40, 80, "bad JSON");
    write(file, wrap(timing));
    const McapParser inspected(path, {{"/imu/data"}, false, false});
    const auto& report = inspected.continuityReport().streams();
    require(report.size() == 4 && inspected.timeseries().size() == 1, "continuity ignores topic filter");
    const auto& cam = report.at("/cam0/image");
    require(cam.counter == "dma_fsync_seq" && cam.gaps == 1 && cam.missing == 1 && cam.estimated == 1,
            "counter rollover or missing frame");
    require(cam.duplicates == 1 && cam.resets == 1 && cam.faults == 1, "duplicate, reverse, reset");
    require(cam.samples[3].dt == 33 && cam.samples[4].dt == -3 && cam.monoCount == 4, "log pair fallback");
    require(cam.events.front().kinds == "Time gap + Seq gap" && cam.events.front().dt == 67,
            "overlapping gap events");
    require(continuity::csvRow(cam, cam.events.front()) ==
            "/cam0/image,dma_fsync_seq,0.033000000,0.100000000,Time gap + Seq gap,67.000000,0,2,1,1\n",
            "camera event export");
    const auto& imuStream = report.at("/imu/data");
    const continuity::Event imuGap{0., .01, "Time gap", 10.};
    const auto imuOnly = continuity::csvRow(imuStream, imuGap);
    require(imuOnly.count(',') == 7 &&
            continuity::csvRow(imuStream, imuGap, true) == "/imu/data,seq," + imuOnly &&
            continuity::csvRow(cam, cam.events.front(), true) == continuity::csvRow(cam, cam.events.front()),
            "combined continuity CSV must identify every stream without changing single-stream exports");
    const auto& partial = report.at("/cam1/image");
    require(partial.counter == "pulse_id" && partial.events.size() == 2 && partial.events[0].gap() &&
            partial.events[1].gap(), "camera coverage");
    require(report.at("/cam2/image").events.at(0).kinds == "No frames", "empty camera");
    const auto& imu = report.at("/imu/data");
    const McapParser timingScan(path, timingOnly);
    const auto& timingStreams = timingScan.continuityReport().streams();
    const auto& timingImu = timingStreams.at("/imu/data");
    require(timingScan.timeseries().empty() && timingStreams.size() == report.size() &&
            timingImu.samples.size() == imu.samples.size() && timingImu.axes.size() == imu.axes.size() &&
            timingImu.axes.at(0) == imu.axes.at(0) &&
            timingImu.events.size() == imu.events.size() && timingImu.invalidJson == imu.invalidJson &&
            timingStreams.at("/cam0/image").missing == cam.missing &&
            timingStreams.at("/cam0/image").gaps == cam.gaps, "timing-only sensor diagnostics");
    require(imu.period == 2 && imu.suspect == 41 && imu.invalidJson == 1 && imu.events.size() == 2,
            "IMU median, invalid sample or frozen axes");
    require(imu.events[0].kinds == "Frozen axes (40+)" && imu.events[1].kinds == "Invalid axes + Missing seq",
            "IMU event names");
    const auto attitudes =
        channel(1, "/vio/pose", "json") + channel(2, "/slam/frontend_stats", "json") +
        message(1, 1, 3000, 0, R"({"pose":{"orientation":{"x":0,"y":0,"z":2,"w":2}},"q":[1,1,0,0]})") +
        message(1, 2, 1000, 0, R"({"pose":{"orientation":{"w":-2,"z":-2,"y":0,"x":0}},"q_d":[1,0,-1,0]})") +
        message(1, 3, 2000, 0, R"({"pose":{"orientation":{"w":1,"x":0,"y":0}},"q":[0,0,0,0]})") +
        message(1, 4, 4000, 0, R"({"q":[1,true,0,0],"q_d":[1,0,0,0,1],"rgba":[1,0,0,0]})") +
        message(1, 5, 5000, 0, R"({"q_euler":{"yaw_deg":17},"q_xyzw":[0,0,-1,1],"q_wxyz":[1,0,0,1]})") +
        message(2, 1, 1000, 0, R"({"vio":{"q":[0,0,1,1]}})");
    write(file, wrap(attitudes));
    const McapParser angles(path, {});
    const auto& samples = angles.timeseries().at("/vio/pose");
    const auto& yaw = field(samples, "/pose/orientation_euler/yaw_deg");
    require(yaw.size() == 5 && std::abs(yaw[0] - 90) < 1e-8 && yaw[0] == yaw[2] &&
            std::isnan(yaw[1]) && std::isnan(yaw[3]), "named quaternion order, sign, missing or sort");
    require(field(samples, "/pose/orientation/z")[0] == -2, "raw quaternion preserved");
    const auto& roll = field(samples, "/q_euler/roll_deg");
    require(std::abs(roll[2] - 90) < 1e-8 && std::isnan(roll[1]) && std::isnan(roll[3]), "PX4 q or invalid");
    const auto& pitch = field(samples, "/q_d_euler/pitch_deg");
    require(std::abs(pitch[0] + 90) < 1e-5 && std::isnan(pitch[3]), "PX4 q_d pitch or length");
    require(std::isnan(field(samples, "/q_euler/yaw_deg")[2]) && field(samples, "/q_euler/yaw_deg")[4] == 17,
            "recorded Euler column takes priority");
    require(std::abs(field(samples, "/q_xyzw_euler/yaw_deg")[4] + 90) < 1e-8 &&
            std::abs(field(samples, "/q_wxyz_euler/yaw_deg")[4] - 90) < 1e-8, "explicit order");
    for (const auto& col : samples.data)
      require(col.first.find("rgba_euler") == std::string::npos, "unrelated four-vector");
    const auto& stats = angles.timeseries().at("/slam/frontend_stats");
    require(std::abs(field(stats, "/vio/q_euler/yaw_deg")[0] - 90) < 1e-8, "Octopus XYZW order");
    const auto annotSchema = record(3, le<quint16>(9) + text("foxglove.ImageAnnotations") +
                                         text("jsonschema") + text("{}"));
    const auto stereo = record(4, le<quint16>(9) + le<quint16>(9) + text("/stereo0/annotations") +
                                      text("json") + le<quint32>(0));
    write(file, wrap(annotSchema + stereo +
        message(9, 1, 3000, 0, R"({"texts":[{"text":"S0 CSI0<->CSI1 | M=50 T=184/195 E=0.12deg CAL-SHIFT"}]})") +
        message(9, 2, 1000, 0, R"({"texts":[{"text":"S0 CSI0<->CSI1 | M=0 T=1/2"}]})") +
        message(9, 3, 2000, 0, R"({"texts":[{"text":"S1 CSI2<->CSI3 | M=99 T=4/9"}]})")));
    const McapParser annotated(path, {{}, false, false});
    const auto& hud = annotated.timeseries().at("/stereo0/annotations");
    const auto& counts = field(hud, "/stereo/matches");
    require(counts[0] == 0 && std::isnan(counts[1]) && counts[2] == 50, "stereo HUD count, pair or sort");
    require(std::isnan(field(hud, "/stereo/epip_deg")[0]) && field(hud, "/stereo/epip_deg")[2] == 0.12 &&
            field(hud, "/stereo/temporal_left")[2] == 184 && field(hud, "/stereo/temporal_right")[2] == 195 &&
            field(hud, "/stereo/cal_shift")[2] == 1, "stereo HUD diagnostics");
    std::puts("MCAP tests passed");
    return 0;
  }
  catch (const std::exception& error)
  {
    std::fprintf(stderr, "MCAP test failed: %s\n", error.what());
    return 1;
  }
}
