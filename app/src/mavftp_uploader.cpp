#include "mavftp_uploader.h"

#include <QFileInfo>
#include <QTimer>

#include <algorithm>

namespace
{
constexpr int kHeaderLen = 12;

void appendLE16(QByteArray& out, quint16 value)
{
  out.append(static_cast<char>(value & 0xFF));
  out.append(static_cast<char>((value >> 8) & 0xFF));
}

void appendLE32(QByteArray& out, quint32 value)
{
  out.append(static_cast<char>(value & 0xFF));
  out.append(static_cast<char>((value >> 8) & 0xFF));
  out.append(static_cast<char>((value >> 16) & 0xFF));
  out.append(static_cast<char>((value >> 24) & 0xFF));
}

quint16 readLE16(const QByteArray& data, int offset)
{
  return static_cast<quint16>(static_cast<quint8>(data[offset]) | (static_cast<quint8>(data[offset + 1]) << 8));
}

quint32 readLE32(const QByteArray& data, int offset)
{
  return static_cast<quint32>(static_cast<quint8>(data[offset])) |
         (static_cast<quint32>(static_cast<quint8>(data[offset + 1])) << 8) |
         (static_cast<quint32>(static_cast<quint8>(data[offset + 2])) << 16) |
         (static_cast<quint32>(static_cast<quint8>(data[offset + 3])) << 24);
}

// Python's `%` always returns a non-negative result for a positive divisor;
// C++'s can return negative for a negative dividend, which matters here
// since (idx - writeRecvIdx) can go negative when the round-robin wraps.
int pythonMod(int value, int modulus)
{
  const int result = value % modulus;
  return result < 0 ? result + modulus : result;
}
}  // namespace

MavftpUploader::MavftpUploader(MavlinkReceiver* receiver, QObject* parent) : QObject(parent), _receiver(receiver)
{
  _idleTimer = new QTimer(this);
  _idleTimer->setInterval(kIdleIntervalMs);
  connect(_idleTimer, &QTimer::timeout, this, &MavftpUploader::onIdleTick);
  connect(_receiver, &MavlinkReceiver::fileTransferProtocolReceived, this, &MavftpUploader::onFtpPayloadReceived);
}

void MavftpUploader::uploadFile(const QString& localPath, const QString& remoteFilename)
{
  if (_uploading)
  {
    emit error("Upload already in progress");
    return;
  }
  if (!_receiver->hasVehicle())
  {
    emit error("Not connected to flight controller");
    return;
  }

  _file.setFileName(localPath);
  if (!_file.open(QIODevice::ReadOnly))
  {
    emit error(QString("Failed to open local file %1: %2").arg(localPath, _file.errorString()));
    return;
  }

  _fileSize = _file.size();
  _totalBlocks = static_cast<int>((_fileSize + kWriteBlockSize - 1) / kWriteBlockSize);
  _pendingBlocks.clear();
  for (int i = 0; i < _totalBlocks; ++i)
  {
    _pendingBlocks.insert(i);
  }
  _writeIdx = 0;
  _writeRecvIdx = -1;
  _writeAcks = 0;
  _writeInFlight = 0;
  _hasWriteLastSend = false;
  _remoteFilename = remoteFilename;
  _rttSecs = 0.5;
  _uploading = true;
  _overallTimer.start();
  _lastOpTimer.start();

  emit statusMessage(QString("Uploading %1 to %2...").arg(QFileInfo(localPath).fileName(), remoteFilename));

  // Reset any stale session state on the remote FTP server before starting -
  // matches MAVFTP.__init__'s one-time OP_ResetSessions, sent fresh here on
  // every upload since this object is long-lived across multiple uploads.
  sendOp(Opcode::ResetSessions, 0, 0, QByteArray());

  const QByteArray encodedName = remoteFilename.toLatin1();
  sendOp(Opcode::CreateFile, static_cast<quint8>(encodedName.size()), 0, encodedName);

  _idleTimer->start();
}

void MavftpUploader::cancel()
{
  if (!_uploading)
  {
    return;
  }
  terminateSession("Upload cancelled");
}

void MavftpUploader::sendOp(Opcode opcode, quint8 size, quint32 offset, const QByteArray& payload)
{
  QByteArray packet;
  packet.reserve(kHeaderLen + payload.size());
  appendLE16(packet, _seq);
  packet.append(static_cast<char>(_session));
  packet.append(static_cast<char>(static_cast<quint8>(opcode)));
  packet.append(static_cast<char>(size));
  packet.append(static_cast<char>(0));  // req_opcode: always 0 for our own outgoing requests
  packet.append(static_cast<char>(0));  // burst_complete
  packet.append(static_cast<char>(0));  // pad
  appendLE32(packet, offset);
  packet.append(payload);

  _receiver->sendFileTransferProtocol(packet);

  _lastSentOpcode = opcode;
  _lastSentSeq = _seq;
  _seq = (_seq + 1) % 256;
}

void MavftpUploader::onFtpPayloadReceived(const QByteArray& payload)
{
  if (!_uploading || payload.size() < kHeaderLen)
  {
    return;
  }

  OpHeader op;
  op.seq = readLE16(payload, 0);
  op.session = static_cast<quint8>(payload[2]);
  op.opcode = static_cast<quint8>(payload[3]);
  op.size = static_cast<quint8>(payload[4]);
  op.reqOpcode = static_cast<quint8>(payload[5]);
  op.burstComplete = static_cast<quint8>(payload[6]);
  op.offset = readLE32(payload, 8);

  if (op.session != _session)
  {
    // Wrong/stale session reply - discard, matches mavftp.py's __mavlink_packet.
    return;
  }

  const double dt = _lastOpTimer.isValid() ? _lastOpTimer.elapsed() / 1000.0 : 0.0;
  _lastOpTimer.restart();

  if (op.reqOpcode == static_cast<quint8>(_lastSentOpcode) && op.seq == (_lastSentSeq + 1) % 256)
  {
    _rttSecs = std::max(std::min(_rttSecs, dt), 0.01);
  }

  const QByteArray opPayload = payload.mid(kHeaderLen, op.size);

  if (op.reqOpcode == static_cast<quint8>(Opcode::CreateFile))
  {
    handleCreateFileReply(op, opPayload);
  }
  else if (op.reqOpcode == static_cast<quint8>(Opcode::WriteFile))
  {
    handleWriteReply(op, opPayload);
  }
  // TerminateSession/ResetSessions/anything else: ignored, matches mavftp.py.
}

void MavftpUploader::handleCreateFileReply(const OpHeader& op, const QByteArray& payload)
{
  if (op.opcode == static_cast<quint8>(Opcode::Ack))
  {
    sendMoreWrites();
  }
  else
  {
    terminateSession(QString("Failed to create remote file: %1").arg(describeError(op, payload)));
  }
}

void MavftpUploader::sendMoreWrites()
{
  if (_pendingBlocks.isEmpty())
  {
    finishUpload();
    return;
  }

  if (_hasWriteLastSend)
  {
    const double elapsedSecs = _writeLastSendTimer.elapsed() / 1000.0;
    const double threshold = std::max(std::min(10.0 * _rttSecs, kMaxRetryIntervalSecs), kMinRetryIntervalSecs);
    if (elapsedSecs > threshold)
    {
      // We seem to have lost a block of replies - open up a window slot so
      // sending can continue, matching __send_more_writes' loss heuristic.
      _writeInFlight = std::max(0, _writeInFlight - 1);
    }
  }

  const int n = std::min(kWriteWindowSize - _writeInFlight, static_cast<int>(_pendingBlocks.size()));
  for (int i = 0; i < n; ++i)
  {
    int idx = _writeIdx;
    while (!_pendingBlocks.contains(idx))
    {
      idx = (idx + 1) % _totalBlocks;
    }

    const qint64 offset = static_cast<qint64>(idx) * kWriteBlockSize;
    _file.seek(offset);
    const QByteArray data = _file.read(kWriteBlockSize);

    sendOp(Opcode::WriteFile, static_cast<quint8>(data.size()), static_cast<quint32>(offset), data);

    _writeIdx = (idx + 1) % _totalBlocks;
    _writeInFlight++;
    _hasWriteLastSend = true;
    _writeLastSendTimer.restart();
  }
}

void MavftpUploader::handleWriteReply(const OpHeader& op, const QByteArray& payload)
{
  if (op.opcode != static_cast<quint8>(Opcode::Ack))
  {
    terminateSession(QString("Write failed: %1").arg(describeError(op, payload)));
    return;
  }

  const int idx = static_cast<int>(op.offset / kWriteBlockSize);
  const int count = pythonMod(idx - _writeRecvIdx, _totalBlocks);

  _writeInFlight = std::max(0, _writeInFlight - count);
  _writeRecvIdx = idx;
  _pendingBlocks.remove(idx);
  _writeAcks++;

  emit progress(_writeAcks, _totalBlocks);

  sendMoreWrites();
}

void MavftpUploader::finishUpload()
{
  if (_totalBlocks > 0)
  {
    emit progress(_totalBlocks, _totalBlocks);
  }
  emit statusMessage("Upload completed successfully!");
  terminateSession(QString());
}

void MavftpUploader::terminateSession(const QString& errorMessage)
{
  sendOp(Opcode::TerminateSession, 0, 0, QByteArray());

  _idleTimer->stop();
  _uploading = false;
  _file.close();
  _pendingBlocks.clear();
  _session = (_session + 1) % 256;

  if (errorMessage.isEmpty())
  {
    emit finished();
  }
  else
  {
    emit error(errorMessage);
  }
}

void MavftpUploader::onIdleTick()
{
  if (!_uploading)
  {
    return;
  }

  if (_overallTimer.elapsed() > kOverallTimeoutMs)
  {
    terminateSession("Upload timed out");
    return;
  }

  sendMoreWrites();
}

QString MavftpUploader::describeError(const OpHeader& op, const QByteArray& payload)
{
  if (op.opcode != static_cast<quint8>(Opcode::Nack))
  {
    return QString("unexpected opcode 0x%1").arg(op.opcode, 2, 16, QLatin1Char('0'));
  }
  if (payload.isEmpty())
  {
    return "no error code in NACK payload";
  }

  const quint8 code = static_cast<quint8>(payload[0]);
  switch (code)
  {
    case 1:
      return "generic failure";
    case 2:
      return payload.size() >= 2 ? QString("filesystem error %1").arg(static_cast<quint8>(payload[1]))
                                  : "filesystem error (no errno in payload)";
    case 3:
      return "invalid data size";
    case 4:
      return "invalid session";
    case 5:
      return "no sessions available";
    case 6:
      return "end of file";
    case 7:
      return "unknown command";
    case 8:
      return "file already exists";
    case 9:
      return "file protected";
    case 10:
      return "file not found";
    default:
      return QString("error code %1").arg(code);
  }
}
