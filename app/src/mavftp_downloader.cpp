#include "mavftp_downloader.h"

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
}  // namespace

MavftpDownloader::MavftpDownloader(MavlinkReceiver* receiver, QObject* parent)
  : QObject(parent), _receiver(receiver)
{
  _idleTimer = new QTimer(this);
  _idleTimer->setInterval(kIdleIntervalMs);
  connect(_idleTimer, &QTimer::timeout, this, &MavftpDownloader::onIdleTick);
  connect(_receiver, &MavlinkReceiver::fileTransferProtocolReceived, this,
          &MavftpDownloader::onFtpPayloadReceived);
}

void MavftpDownloader::downloadFile(const QString& remotePath)
{
  if (_downloading)
  {
    emit error("A download is already in progress");
    return;
  }
  if (!_receiver->hasVehicle())
  {
    emit error("Not connected to flight controller");
    return;
  }

  _remotePath = remotePath;
  _contents.clear();
  _pendingChunks.clear();
  _inFlight.clear();
  _fileSize = 0;
  _totalChunks = 0;
  _receivedBytes = 0;
  _opened = false;
  _haveSession = false;
  _session = 0;
  _downloading = true;
  _overallTimer.start();
  _lastReplyTimer.start();

  emit statusMessage(QString("Opening %1 on the vehicle...").arg(remotePath));

  // Clear any session the last transfer (ours or another GCS's) left behind:
  // the server has only a couple, and an OpenFileRO that finds none free
  // fails with "no sessions available" rather than anything descriptive.
  sendOp(Opcode::ResetSessions, 0, 0, QByteArray());

  const QByteArray encodedPath = remotePath.toLatin1();
  sendOp(Opcode::OpenFileRO, static_cast<quint8>(encodedPath.size()), 0, encodedPath);

  _idleTimer->start();
}

void MavftpDownloader::cancel()
{
  if (!_downloading)
  {
    return;
  }
  terminateSession("Download cancelled");
}

void MavftpDownloader::sendOp(Opcode opcode, quint8 size, quint32 offset, const QByteArray& payload)
{
  QByteArray packet;
  packet.reserve(kHeaderLen + payload.size());
  appendLE16(packet, _seq);
  packet.append(static_cast<char>(_session));
  packet.append(static_cast<char>(static_cast<quint8>(opcode)));
  packet.append(static_cast<char>(size));
  packet.append(static_cast<char>(0));  // req_opcode: 0 in our own requests
  packet.append(static_cast<char>(0));  // burst_complete
  packet.append(static_cast<char>(0));  // pad
  appendLE32(packet, offset);
  packet.append(payload);

  _receiver->sendFileTransferProtocol(packet);
  _seq = (_seq + 1) % 256;
}

void MavftpDownloader::onFtpPayloadReceived(const QByteArray& payload)
{
  if (!_downloading || payload.size() < kHeaderLen)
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

  // Until the file is open there is no session to check against: the server
  // is the one that picks it, and it comes back in the ack.
  if (_haveSession && op.session != _session)
  {
    return;  // a reply to somebody else's session, or to a stale one of ours
  }

  const QByteArray opPayload = payload.mid(kHeaderLen, op.size);
  _lastReplyTimer.restart();

  if (op.reqOpcode == static_cast<quint8>(Opcode::OpenFileRO))
  {
    handleOpenReply(op, opPayload);
  }
  else if (op.reqOpcode == static_cast<quint8>(Opcode::ReadFile))
  {
    handleReadReply(op, opPayload);
  }
  // TerminateSession/ResetSessions and anything else: nothing to do.
}

void MavftpDownloader::handleOpenReply(const OpHeader& op, const QByteArray& payload)
{
  if (_opened)
  {
    return;  // a duplicate ack for the open we already acted on
  }
  if (op.opcode != static_cast<quint8>(Opcode::Ack))
  {
    terminateSession(QString("Could not open %1 on the vehicle: %2").arg(_remotePath, describeError(op, payload)));
    return;
  }
  if (payload.size() < 4)
  {
    terminateSession(QString("The vehicle opened %1 but did not report its size").arg(_remotePath));
    return;
  }

  // The server allocated the session; every read has to quote it back.
  _session = op.session;
  _haveSession = true;
  _opened = true;

  _fileSize = static_cast<qint64>(readLE32(payload, 0));
  if (_fileSize <= 0)
  {
    terminateSession(QString("%1 is empty on the vehicle").arg(_remotePath));
    return;
  }

  _contents = QByteArray(static_cast<int>(_fileSize), Qt::Uninitialized);
  _totalChunks = static_cast<int>((_fileSize + kReadChunkSize - 1) / kReadChunkSize);
  for (int i = 0; i < _totalChunks; ++i)
  {
    _pendingChunks.insert(i);
  }

  emit statusMessage(QString("Downloading %1 (%2 kB)...").arg(_remotePath).arg((_fileSize + 1023) / 1024));
  emit progress(0, _fileSize);
  sendMoreReads();
}

void MavftpDownloader::handleReadReply(const OpHeader& op, const QByteArray& payload)
{
  if (!_opened)
  {
    return;
  }

  const int index = static_cast<int>(op.offset / kReadChunkSize);

  if (op.opcode != static_cast<quint8>(Opcode::Ack))
  {
    // End of file where one is expected is not an error: a file whose
    // length is an exact multiple of the chunk size answers the read at
    // its end this way. Anything else is fatal - a read that keeps
    // failing would otherwise be retried until the overall timeout.
    const bool eof = op.opcode == static_cast<quint8>(Opcode::Nack) && !payload.isEmpty() &&
                      static_cast<quint8>(payload[0]) == 6;
    if (eof)
    {
      // There is nothing at this offset, so the file ends before it. The
      // chunks before it are still owed - only the ones past the end go.
      trimToSize(static_cast<qint64>(op.offset));
      if (_pendingChunks.isEmpty() && _inFlight.isEmpty())
      {
        finishDownload();
        return;
      }
      sendMoreReads();
      return;
    }
    terminateSession(QString("Reading %1 failed: %2").arg(_remotePath, describeError(op, payload)));
    return;
  }

  if (index < 0 || index >= _totalChunks)
  {
    return;  // a reply from before the current file was opened
  }
  // Already have it: a retry crossing with the original reply.
  if (!_inFlight.contains(index) && !_pendingChunks.contains(index))
  {
    return;
  }

  const qint64 offset = static_cast<qint64>(op.offset);
  const int length = std::min(static_cast<int>(payload.size()), static_cast<int>(_fileSize - offset));
  if (length > 0)
  {
    memcpy(_contents.data() + offset, payload.constData(), static_cast<size_t>(length));
    _receivedBytes += length;
  }

  _inFlight.remove(index);
  _pendingChunks.remove(index);
  emit progress(std::min(_receivedBytes, _fileSize), _fileSize);

  // A short read means the file ends here, whatever the size in the open
  // ack said. Only what lies past the end is dropped: chunks before it
  // that have not arrived are still owed, and clearing them here was what
  // once let a transfer with a lost reply "finish" full of holes.
  const int requested = static_cast<int>(std::min<qint64>(kReadChunkSize, _fileSize - offset));
  if (length < requested)
  {
    trimToSize(offset + length);
  }

  if (_pendingChunks.isEmpty() && _inFlight.isEmpty())
  {
    finishDownload();
    return;
  }
  sendMoreReads();
}

void MavftpDownloader::trimToSize(qint64 end)
{
  if (end >= _fileSize)
  {
    return;
  }
  _fileSize = std::max<qint64>(end, 0);
  _totalChunks = static_cast<int>((_fileSize + kReadChunkSize - 1) / kReadChunkSize);

  const auto pastEnd = [this](int index) { return index >= _totalChunks; };
  for (const int index : _pendingChunks.values())
  {
    if (pastEnd(index))
    {
      _pendingChunks.remove(index);
    }
  }
  for (const int index : _inFlight.keys())
  {
    if (pastEnd(index))
    {
      _inFlight.remove(index);
    }
  }
}

void MavftpDownloader::sendMoreReads()
{
  if (!_opened)
  {
    return;
  }

  // A request whose reply has not come back in time is asked for again -
  // it was lost, or the server dropped it under load. Timed per chunk, so
  // one lost reply does not wait for the whole window to go quiet.
  const qint64 now = _overallTimer.elapsed();
  for (auto it = _inFlight.begin(); it != _inFlight.end();)
  {
    if (now - it.value() > kChunkRetryMs)
    {
      _pendingChunks.insert(it.key());
      it = _inFlight.erase(it);
    }
    else
    {
      ++it;
    }
  }

  if (_pendingChunks.isEmpty())
  {
    return;
  }

  // In order: the server reads a file sequentially too, and asking for the
  // chunks in order is what lets its own read-ahead help.
  QList<int> next = _pendingChunks.values();
  std::sort(next.begin(), next.end());

  const int room = kReadWindowSize - _inFlight.size();
  for (int i = 0; i < std::min(room, static_cast<int>(next.size())); ++i)
  {
    const int index = next[i];
    const qint64 offset = static_cast<qint64>(index) * kReadChunkSize;
    const int size = static_cast<int>(std::min<qint64>(kReadChunkSize, _fileSize - offset));

    sendOp(Opcode::ReadFile, static_cast<quint8>(size), static_cast<quint32>(offset), QByteArray());

    _pendingChunks.remove(index);
    _inFlight.insert(index, now);
  }
}

void MavftpDownloader::finishDownload()
{
  // The size in the open ack is what the buffer was sized to; a file that
  // ended early is trimmed rather than padded with whatever was in the
  // uninitialised tail.
  QByteArray contents = _contents;
  if (_receivedBytes < _fileSize)
  {
    contents.truncate(static_cast<int>(_receivedBytes));
  }

  emit progress(contents.size(), contents.size());
  emit statusMessage(QString("Downloaded %1 (%2 bytes)").arg(_remotePath).arg(contents.size()));

  terminateSession(QString());
  emit finished(contents);
}

void MavftpDownloader::terminateSession(const QString& errorMessage)
{
  if (_haveSession)
  {
    sendOp(Opcode::TerminateSession, 0, 0, QByteArray());
  }

  _idleTimer->stop();
  _downloading = false;
  _opened = false;
  _haveSession = false;
  _pendingChunks.clear();
  _inFlight.clear();

  if (!errorMessage.isEmpty())
  {
    emit error(errorMessage);
  }
}

void MavftpDownloader::onIdleTick()
{
  if (!_downloading)
  {
    return;
  }

  if (_overallTimer.elapsed() > kOverallTimeoutMs)
  {
    terminateSession(QString("Downloading %1 timed out").arg(_remotePath));
    return;
  }
  if (_lastReplyTimer.elapsed() > kStallTimeoutMs)
  {
    terminateSession(_opened ? QString("The vehicle stopped answering while reading %1").arg(_remotePath)
                              : QString("The vehicle did not answer a request for %1").arg(_remotePath));
    return;
  }

  if (!_opened)
  {
    // The open request itself can be lost. Re-asking is safe: the server
    // hands out a new session and the first ack to arrive is the one used.
    const QByteArray encodedPath = _remotePath.toLatin1();
    sendOp(Opcode::OpenFileRO, static_cast<quint8>(encodedPath.size()), 0, encodedPath);
    return;
  }

  sendMoreReads();
}

QString MavftpDownloader::describeError(const OpHeader& op, const QByteArray& payload)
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
