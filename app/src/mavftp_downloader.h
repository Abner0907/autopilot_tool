#pragma once

#include <QByteArray>
#include <QElapsedTimer>
#include <QHash>
#include <QObject>
#include <QSet>
#include <QString>

#include "mavlink_receiver.h"

class QTimer;

// MAVLink FTP (https://mavlink.io/en/services/ftp.html) file download - the
// "get" half of what MavftpUploader does for "put", over the same live link
// (serial, UDP or TCP), and modelled on pymavlink's MAVFTP cmd_get in
// mavftp.py.
//
// What it exists for: PX4 keeps the parameter metadata for the firmware
// actually running as /etc/extras/parameters.json.xz. Read over this, that
// file is what the Parameter Viewer describes parameters from, instead of
// the copy bundled with this application - which is a different PX4 version
// and knows nothing about a vendor's own parameters.
//
// Protocol shape: OpenFileRO (whose ack carries the file size and the
// session the server allocated) -> a window of ReadFile requests, each
// answered with the bytes at its offset -> TerminateSession. A timer
// re-sends whatever has not come back, so a lost reply costs a retry rather
// than the transfer. Reads are windowed rather than burst (BurstReadFile):
// the same bytes cross the link either way, and this keeps the state
// machine to one that can be reasoned about.
class MavftpDownloader : public QObject
{
  Q_OBJECT
public:
  explicit MavftpDownloader(MavlinkReceiver* receiver, QObject* parent = nullptr);

  // remotePath is absolute, as the vehicle sees it - e.g.
  // "/etc/extras/parameters.json.xz".
  void downloadFile(const QString& remotePath);
  void cancel();

  bool isDownloading() const { return _downloading; }
  QString remotePath() const { return _remotePath; }

signals:
  void statusMessage(const QString& message);
  void progress(qint64 receivedBytes, qint64 totalBytes);
  // The whole file. Emitted once, and only when every byte arrived.
  void finished(const QByteArray& contents);
  void error(const QString& message);

private slots:
  void onFtpPayloadReceived(const QByteArray& payload);
  void onIdleTick();

private:
  // Same wire opcodes as MavftpUploader's; kept here rather than shared so
  // neither class has to be opened up to change the other.
  enum class Opcode : quint8
  {
    None = 0,
    TerminateSession = 1,
    ResetSessions = 2,
    ListDirectory = 3,
    OpenFileRO = 4,
    ReadFile = 5,
    CreateFile = 6,
    WriteFile = 7,
    RemoveFile = 8,
    CreateDirectory = 9,
    RemoveDirectory = 10,
    OpenFileWO = 11,
    TruncateFile = 12,
    Rename = 13,
    CalcFileCRC32 = 14,
    BurstReadFile = 15,
    Ack = 128,
    Nack = 129
  };

  struct OpHeader
  {
    quint16 seq = 0;
    quint8 session = 0;
    quint8 opcode = 0;
    quint8 size = 0;
    quint8 reqOpcode = 0;
    quint8 burstComplete = 0;
    quint32 offset = 0;
  };

  void sendOp(Opcode opcode, quint8 size, quint32 offset, const QByteArray& payload);
  void handleOpenReply(const OpHeader& op, const QByteArray& payload);
  void handleReadReply(const OpHeader& op, const QByteArray& payload);
  void sendMoreReads();
  void finishDownload();
  void terminateSession(const QString& errorMessage);  // empty errorMessage: clean finish
  static QString describeError(const OpHeader& op, const QByteArray& payload);

  MavlinkReceiver* _receiver;
  QTimer* _idleTimer;

  quint16 _seq = 0;
  quint8 _session = 0;
  bool _haveSession = false;

  bool _downloading = false;
  bool _opened = false;
  QString _remotePath;

  // The FILE_TRANSFER_PROTOCOL payload is 251 bytes, 12 of which are the
  // FTP header - so this is the largest read a reply can carry.
  static constexpr int kReadChunkSize = 239;
  static constexpr int kReadWindowSize = 8;
  static constexpr int kIdleIntervalMs = 100;
  // A chunk still missing this long after it was asked for is asked for
  // again. Generous, because the same link is carrying telemetry.
  static constexpr qint64 kChunkRetryMs = 700;
  static constexpr qint64 kOverallTimeoutMs = 120'000;
  // No reply at all to anything for this long means the vehicle is not
  // answering - a missing file is a NAK, but a wrong path on a server that
  // ignores it, or a link that dropped, is silence.
  static constexpr qint64 kStallTimeoutMs = 10'000;

  qint64 _fileSize = 0;
  int _totalChunks = 0;
  QByteArray _contents;
  QSet<int> _pendingChunks;        // chunks neither received nor in flight
  QHash<int, qint64> _inFlight;    // chunk -> when it was asked for, per chunk
                                    // rather than one timer for all of them,
                                    // so a single lost reply is retried while
                                    // the rest of the transfer keeps moving
  qint64 _receivedBytes = 0;
  QElapsedTimer _overallTimer;
  QElapsedTimer _lastReplyTimer;

  // Drops the chunks past `end` after a short read showed the file is
  // smaller than the open ack said.
  void trimToSize(qint64 end);
};
