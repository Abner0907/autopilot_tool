#pragma once

#include <QElapsedTimer>
#include <QFile>
#include <QObject>
#include <QSet>
#include <QString>

#include "mavlink_receiver.h"

class QTimer;

// MAVLink FTP (https://mavlink.io/en/services/ftp.html) file upload, ported
// from pymavlink's MAVFTP class in mavftp_gui.py/mavftp.py - specifically
// just the "put" path used by that GUI's "ESC File Transfer" section to push
// firmware files onto the vehicle's SD card before running the ESC Update
// quick command. Only upload is implemented (matching that one feature);
// list/get/rename/remove/crc/burst-read from the reference are all out of
// scope here.
//
// Protocol shape: CreateFile (remote path) -> windowed WriteFile chunks
// (round-robin over any not-yet-acked block, matching __send_more_writes'
// simple loss-recovery heuristic rather than per-block retry tracking) ->
// TerminateSession once every block is acked. A QTimer stands in for
// mavftp.py's __idle_task, periodically re-invoking the same "send more
// writes" step so a lost ack doesn't stall the transfer.
class MavftpUploader : public QObject
{
  Q_OBJECT
public:
  explicit MavftpUploader(MavlinkReceiver* receiver, QObject* parent = nullptr);

  // remoteFilename should already include the target directory (e.g.
  // "/fs/microsd/dp1000_ESC_GD.bin") - the ESC File Transfer panel's fixed
  // "/fs/microsd/" prefix is applied by the caller, matching upload_file's
  // remote_path.rstrip('/') + '/' + remote_filename.
  void uploadFile(const QString& localPath, const QString& remoteFilename);
  void cancel();

  bool isUploading() const { return _uploading; }

signals:
  void statusMessage(const QString& message);
  // completedBlocks/totalBlocks - real ack-based progress (write_acks/
  // write_total in mavftp.py) rather than mavftp_gui.py's indeterminate
  // spinner (it doesn't wire up cmd_put's progress_callback).
  void progress(int completedBlocks, int totalBlocks);
  void finished();
  void error(const QString& message);

private slots:
  void onFtpPayloadReceived(const QByteArray& payload);
  void onIdleTick();

private:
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
  void sendMoreWrites();
  void handleCreateFileReply(const OpHeader& op, const QByteArray& payload);
  void handleWriteReply(const OpHeader& op, const QByteArray& payload);
  void finishUpload();
  void terminateSession(const QString& errorMessage);  // empty errorMessage: clean finish
  static QString describeError(const OpHeader& op, const QByteArray& payload);

  MavlinkReceiver* _receiver;
  QTimer* _idleTimer;

  quint16 _seq = 0;
  quint8 _session = 0;
  Opcode _lastSentOpcode = Opcode::None;
  quint16 _lastSentSeq = 0;

  bool _uploading = false;
  QFile _file;
  QString _remoteFilename;

  static constexpr int kWriteBlockSize = 80;   // matches mavftp.py's default write_size setting
  static constexpr int kWriteWindowSize = 5;   // matches mavftp.py's default write_qsize setting
  static constexpr int kIdleIntervalMs = 100;
  static constexpr double kMinRetryIntervalSecs = 0.2;
  static constexpr double kMaxRetryIntervalSecs = 1.0;

  qint64 _fileSize = 0;
  int _totalBlocks = 0;
  QSet<int> _pendingBlocks;  // blocks not yet acked
  int _writeIdx = 0;         // round-robin cursor into _pendingBlocks
  int _writeRecvIdx = -1;    // block index of the last WriteFile ack received
  int _writeAcks = 0;
  int _writeInFlight = 0;
  QElapsedTimer _writeLastSendTimer;
  bool _hasWriteLastSend = false;

  double _rttSecs = 0.5;  // smoothed round-trip time, matches mavftp.py's self.rtt
  QElapsedTimer _lastOpTimer;

  QElapsedTimer _overallTimer;
  static constexpr qint64 kOverallTimeoutMs = 500'000;  // matches mavftp_gui.py's process_ftp_reply("put", timeout=500)
};
