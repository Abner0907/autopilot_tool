#pragma once

#include <QWidget>
#include <QMap>
#include <QVector>
#include <QFile>
#include <QElapsedTimer>

#include "mavlink_receiver.h"

class QTableWidget;
class QPushButton;
class QLabel;
class QCheckBox;

// Onboard log browser/downloader (LOG_ENTRY/LOG_REQUEST_LIST,
// LOG_DATA/LOG_REQUEST_DATA), modeled on LogDownloadController.cc in
// FlyDynamics3/QGC and mavftp_gui.py's Log Download window
// (open_log_download/download_logs): list the vehicle's onboard logs,
// pick some, download them to a chosen directory.
//
// Downloads happen sequentially, one log at a time, in fixed-size
// "chunks" (matching mavftp_gui.py's CHUNK_SIZE/MAVLINK_LOG_DATA_LEN
// windowed-request approach): request a chunk's worth of LOG_DATA, track
// which 90-byte bins within it have arrived, advance to the next chunk
// once complete, and re-request any still-missing bins if nothing new
// arrives for a couple of seconds (stall detection) - since MAVLink
// doesn't guarantee LOG_DATA delivery or ordering.
class LogDownloadWindow : public QWidget
{
  Q_OBJECT
public:
  explicit LogDownloadWindow(MavlinkReceiver* receiver, QWidget* parent = nullptr);

private slots:
  void onRefreshClicked();
  void onDownloadClicked();
  void onCancelClicked();
  // Deletes every log on the vehicle's SD card (LOG_ERASE), after a
  // confirmation the user has to type "yes" into rather than click
  // through.
  void onEraseAllClicked();
  void onLogEntryReceived(quint16 logId, quint32 size, quint32 timeUtc, quint16 numLogs, quint16 lastLogNum);
  void onLogDataReceived(quint16 logId, quint32 offset, const QByteArray& data);
  void onTick();

private:
  struct LogEntry
  {
    quint32 size = 0;
    quint32 timeUtc = 0;
  };

  struct DownloadState
  {
    quint16 logId = 0;
    quint32 size = 0;
    QFile file;
    quint32 chunkStart = 0;      // byte offset of the current chunk's start
    QVector<bool> chunkBins;     // which 90-byte bins within the current chunk have arrived
    quint32 bytesReceived = 0;
    QElapsedTimer lastProgressTimer;
    // Speed metering: one free-running clock for the whole download, sampled
    // on a fixed cadence so windows never overlap or leave gaps.
    QElapsedTimer elapsedTimer;    // never restarted; ms since this download began
    qint64 lastSampleMs = 0;       // elapsedTimer value at the last speed sample
    qint64 lastDisplayMs = 0;      // elapsedTimer value at the last status-text update
    quint32 bytesAtLastSample = 0;
    double smoothedKBps = -1.0;    // EMA of the sampled rate; <0 means "not seeded yet"
  };

  void updateRow(quint16 logId);
  int insertionRowForNewEntry(quint32 timeUtc) const;
  void startNextDownload();
  void requestCurrentChunk();
  void updateSpeedAndStatus();
  void finishCurrentDownload(bool success);
  static QString formatSize(quint32 bytes);
  static QString formatDate(quint32 timeUtc);

  MavlinkReceiver* _receiver;

  QTableWidget* _table;
  QPushButton* _refreshButton;
  QPushButton* _downloadButton;
  QPushButton* _cancelButton;
  QPushButton* _eraseButton;
  QLabel* _statusLabel;

  QMap<quint16, LogEntry> _entries;
  QMap<quint16, int> _rowForId;
  quint16 _expectedLogCount = 0;
  bool _hasExpectedLogCount = false;

  QString _saveDirectory;
  QVector<quint16> _downloadQueue;
  bool _hasActiveDownload = false;
  DownloadState _active;
  bool _cancelRequested = false;

  static constexpr quint32 kLogDataLen = 90;      // MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN
  static constexpr quint32 kChunkSize = 32768;     // matches mavftp_gui.py's CHUNK_SIZE
  static constexpr int kStallTimeoutMs = 2000;
  static constexpr int kSpeedSampleMs = 200;      // one speed sample per tick
  static constexpr int kSpeedDisplayMs = 500;     // how often the status text is rewritten
  static constexpr double kSpeedTauSec = 3.0;     // EMA time constant of the smoothed rate
};
