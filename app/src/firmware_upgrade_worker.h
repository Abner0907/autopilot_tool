#pragma once

#include <QObject>
#include <QString>
#include <QStringList>

#include <atomic>

class Bootloader;
class FirmwareImage;
class QThread;

// Runs the whole flash sequence on a worker QThread, following the same
// steps as mavftp's px_uploader-based mavftp_gui.py upload_firmware():
//
//   1. read the board id out of the firmware file
//   2. see if the selected port is already sitting in its bootloader
//   3. if not, send MAVLink/NSH reboot-to-bootloader commands at each
//      flight stack baud rate, wait, then re-scan every serial port for a
//      board that answers the bootloader protocol
//   4. compare the board id against the firmware's, giving the GUI a
//      chance to offer a forced flash on mismatch
//   5. erase / program / verify / reboot
//
// The Bootloader class blocks on serial I/O (waitForReadyRead loops) and
// the sequence sleeps for seconds at a time while the board re-enumerates,
// so this all has to happen off the GUI thread; FirmwareUpgradeWorker is
// the QObject that lives on that thread, FirmwareUpgradeController is the
// GUI-thread facade that owns the thread and relays its signals.
class FirmwareUpgradeController;

class FirmwareUpgradeWorker : public QObject
{
  Q_OBJECT
public:
  explicit FirmwareUpgradeWorker(FirmwareUpgradeController* controller, QObject* parent = nullptr);

  // Callable from the GUI thread while the worker is busy - a queued slot
  // would not be delivered until the (long, blocking) flash sequence
  // returned. Takes effect at the next phase/sleep boundary.
  void requestCancel() { _cancelRequested = true; }

signals:
  void updateProgress(int curr, int total);
  void foundBoardInfo(quint32 bootloaderVersion, quint32 boardId, quint32 flashSize);
  // The connected board's id doesn't match the firmware file's. The flash
  // is aborted; the GUI can ask the user and call flash() again with force
  // set, as upload_firmware()'s ask_force() does.
  void boardIdMismatch(quint32 boardId, quint32 firmwareBoardId);
  void error(const QString& errorString);
  void status(const QString& statusText);
  void eraseStarted();
  void eraseComplete();
  void flashComplete();

public slots:
  // Fetches the firmware file / port / force flag to use from the
  // controller - see the comment on FirmwareUpgradeController::flash() for
  // why they aren't passed as signal arguments.
  void flash();
  // Connected to QThread::started() so it runs on the worker thread; must
  // be a public slot rather than private since the connection is made from
  // FirmwareUpgradeController, which has no access to this class's private
  // members.
  void init();

private:
  // Opens `portName` and reads its board info, i.e. answers "is there a
  // bootloader on this port?". On success _bootloader is left open and
  // owned by this object; on failure nothing is left open.
  bool _openBootloader(const QString& portName, quint32& bootloaderVersion, quint32& boardId, quint32& flashSize);
  void _closeBootloader();
  // Reboots the board into its bootloader and scans the serial ports until
  // one answers. Returns the port it found the bootloader on, or an empty
  // string.
  QString _rebootAndFindBootloader(const QString& selectedPort, quint32& bootloaderVersion, quint32& boardId,
                                   quint32& flashSize);
  // Ports to probe for a bootloader, known flashable boards first.
  static QStringList _candidatePorts();
  static bool _isSiKRadioPort(const QString& portName);
  bool _erase();
  // Interruptible sleep; returns false if a cancel came in.
  bool _sleep(int ms);
  // true if a cancel came in; emits the "cancelled" error and tears the
  // bootloader connection down when it has.
  bool _cancelled();

  FirmwareUpgradeController* _controller;
  Bootloader* _bootloader = nullptr;
  // Why the last _openBootloader()/reboot attempt failed - kept around
  // because the Bootloader object itself is destroyed on failure, and
  // "port is busy" is the one failure worth telling the user about
  // verbatim.
  QString _lastOpenError;
  QString _lastRebootError;
  std::atomic<bool> _cancelRequested{false};

  // Baud rates a running flight stack may be listening on, tried in turn
  // when sending the reboot command (px_uploader.py's --baud-flightstack).
  static const int kFlightStackBauds[2];
  static const int kRebootSettleMs = 5000;
  static const int kScanAttempts = 15;
  static const int kScanIntervalMs = 1500;
};

// GUI-thread facade: owns the worker thread, forwards commands to it and
// relays its signals back out. Create one per flash session (e.g. one per
// open of the Firmware Upgrade window).
class FirmwareUpgradeController : public QObject
{
  Q_OBJECT
public:
  explicit FirmwareUpgradeController(QObject* parent = nullptr);
  ~FirmwareUpgradeController() override;

  // Runs the full detect + flash sequence. `portName` is where the board
  // is expected to be right now (either already in its bootloader or
  // running the flight stack); after a reboot into the bootloader it may
  // well re-enumerate on a different port, which the worker handles.
  //     force: flash even if the board id doesn't match the firmware's.
  //
  // The arguments are stashed in members rather than passed as signal
  // arguments, mirroring QGroundControl's
  // PX4FirmwareUpgradeThreadController::flash(); reading them back after
  // the (argument-less) _flashOnThread() signal is delivered is race-free
  // because Qt's queued signal delivery is itself a happens-before edge.
  void flash(const QString& firmwareFile, const QString& portName, bool force);
  void cancel();

  QString firmwareFile() const { return _firmwareFile; }
  QString portName() const { return _portName; }
  bool force() const { return _force; }

signals:
  void foundBoardInfo(quint32 bootloaderVersion, quint32 boardId, quint32 flashSize);
  void boardIdMismatch(quint32 boardId, quint32 firmwareBoardId);
  void error(const QString& errorString);
  void status(const QString& statusText);
  void eraseStarted();
  void eraseComplete();
  void flashComplete();
  void updateProgress(int curr, int total);

  // Internal signal used to invoke the worker on its own thread
  void _flashOnThread();

private:
  FirmwareUpgradeWorker* _worker = nullptr;
  QThread* _workerThread = nullptr;
  QString _firmwareFile;
  QString _portName;
  bool _force = false;
};
