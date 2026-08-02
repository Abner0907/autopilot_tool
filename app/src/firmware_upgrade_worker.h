#pragma once

#include <QObject>
#include <QString>

class Bootloader;
class FirmwareImage;
class QThread;
class QTimer;

// Runs board search + the actual bootloader flash sequence on a worker
// QThread, ported from QGroundControl's
// Vehicle/VehicleSetup/PX4FirmwareUpgradeThread.cc/h. The Bootloader class
// blocks on serial I/O (waitForReadyRead loops), so this all has to happen
// off the GUI thread; FirmwareUpgradeWorker is the QObject that actually
// lives on that thread, FirmwareUpgradeController is the GUI-thread facade
// that owns the thread and relays its signals.
class FirmwareUpgradeController;

class FirmwareUpgradeWorker : public QObject
{
  Q_OBJECT
public:
  explicit FirmwareUpgradeWorker(FirmwareUpgradeController* controller, QObject* parent = nullptr);

signals:
  void updateProgress(int curr, int total);
  // firstAttempt: true if this board was already plugged in when the search loop started
  // (the caller should ask the user to unplug/replug rather than flash it immediately).
  void foundBoard(bool firstAttempt, const QString& portName, const QString& boardName, bool isSiKRadio);
  void noBoardFound();
  void boardGone();
  void foundBoardInfo(quint32 bootloaderVersion, quint32 boardId, quint32 flashSize);
  void error(const QString& errorString);
  void status(const QString& statusText);
  void eraseStarted();
  void eraseComplete();
  void flashComplete();

public slots:
  void startFindBoardLoop();
  void reboot();
  // Fetches the image to flash from _controller->image() - see the comment
  // on FirmwareUpgradeController::flash() for why it isn't passed as a
  // signal argument.
  void flash();
  void cancel();
  // Connected to QThread::started() so it runs on the worker thread; must
  // be a public slot rather than private since the connection is made from
  // FirmwareUpgradeController, which has no access to this class's private
  // members.
  void init();

private slots:
  void _findBoardOnce();

private:
  bool _findBoardFromPorts(QString& portName, QString& boardName, bool& isSiKRadio);
  bool _erase();

  FirmwareUpgradeController* _controller;
  Bootloader* _bootloader = nullptr;
  QTimer* _findBoardTimer = nullptr;
  bool _foundBoard = false;
  bool _findBoardFirstAttempt = true;
  QString _foundBoardPortName;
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

  void startFindBoardLoop();
  void cancel();
  void reboot();

  // Caller must keep `image` alive until flashComplete()/error() fires.
  // The pointer is stashed in _image rather than passed as a signal
  // argument, since queued cross-thread signal args need to be registered
  // with qRegisterMetaType; storing it as a plain member and reading it
  // back after the (argument-less) _flashOnThread() signal is delivered is
  // race-free because Qt's queued signal delivery is itself a
  // happens-before edge, exactly as QGroundControl's
  // PX4FirmwareUpgradeThreadController::flash() does.
  void flash(const FirmwareImage* image);
  const FirmwareImage* image() const { return _image; }

signals:
  void foundBoard(bool firstAttempt, const QString& portName, const QString& boardName, bool isSiKRadio);
  void noBoardFound();
  void boardGone();
  void foundBoardInfo(quint32 bootloaderVersion, quint32 boardId, quint32 flashSize);
  void error(const QString& errorString);
  void status(const QString& statusText);
  void eraseStarted();
  void eraseComplete();
  void flashComplete();
  void updateProgress(int curr, int total);

  // Internal signals used to invoke the worker on its own thread
  void _startFindBoardLoopOnThread();
  void _rebootOnThread();
  void _flashOnThread();
  void _cancelOnThread();

private:
  FirmwareUpgradeWorker* _worker = nullptr;
  QThread* _workerThread = nullptr;
  const FirmwareImage* _image = nullptr;
};
