#include "firmware_upgrade_worker.h"

#include "firmware_board_info.h"
#include "firmware_bootloader.h"
#include "firmware_image.h"

#include <QSerialPortInfo>
#include <QThread>

// ---------------------------------------------------------------------
// FirmwareUpgradeWorker - lives on the worker QThread
// ---------------------------------------------------------------------

const int FirmwareUpgradeWorker::kFlightStackBauds[2] = {57600, 115200};

FirmwareUpgradeWorker::FirmwareUpgradeWorker(FirmwareUpgradeController* controller, QObject* parent)
    : QObject(parent), _controller(controller)
{
}

void FirmwareUpgradeWorker::init() {}

bool FirmwareUpgradeWorker::_sleep(int ms)
{
  const int kStepMs = 100;
  for (int elapsed = 0; elapsed < ms; elapsed += kStepMs)
  {
    if (_cancelRequested)
    {
      return false;
    }
    QThread::msleep(static_cast<unsigned long>(qMin(kStepMs, ms - elapsed)));
  }
  return !_cancelRequested;
}

bool FirmwareUpgradeWorker::_cancelled()
{
  if (!_cancelRequested)
  {
    return false;
  }
  _closeBootloader();
  emit error(tr("Cancelled."));
  return true;
}

void FirmwareUpgradeWorker::_closeBootloader()
{
  if (_bootloader)
  {
    _bootloader->close();
    _bootloader->deleteLater();
    _bootloader = nullptr;
  }
}

bool FirmwareUpgradeWorker::_isSiKRadioPort(const QString& portName)
{
  for (const QSerialPortInfo& info : QSerialPortInfo::availablePorts())
  {
    if (info.portName() != portName)
    {
      continue;
    }
    FirmwareBoardInfo::BoardType boardType;
    QString name;
    FirmwareBoardInfo::getBoardInfo(info, boardType, name);
    return boardType == FirmwareBoardInfo::BoardType::SiKRadio;
  }
  return false;
}

QStringList FirmwareUpgradeWorker::_candidatePorts()
{
  QStringList known;
  QStringList others;
  for (const QSerialPortInfo& info : QSerialPortInfo::availablePorts())
  {
    if (FirmwareBoardInfo::canFlash(info))
    {
      known.append(info.portName());
    }
    else
    {
      others.append(info.portName());
    }
  }
  // Boards we recognize by USB id first, but unknown ports are still worth
  // probing: a board in bootloader mode can enumerate with an id that
  // isn't in the table.
  return known + others;
}

bool FirmwareUpgradeWorker::_openBootloader(const QString& portName, quint32& bootloaderVersion, quint32& boardId,
                                            quint32& flashSize)
{
  _closeBootloader();

  _bootloader = new Bootloader(_isSiKRadioPort(portName), this);
  connect(_bootloader, &Bootloader::updateProgress, this, &FirmwareUpgradeWorker::updateProgress);

  if (_bootloader->open(portName) && _bootloader->getBoardInfo(bootloaderVersion, boardId, flashSize))
  {
    _lastOpenError.clear();
    return true;
  }

  _lastOpenError = _bootloader->errorString();
  _closeBootloader();
  return false;
}

QString FirmwareUpgradeWorker::_rebootAndFindBootloader(const QString& selectedPort, quint32& bootloaderVersion,
                                                       quint32& boardId, quint32& flashSize)
{
  if (!selectedPort.isEmpty())
  {
    emit status(tr("Sending reboot command to the flight controller on %1...").arg(selectedPort));
    for (int baud : kFlightStackBauds)
    {
      QString errorString;
      if (Bootloader::sendRebootToBootloader(selectedPort, baud, errorString))
      {
        emit status(tr("Reboot command sent at %1 baud").arg(baud));
      }
      else
      {
        // Can simply mean the board already dropped off the bus after the
        // previous baud rate's reboot - the port scan below is what decides
        // whether the reboot worked. A port that is still there but can't be
        // opened is a different story, so keep the message for the final
        // error.
        _lastRebootError = errorString;
        emit status(tr("Could not send reboot command at %1 baud: %2").arg(baud).arg(errorString));
        break;
      }
    }

    emit status(tr("Waiting for the board to reboot..."));
    if (!_sleep(kRebootSettleMs))
    {
      return QString();
    }
  }

  for (int attempt = 1; attempt <= kScanAttempts; attempt++)
  {
    if (_cancelRequested)
    {
      return QString();
    }

    emit status(tr("Scanning for bootloader... attempt %1/%2").arg(attempt).arg(kScanAttempts));

    for (const QString& portName : _candidatePorts())
    {
      if (_openBootloader(portName, bootloaderVersion, boardId, flashSize))
      {
        emit status(tr("Bootloader found on %1").arg(portName));
        return portName;
      }
    }

    if (!_sleep(kScanIntervalMs))
    {
      return QString();
    }
  }

  return QString();
}

void FirmwareUpgradeWorker::flash()
{
  _cancelRequested = false;

  const QString firmwareFile = _controller->firmwareFile();
  const QString selectedPort = _controller->portName();
  const bool force = _controller->force();
  _lastOpenError.clear();
  _lastRebootError.clear();

  // Read the firmware's board id up front (as upload_firmware() loads the
  // firmware before touching the board), so a mismatch can be reported
  // before anything is erased.
  quint32 firmwareBoardId = 0;
  const bool haveFirmwareBoardId = FirmwareImage::peekBoardId(firmwareFile, firmwareBoardId);
  if (haveFirmwareBoardId)
  {
    emit status(tr("Firmware file board id: %1").arg(firmwareBoardId));
  }

  quint32 bootloaderVersion = 0;
  quint32 boardId = 0;
  quint32 flashSize = 0;
  QString bootloaderPort;

  if (!selectedPort.isEmpty())
  {
    emit status(tr("Checking if the bootloader is already active on %1...").arg(selectedPort));
    if (_openBootloader(selectedPort, bootloaderVersion, boardId, flashSize))
    {
      emit status(tr("Bootloader already active on %1").arg(selectedPort));
      bootloaderPort = selectedPort;
    }
    else
    {
      emit status(tr("Bootloader not active on %1 (%2), rebooting the board into its bootloader...")
                      .arg(selectedPort, _lastOpenError));
    }
  }

  if (bootloaderPort.isEmpty())
  {
    bootloaderPort = _rebootAndFindBootloader(selectedPort, bootloaderVersion, boardId, flashSize);
  }

  if (_cancelled())
  {
    return;
  }

  if (bootloaderPort.isEmpty())
  {
    if (!_lastRebootError.isEmpty() && !QSerialPortInfo(selectedPort).isNull())
    {
      // The port never went away, so the reboot command never got out:
      // something else still owns the device.
      emit error(tr("Could not open %1 to reboot the board: %2\n"
                    "\n"
                    "The port is still present, so another application - or this tool's own MAVLink "
                    "connection - most likely still has it open. Close it and try again.")
                     .arg(selectedPort, _lastRebootError));
      return;
    }

    emit error(tr("Could not detect a bootloader on any port after sending reboot commands.\n"
                  "\n"
                  "The automatic reboot may have failed. Please try manually:\n"
                  "  1. Unplug the USB cable\n"
                  "  2. Hold the boot/flash button on the flight controller\n"
                  "  3. Plug the USB cable back in while holding the button\n"
                  "  4. Release the button after 2 seconds\n"
                  "  5. Click Flash again\n"
                  "\n"
                  "Also make sure nothing else (this tool's own MAVLink connection, QGroundControl, ...) "
                  "still has the board's serial port open."));
    return;
  }

  emit foundBoardInfo(bootloaderVersion, boardId, flashSize);

  if (haveFirmwareBoardId && !FirmwareImage::isCompatible(boardId, firmwareBoardId) && !force)
  {
    // Let go of the port so the retry-with-force can reopen it.
    _closeBootloader();
    emit boardIdMismatch(boardId, firmwareBoardId);
    return;
  }
  if (force)
  {
    emit status(tr("Force flash enabled - skipping the board id check"));
  }

  emit status(tr("Loading firmware file..."));
  FirmwareImage image;
  connect(&image, &FirmwareImage::statusMessage, this, &FirmwareUpgradeWorker::status);
  if (!image.load(firmwareFile, boardId, force))
  {
    _closeBootloader();
    emit error(tr("Unable to load firmware file - see the messages above."));
    return;
  }
  if (flashSize > 0 && image.imageSize() > flashSize)
  {
    _closeBootloader();
    emit error(tr("Firmware image is too large for this board: %1 bytes > %2 bytes of flash")
                   .arg(image.imageSize())
                   .arg(flashSize));
    return;
  }

  if (_cancelled())
  {
    return;
  }

  if (!_bootloader->initFlashSequence())
  {
    emit error(_bootloader->errorString());
    _closeBootloader();
    return;
  }

  // Erase/program/verify all report failure the same way: leave the error
  // on the bootloader, then reboot the (now half-flashed) board so it at
  // least comes back on the bus for a retry.
  const auto flashPhases = [this, &image]()
  {
    // No cancel checks past this point: once the chip is erased, stopping
    // half way would leave the board without a usable image.
    if (!_erase())
    {
      return false;
    }

    emit status(tr("Programming new version..."));
    if (!_bootloader->program(&image))
    {
      return false;
    }
    emit status(tr("Program complete"));

    emit status(tr("Verifying program..."));
    if (!_bootloader->verify(&image))
    {
      return false;
    }
    emit status(tr("Verify complete"));
    return true;
  };

  if (!flashPhases())
  {
    emit error(_bootloader->errorString());
    _bootloader->reboot();
    _closeBootloader();
    return;
  }

  emit status(tr("Rebooting board"));
  _bootloader->reboot();
  _closeBootloader();

  emit flashComplete();
}

bool FirmwareUpgradeWorker::_erase()
{
  emit eraseStarted();
  emit status(tr("Erasing previous program..."));

  if (_bootloader->erase())
  {
    emit status(tr("Erase complete"));
    emit eraseComplete();
    return true;
  }
  return false;
}

// ---------------------------------------------------------------------
// FirmwareUpgradeController - lives on the GUI thread
// ---------------------------------------------------------------------

FirmwareUpgradeController::FirmwareUpgradeController(QObject* parent) : QObject(parent)
{
  _worker = new FirmwareUpgradeWorker(this);
  _workerThread = new QThread(this);
  _worker->moveToThread(_workerThread);

  connect(_workerThread, &QThread::started, _worker, &FirmwareUpgradeWorker::init);

  connect(this, &FirmwareUpgradeController::_flashOnThread, _worker, &FirmwareUpgradeWorker::flash);

  connect(_worker, &FirmwareUpgradeWorker::updateProgress, this, &FirmwareUpgradeController::updateProgress);
  connect(_worker, &FirmwareUpgradeWorker::foundBoardInfo, this, &FirmwareUpgradeController::foundBoardInfo);
  connect(_worker, &FirmwareUpgradeWorker::boardIdMismatch, this, &FirmwareUpgradeController::boardIdMismatch);
  connect(_worker, &FirmwareUpgradeWorker::error, this, &FirmwareUpgradeController::error);
  connect(_worker, &FirmwareUpgradeWorker::status, this, &FirmwareUpgradeController::status);
  connect(_worker, &FirmwareUpgradeWorker::eraseStarted, this, &FirmwareUpgradeController::eraseStarted);
  connect(_worker, &FirmwareUpgradeWorker::eraseComplete, this, &FirmwareUpgradeController::eraseComplete);
  connect(_worker, &FirmwareUpgradeWorker::flashComplete, this, &FirmwareUpgradeController::flashComplete);

  _workerThread->start();
}

FirmwareUpgradeController::~FirmwareUpgradeController()
{
  // The worker only checks for cancellation between phases, so a flash
  // that is mid-erase still has to run to completion here - interrupting
  // it would leave the board with a half-written image.
  _worker->requestCancel();
  _workerThread->quit();
  _workerThread->wait();
  delete _worker;
}

void FirmwareUpgradeController::cancel() { _worker->requestCancel(); }

void FirmwareUpgradeController::flash(const QString& firmwareFile, const QString& portName, bool force)
{
  _firmwareFile = firmwareFile;
  _portName = portName;
  _force = force;
  emit _flashOnThread();
}
