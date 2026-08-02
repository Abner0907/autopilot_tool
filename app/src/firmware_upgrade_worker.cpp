#include "firmware_upgrade_worker.h"

#include "firmware_board_info.h"
#include "firmware_bootloader.h"
#include "firmware_image.h"

#include <QSerialPortInfo>
#include <QThread>
#include <QTimer>

// ---------------------------------------------------------------------
// FirmwareUpgradeWorker - lives on the worker QThread
// ---------------------------------------------------------------------

FirmwareUpgradeWorker::FirmwareUpgradeWorker(FirmwareUpgradeController* controller, QObject* parent)
    : QObject(parent), _controller(controller)
{
}

void FirmwareUpgradeWorker::init()
{
  // Created here (not in the constructor) so it lives on the worker thread.
  _findBoardTimer = new QTimer(this);
  _findBoardTimer->setSingleShot(true);
  _findBoardTimer->setInterval(500);
  connect(_findBoardTimer, &QTimer::timeout, this, &FirmwareUpgradeWorker::_findBoardOnce);
}

void FirmwareUpgradeWorker::cancel()
{
  if (_bootloader)
  {
    _bootloader->reboot();
    _bootloader->close();
    _bootloader->deleteLater();
    _bootloader = nullptr;
  }
}

void FirmwareUpgradeWorker::startFindBoardLoop()
{
  _foundBoard = false;
  _findBoardFirstAttempt = true;
  _findBoardOnce();
}

void FirmwareUpgradeWorker::_findBoardOnce()
{
  QString portName;
  QString boardName;
  bool isSiKRadio = false;

  if (_findBoardFromPorts(portName, boardName, isSiKRadio))
  {
    if (!_foundBoard)
    {
      _foundBoard = true;
      _foundBoardPortName = portName;
      emit foundBoard(_findBoardFirstAttempt, portName, boardName, isSiKRadio);
      if (!_findBoardFirstAttempt)
      {
        _bootloader = new Bootloader(isSiKRadio, this);
        connect(_bootloader, &Bootloader::updateProgress, this, &FirmwareUpgradeWorker::updateProgress);

        if (_bootloader->open(portName))
        {
          quint32 bootloaderVersion;
          quint32 boardId;
          quint32 flashSize;
          if (_bootloader->getBoardInfo(bootloaderVersion, boardId, flashSize))
          {
            emit foundBoardInfo(bootloaderVersion, boardId, flashSize);
          }
          else
          {
            emit error(_bootloader->errorString());
          }
        }
        else
        {
          emit error(_bootloader->errorString());
        }
        return;
      }
    }
  }
  else
  {
    if (_foundBoard)
    {
      _foundBoard = false;
      emit boardGone();
    }
    else if (_findBoardFirstAttempt)
    {
      emit noBoardFound();
    }
  }

  _findBoardFirstAttempt = false;
  _findBoardTimer->start();
}

bool FirmwareUpgradeWorker::_findBoardFromPorts(QString& portName, QString& boardName, bool& isSiKRadio)
{
  const auto ports = QSerialPortInfo::availablePorts();
  for (const QSerialPortInfo& info : ports)
  {
    if (FirmwareBoardInfo::canFlash(info))
    {
      FirmwareBoardInfo::BoardType boardType;
      QString name;
      FirmwareBoardInfo::getBoardInfo(info, boardType, name);

      portName = info.portName();
      boardName = name;
      isSiKRadio = (boardType == FirmwareBoardInfo::BoardType::SiKRadio);
      return true;
    }
  }
  return false;
}

void FirmwareUpgradeWorker::reboot()
{
  if (_bootloader)
  {
    _bootloader->reboot();
  }
}

void FirmwareUpgradeWorker::flash()
{
  if (!_bootloader)
  {
    emit error(tr("No board connected"));
    return;
  }

  if (!_bootloader->initFlashSequence())
  {
    emit error(_bootloader->errorString());
    return;
  }

  const FirmwareImage* image = _controller->image();

  if (_erase())
  {
    emit status(tr("Programming new version..."));

    if (_bootloader->program(image))
    {
      emit status(tr("Program complete"));
    }
    else
    {
      goto Error;
    }

    emit status(tr("Verifying program..."));

    if (_bootloader->verify(image))
    {
      emit status(tr("Verify complete"));
    }
    else
    {
      goto Error;
    }
  }

  emit status(tr("Rebooting board"));
  reboot();

  _bootloader->close();
  _bootloader->deleteLater();
  _bootloader = nullptr;

  emit flashComplete();

  return;

Error:
  emit error(_bootloader->errorString());
  reboot();
  _bootloader->close();
  _bootloader->deleteLater();
  _bootloader = nullptr;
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
  else
  {
    emit error(_bootloader->errorString());
    return false;
  }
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

  connect(this, &FirmwareUpgradeController::_startFindBoardLoopOnThread, _worker,
          &FirmwareUpgradeWorker::startFindBoardLoop);
  connect(this, &FirmwareUpgradeController::_rebootOnThread, _worker, &FirmwareUpgradeWorker::reboot);
  connect(this, &FirmwareUpgradeController::_flashOnThread, _worker, &FirmwareUpgradeWorker::flash);
  connect(this, &FirmwareUpgradeController::_cancelOnThread, _worker, &FirmwareUpgradeWorker::cancel);

  connect(_worker, &FirmwareUpgradeWorker::updateProgress, this, &FirmwareUpgradeController::updateProgress);
  connect(_worker, &FirmwareUpgradeWorker::foundBoard, this, &FirmwareUpgradeController::foundBoard);
  connect(_worker, &FirmwareUpgradeWorker::noBoardFound, this, &FirmwareUpgradeController::noBoardFound);
  connect(_worker, &FirmwareUpgradeWorker::boardGone, this, &FirmwareUpgradeController::boardGone);
  connect(_worker, &FirmwareUpgradeWorker::foundBoardInfo, this, &FirmwareUpgradeController::foundBoardInfo);
  connect(_worker, &FirmwareUpgradeWorker::error, this, &FirmwareUpgradeController::error);
  connect(_worker, &FirmwareUpgradeWorker::status, this, &FirmwareUpgradeController::status);
  connect(_worker, &FirmwareUpgradeWorker::eraseStarted, this, &FirmwareUpgradeController::eraseStarted);
  connect(_worker, &FirmwareUpgradeWorker::eraseComplete, this, &FirmwareUpgradeController::eraseComplete);
  connect(_worker, &FirmwareUpgradeWorker::flashComplete, this, &FirmwareUpgradeController::flashComplete);

  _workerThread->start();
}

FirmwareUpgradeController::~FirmwareUpgradeController()
{
  _workerThread->quit();
  _workerThread->wait();
  delete _worker;
}

void FirmwareUpgradeController::startFindBoardLoop() { emit _startFindBoardLoopOnThread(); }

void FirmwareUpgradeController::cancel() { emit _cancelOnThread(); }

void FirmwareUpgradeController::reboot() { emit _rebootOnThread(); }

void FirmwareUpgradeController::flash(const FirmwareImage* image)
{
  _image = image;
  emit _flashOnThread();
}
