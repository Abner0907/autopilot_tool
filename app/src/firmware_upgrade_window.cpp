#include "firmware_upgrade_window.h"

#include "firmware_image.h"
#include "firmware_upgrade_worker.h"

#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QVBoxLayout>

FirmwareUpgradeWindow::FirmwareUpgradeWindow(QWidget* parent) : QWidget(parent)
{
  setWindowTitle("Firmware Upgrade");
  setWindowFlag(Qt::Window);
  resize(700, 550);

  auto* layout = new QVBoxLayout(this);

  auto* introLabel = new QLabel(
      "Flash firmware onto a Pixhawk board or SiK radio connected over USB.\n"
      "All existing MAVLink connections to the vehicle must be disconnected first - "
      "if the board's serial port is already in use, opening it here will fail with an error below.\n"
      "If the board is already plugged in, unplug and replug it once this window is open.",
      this);
  introLabel->setWordWrap(true);
  layout->addWidget(introLabel);

  auto* fileRow = new QHBoxLayout;
  _selectFileButton = new QPushButton("Select Firmware File...", this);
  connect(_selectFileButton, &QPushButton::clicked, this, &FirmwareUpgradeWindow::onSelectFileClicked);
  fileRow->addWidget(_selectFileButton);

  _selectedFileLabel = new QLabel("No firmware file selected.", this);
  fileRow->addWidget(_selectedFileLabel, /*stretch=*/1);
  layout->addLayout(fileRow);

  _statusLabel = new QLabel("Searching for a board in bootloader mode...", this);
  layout->addWidget(_statusLabel);

  _progressBar = new QProgressBar(this);
  _progressBar->setRange(0, 100);
  _progressBar->setValue(0);
  layout->addWidget(_progressBar);

  auto* buttonRow = new QHBoxLayout;
  _flashButton = new QPushButton("Flash", this);
  _flashButton->setEnabled(false);
  connect(_flashButton, &QPushButton::clicked, this, &FirmwareUpgradeWindow::onFlashClicked);
  buttonRow->addWidget(_flashButton);

  _cancelButton = new QPushButton("Cancel", this);
  connect(_cancelButton, &QPushButton::clicked, this, &FirmwareUpgradeWindow::onCancelClicked);
  buttonRow->addWidget(_cancelButton);

  buttonRow->addStretch();
  layout->addLayout(buttonRow);

  _log = new QPlainTextEdit(this);
  _log->setReadOnly(true);
  _log->setMaximumBlockCount(2000);
  layout->addWidget(_log, /*stretch=*/1);

  _controller = new FirmwareUpgradeController(this);
  connect(_controller, &FirmwareUpgradeController::foundBoard, this, &FirmwareUpgradeWindow::onFoundBoard);
  connect(_controller, &FirmwareUpgradeController::noBoardFound, this, &FirmwareUpgradeWindow::onNoBoardFound);
  connect(_controller, &FirmwareUpgradeController::boardGone, this, &FirmwareUpgradeWindow::onBoardGone);
  connect(_controller, &FirmwareUpgradeController::foundBoardInfo, this, &FirmwareUpgradeWindow::onFoundBoardInfo);
  connect(_controller, &FirmwareUpgradeController::error, this, &FirmwareUpgradeWindow::onControllerError);
  connect(_controller, &FirmwareUpgradeController::status, this, &FirmwareUpgradeWindow::onControllerStatus);
  connect(_controller, &FirmwareUpgradeController::eraseStarted, this, &FirmwareUpgradeWindow::onEraseStarted);
  connect(_controller, &FirmwareUpgradeController::eraseComplete, this, &FirmwareUpgradeWindow::onEraseComplete);
  connect(_controller, &FirmwareUpgradeController::flashComplete, this, &FirmwareUpgradeWindow::onFlashComplete);
  connect(_controller, &FirmwareUpgradeController::updateProgress, this, &FirmwareUpgradeWindow::onUpdateProgress);

  appendLog("This tool can flash firmware on Pixhawk boards and SiK radios.");
  _controller->startFindBoardLoop();
}

void FirmwareUpgradeWindow::appendLog(const QString& text, const QString& color)
{
  if (color.isEmpty())
  {
    _log->appendPlainText(text);
  }
  else
  {
    _log->appendHtml(QString("<span style=\"color:%1;\">%2</span>").arg(color, text.toHtmlEscaped()));
  }
}

void FirmwareUpgradeWindow::updateFlashButtonEnabled()
{
  _flashButton->setEnabled(_haveBoard && !_flashing && !_selectedFirmwareFile.isEmpty());
}

void FirmwareUpgradeWindow::resetForNextBoard()
{
  _haveBoard = false;
  _boardId = 0;
  _flashing = false;
  _progressBar->setValue(0);
  updateFlashButtonEnabled();
  _statusLabel->setText("Searching for a board in bootloader mode...");
  _controller->startFindBoardLoop();
}

void FirmwareUpgradeWindow::onSelectFileClicked()
{
  const QString filename = QFileDialog::getOpenFileName(this, "Select Firmware File", QString(),
                                                          "Firmware Files (*.px4 *.apj *.bin *.ihx);;All Files (*)");
  if (filename.isEmpty())
  {
    return;
  }

  _selectedFirmwareFile = filename;
  _selectedFileLabel->setText(QFileInfo(filename).fileName());
  appendLog(QString("Selected firmware file: %1").arg(filename));
  updateFlashButtonEnabled();
}

void FirmwareUpgradeWindow::onFlashClicked()
{
  if (_selectedFirmwareFile.isEmpty() || !_haveBoard)
  {
    return;
  }

  if (_image)
  {
    _image->deleteLater();
    _image = nullptr;
  }

  _image = new FirmwareImage(this);
  connect(_image, &FirmwareImage::statusMessage, this, [this](const QString& msg) { appendLog(msg); });

  if (!_image->load(_selectedFirmwareFile, _boardId))
  {
    appendLog("Unable to load firmware file - see messages above.", "#c92b2b");
    _image->deleteLater();
    _image = nullptr;
    return;
  }

  _flashing = true;
  _selectFileButton->setEnabled(false);
  updateFlashButtonEnabled();
  _progressBar->setValue(0);

  appendLog("Starting flash...");
  _controller->flash(_image);
}

void FirmwareUpgradeWindow::onCancelClicked()
{
  appendLog("Cancelling...");
  _controller->cancel();
}

void FirmwareUpgradeWindow::onFoundBoard(bool firstAttempt, const QString& portName, const QString& boardName,
                                          bool isSiKRadio)
{
  Q_UNUSED(isSiKRadio)

  if (firstAttempt)
  {
    appendLog(
        "A flashable board was already plugged in when this window opened. "
        "Please unplug it and plug it back in to start a clean upgrade.",
        "#e6c200");
    return;
  }

  _statusLabel->setText(QString("Found device: %1 (%2)").arg(boardName, portName));
  appendLog(QString("Found device: %1 on %2").arg(boardName, portName));
}

void FirmwareUpgradeWindow::onNoBoardFound()
{
  appendLog("No board detected. Plug in your Pixhawk or SiK radio via USB to begin.");
}

void FirmwareUpgradeWindow::onBoardGone()
{
  appendLog("Device disconnected.", "#e6c200");
  _statusLabel->setText("Searching for a board in bootloader mode...");
  _haveBoard = false;
  _boardId = 0;
  updateFlashButtonEnabled();
}

void FirmwareUpgradeWindow::onFoundBoardInfo(quint32 bootloaderVersion, quint32 boardId, quint32 flashSize)
{
  _haveBoard = true;
  _boardId = boardId;
  updateFlashButtonEnabled();

  appendLog(QString("Bootloader version %1, board id %2, flash size %3 bytes")
                .arg(bootloaderVersion)
                .arg(boardId)
                .arg(flashSize));
  _statusLabel->setText("Board ready. Select a firmware file and click Flash.");
}

void FirmwareUpgradeWindow::onControllerError(const QString& errorString)
{
  appendLog(errorString, "#c92b2b");
  appendLog(
      "If the upgrade failed, make sure the board is connected directly to a powered USB port "
      "(not through a hub) and is not also powered by battery.",
      "#c92b2b");

  if (_image)
  {
    _image->deleteLater();
    _image = nullptr;
  }

  _selectFileButton->setEnabled(true);
  resetForNextBoard();
}

void FirmwareUpgradeWindow::onControllerStatus(const QString& statusText)
{
  appendLog(statusText);
  _statusLabel->setText(statusText);
}

void FirmwareUpgradeWindow::onEraseStarted() { _progressBar->setValue(0); }

void FirmwareUpgradeWindow::onEraseComplete() { _progressBar->setValue(0); }

void FirmwareUpgradeWindow::onFlashComplete()
{
  appendLog("Flash complete! The board is rebooting into normal mode.", "#2eb82e");
  _statusLabel->setText("Flash complete.");

  if (_image)
  {
    _image->deleteLater();
    _image = nullptr;
  }

  _selectFileButton->setEnabled(true);
  resetForNextBoard();
}

void FirmwareUpgradeWindow::onUpdateProgress(int curr, int total)
{
  if (total <= 0)
  {
    return;
  }
  _progressBar->setValue(static_cast<int>((qint64(curr) * 100) / total));
}
