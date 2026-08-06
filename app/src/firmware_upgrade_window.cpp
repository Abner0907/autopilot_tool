#include "firmware_upgrade_window.h"

#include "firmware_board_info.h"
#include "firmware_upgrade_worker.h"
#include "screen_scaling.h"

#include <QCheckBox>
#include <QComboBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QSerialPortInfo>
#include <QTimer>
#include <QVBoxLayout>

namespace
{
// Element-wise instead of QStringList::operator==: on Qt 5.15 that operator
// instantiates QList<QString>::op_eq_impl, which calls
// stdext::make_checked_array_iterator - removed from recent MSVC toolchains,
// so the Qt 5 Windows build fails to compile it (error C2653: 'stdext').
bool samePortList(const QStringList& lhs, const QStringList& rhs)
{
  if (lhs.size() != rhs.size())
  {
    return false;
  }
  for (int i = 0; i < lhs.size(); i++)
  {
    if (lhs.at(i) != rhs.at(i))
    {
      return false;
    }
  }
  return true;
}
}  // namespace

FirmwareUpgradeWindow::FirmwareUpgradeWindow(QWidget* parent) : QWidget(parent)
{
  setWindowTitle("Firmware Upgrade");
  setWindowFlag(Qt::Window);
  // Opens at 700x600 on a desktop, and at the screen's size (maximized) on
  // anything smaller. On a desktop the scroll area below catches content
  // that still doesn't fit; on a small screen the window is scaled to fit
  // instead and that scroll area is removed. See screen_scaling.h.
  ScreenScaling::applyPreferredSize(this, 700, 600);

  auto* content = new QWidget(this);
  auto* layout = new QVBoxLayout(content);

  auto* introLabel = new QLabel(
      "Flash firmware onto a Pixhawk board or SiK radio connected over USB.\n"
      "Select the board's serial port and a firmware file, then click Flash - the board is rebooted into its "
      "bootloader automatically, or you can put it there yourself by holding the boot button while plugging it in.\n"
      "All existing MAVLink connections to the vehicle must be disconnected first - if the board's serial port is "
      "already in use, opening it here will fail with an error below.",
      this);
  introLabel->setWordWrap(true);
  layout->addWidget(introLabel);

  auto* portRow = new QHBoxLayout;
  portRow->addWidget(new QLabel("Serial port:", this));
  _portCombo = new QComboBox(this);
  _portCombo->setMinimumWidth(ScreenScaling::scaled(260));
  portRow->addWidget(_portCombo, /*stretch=*/1);
  _refreshPortsButton = new QPushButton("Refresh", this);
  connect(_refreshPortsButton, &QPushButton::clicked, this, &FirmwareUpgradeWindow::refreshPorts);
  portRow->addWidget(_refreshPortsButton);
  layout->addLayout(portRow);

  auto* fileRow = new QHBoxLayout;
  _selectFileButton = new QPushButton("Select Firmware File...", this);
  connect(_selectFileButton, &QPushButton::clicked, this, &FirmwareUpgradeWindow::onSelectFileClicked);
  fileRow->addWidget(_selectFileButton);

  _selectedFileLabel = new QLabel("No firmware file selected.", this);
  fileRow->addWidget(_selectedFileLabel, /*stretch=*/1);
  layout->addLayout(fileRow);

  _forceCheckBox = new QCheckBox("Force flash even if the board id does not match the firmware", this);
  layout->addWidget(_forceCheckBox);

  _statusLabel = new QLabel("Select a serial port and a firmware file.", this);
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
  _cancelButton->setEnabled(false);
  connect(_cancelButton, &QPushButton::clicked, this, &FirmwareUpgradeWindow::onCancelClicked);
  buttonRow->addWidget(_cancelButton);

  buttonRow->addStretch();
  layout->addLayout(buttonRow);

  _log = new QPlainTextEdit(this);
  _log->setReadOnly(true);
  _log->setMaximumBlockCount(2000);
  _log->setMinimumHeight(ScreenScaling::scaled(120));
  layout->addWidget(_log, /*stretch=*/1);

  // On a phone-sized screen the controls above plus the log don't fit at
  // once; scrolling keeps all of them reachable instead of clipping the
  // bottom of the window.
  auto* scrollArea = new QScrollArea(this);
  scrollArea->setWidget(content);
  scrollArea->setWidgetResizable(true);
  scrollArea->setFrameShape(QFrame::NoFrame);
  auto* outerLayout = new QVBoxLayout(this);
  outerLayout->setContentsMargins(0, 0, 0, 0);
  outerLayout->addWidget(scrollArea);

  _controller = new FirmwareUpgradeController(this);
  connect(_controller, &FirmwareUpgradeController::foundBoardInfo, this, &FirmwareUpgradeWindow::onFoundBoardInfo);
  connect(_controller, &FirmwareUpgradeController::boardIdMismatch, this, &FirmwareUpgradeWindow::onBoardIdMismatch);
  connect(_controller, &FirmwareUpgradeController::error, this, &FirmwareUpgradeWindow::onControllerError);
  connect(_controller, &FirmwareUpgradeController::status, this, &FirmwareUpgradeWindow::onControllerStatus);
  connect(_controller, &FirmwareUpgradeController::eraseStarted, this, &FirmwareUpgradeWindow::onEraseStarted);
  connect(_controller, &FirmwareUpgradeController::eraseComplete, this, &FirmwareUpgradeWindow::onEraseComplete);
  connect(_controller, &FirmwareUpgradeController::flashComplete, this, &FirmwareUpgradeWindow::onFlashComplete);
  connect(_controller, &FirmwareUpgradeController::updateProgress, this, &FirmwareUpgradeWindow::onUpdateProgress);

  // Ports come and go as boards are plugged in and reboot, so keep the
  // list fresh instead of making the user hit Refresh.
  _portRefreshTimer = new QTimer(this);
  _portRefreshTimer->setInterval(2000);
  connect(_portRefreshTimer, &QTimer::timeout, this, &FirmwareUpgradeWindow::refreshPorts);
  _portRefreshTimer->start();

  appendLog("This tool can flash firmware on Pixhawk boards and SiK radios.");
  refreshPorts();
}

void FirmwareUpgradeWindow::refreshPorts()
{
  if (_flashing)
  {
    // The board disappears and re-enumerates during a flash; rewriting the
    // combo under the user mid-sequence would only be confusing.
    return;
  }

  const QString current = _portCombo->currentData().toString();

  QStringList portNames;
  QStringList labels;
  for (const QSerialPortInfo& info : QSerialPortInfo::availablePorts())
  {
    FirmwareBoardInfo::BoardType boardType;
    QString boardName;
    QString label = info.portName();
    if (FirmwareBoardInfo::getBoardInfo(info, boardType, boardName))
    {
      label += QString(" - %1").arg(boardName);
    }
    else if (!info.description().isEmpty())
    {
      label += QString(" - %1").arg(info.description());
    }
    portNames.append(info.portName());
    labels.append(label);
  }

  if (samePortList(portNames, _knownPorts))
  {
    return;
  }
  _knownPorts = portNames;

  _portCombo->clear();
  for (int i = 0; i < portNames.size(); i++)
  {
    _portCombo->addItem(labels.at(i), portNames.at(i));
  }

  const int index = _portCombo->findData(current);
  if (index >= 0)
  {
    _portCombo->setCurrentIndex(index);
  }

  updateControlsEnabled();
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

void FirmwareUpgradeWindow::updateControlsEnabled()
{
  _flashButton->setEnabled(!_flashing && !_selectedFirmwareFile.isEmpty() && _portCombo->count() > 0);
  _cancelButton->setEnabled(_flashing);
  _selectFileButton->setEnabled(!_flashing);
  _portCombo->setEnabled(!_flashing);
  _refreshPortsButton->setEnabled(!_flashing);
  _forceCheckBox->setEnabled(!_flashing);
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
  updateControlsEnabled();
}

void FirmwareUpgradeWindow::onFlashClicked() { startFlash(_forceCheckBox->isChecked()); }

void FirmwareUpgradeWindow::startFlash(bool force)
{
  if (_selectedFirmwareFile.isEmpty() || _portCombo->count() == 0)
  {
    return;
  }

  _flashing = true;
  updateControlsEnabled();
  _progressBar->setValue(0);

  const QString portName = _portCombo->currentData().toString();
  appendLog(QString("Starting firmware upload on %1: %2").arg(portName, QFileInfo(_selectedFirmwareFile).fileName()));

  // Drop the app's own MAVLink connection - it holds the very port we are
  // about to flash - and give the OS a moment to actually release it
  // before the uploader tries to open it (upload_firmware() does the same
  // with disconnect() + sleep(0.5) + sleep(1.0)).
  appendLog("Disconnecting the MAVLink link so the serial port is free...");
  _statusLabel->setText("Releasing the serial port...");
  emit disconnectLinkRequested();

  _flashPending = true;
  QTimer::singleShot(kPortReleaseDelayMs, this,
                     [this, portName, force]()
                     {
                       if (!_flashPending)
                       {
                         // Cancelled while we were waiting for the port.
                         return;
                       }
                       _flashPending = false;
                       _controller->flash(_selectedFirmwareFile, portName, force);
                     });
}

void FirmwareUpgradeWindow::flashFinished()
{
  _flashing = false;
  updateControlsEnabled();
  refreshPorts();
}

void FirmwareUpgradeWindow::onCancelClicked()
{
  if (_flashPending)
  {
    // Still waiting out the port-release delay, so the worker hasn't been
    // handed anything yet and won't report the cancellation back.
    _flashPending = false;
    appendLog("Cancelled.");
    _statusLabel->setText("Cancelled.");
    flashFinished();
    return;
  }

  appendLog("Cancelling - this takes effect at the end of the current step.");
  _controller->cancel();
}

void FirmwareUpgradeWindow::onFoundBoardInfo(quint32 bootloaderVersion, quint32 boardId, quint32 flashSize)
{
  appendLog(QString("Bootloader version %1, board id %2, flash size %3 bytes")
                .arg(bootloaderVersion)
                .arg(boardId)
                .arg(flashSize));
}

void FirmwareUpgradeWindow::onBoardIdMismatch(quint32 boardId, quint32 firmwareBoardId)
{
  appendLog(QString("WARNING: board id mismatch - bootloader reports %1, firmware is built for %2")
                .arg(boardId)
                .arg(firmwareBoardId),
            "#e6c200");

  const auto answer = QMessageBox::question(this, "Board ID Mismatch",
                                            QString("Board id mismatch detected:\n\n"
                                                    "Bootloader board id: %1\n"
                                                    "Firmware board id: %2\n\n"
                                                    "This firmware may not be suitable for this board.\n"
                                                    "Do you want to force the flash anyway?")
                                                .arg(boardId)
                                                .arg(firmwareBoardId),
                                            QMessageBox::Yes | QMessageBox::No, QMessageBox::No);

  if (answer != QMessageBox::Yes)
  {
    appendLog("Flash cancelled.");
    _statusLabel->setText("Cancelled.");
    flashFinished();
    return;
  }

  _forceCheckBox->setChecked(true);
  appendLog("Forcing flash - restarting the upload.");
  // The board is still sitting in its bootloader, so the sequence simply
  // finds it again on the next pass - exactly how upload_firmware()'s
  // ask_force() re-runs the whole upload with force set.
  _flashing = false;
  startFlash(/*force=*/true);
}

void FirmwareUpgradeWindow::onControllerError(const QString& errorString)
{
  appendLog(errorString, "#c92b2b");
  appendLog(
      "If the upgrade failed, make sure the board is connected directly to a powered USB port "
      "(not through a hub) and is not also powered by battery.",
      "#c92b2b");
  _statusLabel->setText("Failed.");
  flashFinished();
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
  _progressBar->setValue(100);
  flashFinished();
}

void FirmwareUpgradeWindow::onUpdateProgress(int curr, int total)
{
  if (total <= 0)
  {
    return;
  }
  _progressBar->setValue(static_cast<int>((qint64(curr) * 100) / total));
}
