#pragma once

#include <QWidget>

class QLabel;
class QPushButton;
class QProgressBar;
class QPlainTextEdit;
class FirmwareUpgradeController;
class FirmwareImage;

// Firmware upgrade window: flashes PX4/ArduPilot bootloader-mode Pixhawk
// boards and SiK radios over a raw serial connection, modeled on
// QGroundControl's Vehicle/VehicleSetup/FirmwareUpgrade.qml "custom
// firmware file" flow (auto-detect a board, pick a firmware file from disk,
// flash it) - see firmware_upgrade_worker.h for the board-search/flash state
// machine and firmware_bootloader.h/firmware_image.h for the actual
// protocol/file-format handling this drives.
class FirmwareUpgradeWindow : public QWidget
{
  Q_OBJECT
public:
  explicit FirmwareUpgradeWindow(QWidget* parent = nullptr);

private slots:
  void onSelectFileClicked();
  void onFlashClicked();
  void onCancelClicked();

  void onFoundBoard(bool firstAttempt, const QString& portName, const QString& boardName, bool isSiKRadio);
  void onNoBoardFound();
  void onBoardGone();
  void onFoundBoardInfo(quint32 bootloaderVersion, quint32 boardId, quint32 flashSize);
  void onControllerError(const QString& errorString);
  void onControllerStatus(const QString& statusText);
  void onEraseStarted();
  void onEraseComplete();
  void onFlashComplete();
  void onUpdateProgress(int curr, int total);

private:
  void appendLog(const QString& text, const QString& color = QString());
  void updateFlashButtonEnabled();
  void resetForNextBoard();

  FirmwareUpgradeController* _controller;

  QLabel* _statusLabel;
  QLabel* _selectedFileLabel;
  QPushButton* _selectFileButton;
  QPushButton* _flashButton;
  QPushButton* _cancelButton;
  QProgressBar* _progressBar;
  QPlainTextEdit* _log;

  QString _selectedFirmwareFile;
  FirmwareImage* _image = nullptr;

  bool _haveBoard = false;
  quint32 _boardId = 0;
  bool _flashing = false;
};
