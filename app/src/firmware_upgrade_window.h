#pragma once

#include <QStringList>
#include <QWidget>

class QCheckBox;
class QComboBox;
class QLabel;
class QPushButton;
class QProgressBar;
class QPlainTextEdit;
class QTimer;
class FirmwareUpgradeController;

// Firmware upgrade window: flashes PX4/ArduPilot Pixhawk boards and SiK
// radios over a raw serial connection. The flow follows mavftp's
// mavftp_gui.py upload_firmware(): pick a serial port and a firmware file,
// click Flash, and the tool reboots the board into its bootloader itself
// (rescanning the ports afterwards, since the board re-enumerates) rather
// than requiring the user to get it into bootloader mode first - see
// firmware_upgrade_worker.h for that sequence and
// firmware_bootloader.h/firmware_image.h for the actual protocol/file-format
// handling this drives.
class FirmwareUpgradeWindow : public QWidget
{
  Q_OBJECT
public:
  explicit FirmwareUpgradeWindow(QWidget* parent = nullptr);

signals:
  // Emitted before every flash: the flash needs the board's serial port to
  // itself, so whoever owns the app's MAVLink link must close it (and stop
  // reconnecting) first, the way upload_firmware() calls self.disconnect()
  // before handing the port to px_uploader.
  void disconnectLinkRequested();

private slots:
  void onSelectFileClicked();
  void onFlashClicked();
  void onCancelClicked();

  void onFoundBoardInfo(quint32 bootloaderVersion, quint32 boardId, quint32 flashSize);
  void onBoardIdMismatch(quint32 boardId, quint32 firmwareBoardId);
  void onControllerError(const QString& errorString);
  void onControllerStatus(const QString& statusText);
  void onEraseStarted();
  void onEraseComplete();
  void onFlashComplete();
  void onUpdateProgress(int curr, int total);
  void refreshPorts();

private:
  void appendLog(const QString& text, const QString& color = QString());
  void updateControlsEnabled();
  void startFlash(bool force);
  void flashFinished();

  FirmwareUpgradeController* _controller;

  QLabel* _statusLabel;
  QLabel* _selectedFileLabel;
  QComboBox* _portCombo;
  QPushButton* _refreshPortsButton;
  QCheckBox* _forceCheckBox;
  QPushButton* _selectFileButton;
  QPushButton* _flashButton;
  QPushButton* _cancelButton;
  QProgressBar* _progressBar;
  QPlainTextEdit* _log;
  QTimer* _portRefreshTimer;

  QString _selectedFirmwareFile;
  // Port names currently in the combo, so the periodic refresh only
  // rebuilds it when the set of ports actually changed.
  QStringList _knownPorts;
  bool _flashing = false;
  // Flash requested, but still waiting out kPortReleaseDelayMs before the
  // worker is handed the job.
  bool _flashPending = false;

  // How long to wait after dropping the MAVLink link before opening the
  // port for flashing - closing a QSerialPort doesn't mean the kernel (or
  // ModemManager) is done with the device yet.
  static const int kPortReleaseDelayMs = 1500;
};
