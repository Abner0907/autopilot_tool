#pragma once

#include <QWidget>

#include "mavlink_receiver.h"
#include "mavftp_uploader.h"

class QLineEdit;
class QPushButton;
class QProgressBar;
class QLabel;

// "ESC File Transfer" section from mavftp_gui.py: upload a local file (the
// ESC firmware .bin, by default named dp1000_ESC_GD.bin) to the vehicle's
// SD card at the fixed remote path "/fs/microsd/", over MAVLink FTP - see
// MavftpUploader. This is the file that the ConsolePanel's "ESC Update"
// quick command (tap_esc_config upload SDCARD ...) then reads back off the
// SD card to flash the ESCs.
class EscFileTransferPanel : public QWidget
{
  Q_OBJECT
public:
  explicit EscFileTransferPanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

private slots:
  void onBrowseClicked();
  void onUploadClicked();
  void onRemoveClicked();
  void onVehicleDiscovered();
  void onUploaderStatusMessage(const QString& message);
  void onUploaderProgress(int completedBlocks, int totalBlocks);
  void onUploaderFinished();
  void onUploaderError(const QString& message);

private:
  void setUploadInProgress(bool inProgress);

  MavlinkReceiver* _receiver;
  MavftpUploader* _uploader;

  QLineEdit* _localFileEdit;
  QLineEdit* _remoteFilenameEdit;
  QPushButton* _browseButton;
  QPushButton* _uploadButton;
  QPushButton* _removeButton;
  QProgressBar* _progressBar;
  QLabel* _statusLabel;

  // Matches mavftp_gui.py's fixed self.remote_path ("/fs/microsd/") - not
  // user-editable in the reference UI either.
  static constexpr const char* kRemotePath = "/fs/microsd/";
};
