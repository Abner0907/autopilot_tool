#include "esc_file_transfer_panel.h"

#include <QFileDialog>
#include <QFileInfo>
#include <QGridLayout>
#include <QLabel>
#include <QLineEdit>
#include <QProgressBar>
#include <QPushButton>

EscFileTransferPanel::EscFileTransferPanel(MavlinkReceiver* receiver, QWidget* parent)
    : QWidget(parent), _receiver(receiver)
{
  _uploader = new MavftpUploader(receiver, this);

  auto* layout = new QGridLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setHorizontalSpacing(8);
  layout->setVerticalSpacing(8);

  layout->addWidget(new QLabel("Local File:", this), 0, 0);
  _localFileEdit = new QLineEdit(this);
  _localFileEdit->setReadOnly(true);
  _localFileEdit->setPlaceholderText("No file selected");
  layout->addWidget(_localFileEdit, 0, 1, 1, 2);

  _browseButton = new QPushButton("Browse...", this);
  _browseButton->setCursor(Qt::PointingHandCursor);
  connect(_browseButton, &QPushButton::clicked, this, &EscFileTransferPanel::onBrowseClicked);
  layout->addWidget(_browseButton, 0, 3);

  layout->addWidget(new QLabel("Remote Filename:", this), 1, 0);
  _remoteFilenameEdit = new QLineEdit(this);
  _remoteFilenameEdit->setText("dp1000_ESC_GD.bin");
  layout->addWidget(_remoteFilenameEdit, 1, 1);

  _uploadButton = new QPushButton("Upload File", this);
  _uploadButton->setObjectName("primary");
  _uploadButton->setCursor(Qt::PointingHandCursor);
  _uploadButton->setEnabled(_receiver->hasVehicle());
  connect(_uploadButton, &QPushButton::clicked, this, &EscFileTransferPanel::onUploadClicked);
  layout->addWidget(_uploadButton, 1, 2);

  _removeButton = new QPushButton("Remove File", this);
  _removeButton->setObjectName("dangerOutline");
  _removeButton->setCursor(Qt::PointingHandCursor);
  _removeButton->setEnabled(_receiver->hasVehicle());
  connect(_removeButton, &QPushButton::clicked, this, &EscFileTransferPanel::onRemoveClicked);
  layout->addWidget(_removeButton, 1, 3);

  _progressBar = new QProgressBar(this);
  _progressBar->setRange(0, 100);
  _progressBar->setValue(0);
  layout->addWidget(_progressBar, 2, 0, 1, 2);

  _statusLabel = new QLabel(QString("Uploads to %1<filename>").arg(kRemotePath), this);
  _statusLabel->setObjectName("dimLabel");
  layout->addWidget(_statusLabel, 2, 2, 1, 2);

  layout->setColumnStretch(1, 1);

  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, &EscFileTransferPanel::onVehicleDiscovered);
  connect(_uploader, &MavftpUploader::statusMessage, this, &EscFileTransferPanel::onUploaderStatusMessage);
  connect(_uploader, &MavftpUploader::progress, this, &EscFileTransferPanel::onUploaderProgress);
  connect(_uploader, &MavftpUploader::finished, this, &EscFileTransferPanel::onUploaderFinished);
  connect(_uploader, &MavftpUploader::error, this, &EscFileTransferPanel::onUploaderError);
}

void EscFileTransferPanel::onBrowseClicked()
{
  const QString filename = QFileDialog::getOpenFileName(this, "Select File to Upload");
  if (filename.isEmpty())
  {
    return;
  }
  _localFileEdit->setText(filename);
}

void EscFileTransferPanel::onUploadClicked()
{
  const QString localFile = _localFileEdit->text();
  const QString remoteFilename = _remoteFilenameEdit->text().trimmed();

  if (localFile.isEmpty() || !QFileInfo::exists(localFile))
  {
    onUploaderError("Please select a valid local file");
    return;
  }
  if (remoteFilename.isEmpty())
  {
    onUploaderError("Please enter a remote filename");
    return;
  }

  setUploadInProgress(true);
  _uploader->uploadFile(localFile, QString(kRemotePath) + remoteFilename);
}

void EscFileTransferPanel::onRemoveClicked()
{
  const QString remoteFilename = _remoteFilenameEdit->text().trimmed();
  if (remoteFilename.isEmpty())
  {
    onUploaderError("Please enter a remote filename to remove");
    return;
  }

  _receiver->sendConsoleCommand("rm " + QString(kRemotePath) + "dp1000_ESC_GD.bin" + "\n");
}

void EscFileTransferPanel::onVehicleDiscovered() {
  _uploadButton->setEnabled(true);
  _removeButton->setEnabled(true);
}

void EscFileTransferPanel::onUploaderStatusMessage(const QString& message) { _statusLabel->setText(message); }

void EscFileTransferPanel::onUploaderProgress(int completedBlocks, int totalBlocks)
{
  if (totalBlocks <= 0)
  {
    return;
  }
  _progressBar->setValue(static_cast<int>((qint64(completedBlocks) * 100) / totalBlocks));
}

void EscFileTransferPanel::onUploaderFinished()
{
  _statusLabel->setText("Upload completed successfully!");
  setUploadInProgress(false);
}

void EscFileTransferPanel::onUploaderError(const QString& message)
{
  _statusLabel->setText(QString("Error: %1").arg(message));
  setUploadInProgress(false);
}

void EscFileTransferPanel::setUploadInProgress(bool inProgress)
{
  _uploadButton->setEnabled(!inProgress && _receiver->hasVehicle());
  _browseButton->setEnabled(!inProgress);
  _removeButton->setEnabled(!inProgress && _receiver->hasVehicle());
  if (inProgress)
  {
    _progressBar->setValue(0);
  }
}
