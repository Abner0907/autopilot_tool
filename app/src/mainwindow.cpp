#include "mainwindow.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>

MainWindow::MainWindow(std::unique_ptr<MavlinkLink> link, QWidget* parent)
  : QMainWindow(parent), _link(std::move(link))
{
  setWindowTitle("Autopilot MAVLink Monitor");

  _receiver = new MavlinkReceiver(this);
  connect(_link.get(), &MavlinkLink::bytesReceived, _receiver, &MavlinkReceiver::feed);
  connect(_receiver, &MavlinkReceiver::bytesToSend, _link.get(), &MavlinkLink::write);
  connect(_receiver, &MavlinkReceiver::firmwareVersionReceived, this, &MainWindow::onFirmwareVersionReceived);
  connect(_receiver, &MavlinkReceiver::paramValueReceived, this, &MainWindow::onParamValueReceived);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, [this]() { _receiver->requestParam("SYS_HITL"); });
  connect(_link.get(), &MavlinkLink::errorOccurred, this, &MainWindow::onLinkErrorOccurred);

  _inspector = new MavlinkInspector(this);
  connect(_receiver, &MavlinkReceiver::messageReceived, _inspector, &MavlinkInspector::onMessageReceived);

  auto* central = new QWidget(this);
  auto* layout = new QVBoxLayout(central);

  auto* topRow = new QHBoxLayout;
  _firmwareVersionLabel = new QLabel("Firmware Version: --", central);
  _firmwareVersionLabel->setStyleSheet(
      "font-size: 16px; font-weight: bold; color: #2e7dd7; padding: 2px 6px;");
  topRow->addWidget(_firmwareVersionLabel);

  _vehicleModeLabel = new QLabel("Mode: --", central);
  _vehicleModeLabel->setStyleSheet(
      "font-size: 16px; font-weight: bold; color: #2e7dd7; padding: 2px 6px;");
  topRow->addWidget(_vehicleModeLabel);

  _linkStatusLabel = new QLabel(central);
  _linkStatusLabel->setStyleSheet("font-size: 13px; padding: 2px 6px;");
  topRow->addWidget(_linkStatusLabel);
  topRow->addStretch();

  auto* openInspectorButton = new QPushButton("MAVLink Inspector...", central);
  connect(openInspectorButton, &QPushButton::clicked, this, &MainWindow::onOpenInspectorClicked);
  topRow->addWidget(openInspectorButton);

  auto* openParamViewerButton = new QPushButton("Parameter Viewer...", central);
  connect(openParamViewerButton, &QPushButton::clicked, this, &MainWindow::onOpenParameterViewerClicked);
  topRow->addWidget(openParamViewerButton);

  auto* openLogDownloadButton = new QPushButton("Log Download...", central);
  connect(openLogDownloadButton, &QPushButton::clicked, this, &MainWindow::onOpenLogDownloadClicked);
  topRow->addWidget(openLogDownloadButton);

  auto* openULogViewerButton = new QPushButton("ULog Viewer...", central);
  connect(openULogViewerButton, &QPushButton::clicked, this, &MainWindow::onOpenULogViewerClicked);
  topRow->addWidget(openULogViewerButton);

  auto* openFirmwareUpgradeButton = new QPushButton("Firmware Upgrade...", central);
  connect(openFirmwareUpgradeButton, &QPushButton::clicked, this, &MainWindow::onOpenFirmwareUpgradeClicked);
  topRow->addWidget(openFirmwareUpgradeButton);

  _attitudeIndicator = new AttitudeIndicator(_receiver, central);
  topRow->addWidget(_attitudeIndicator);
  layout->addLayout(topRow);

  auto* middleRow = new QHBoxLayout;

  auto* leftColumn = new QVBoxLayout;
  _statusPanel = new StatusPanel(_receiver, central);
  _paramPanel = new ParamPanel(_receiver, central);
  _escFileTransferPanel = new EscFileTransferPanel(_receiver, central);
  leftColumn->addWidget(_statusPanel);
  leftColumn->addWidget(_paramPanel);
  leftColumn->addWidget(_escFileTransferPanel);
  middleRow->addLayout(leftColumn);

  _motorTestPanel = new MotorTestPanel(_receiver, central);
  middleRow->addWidget(_motorTestPanel);

  layout->addLayout(middleRow);

  auto* bottomRow = new QHBoxLayout;
  _consolePanel = new ConsolePanel(_receiver, central);
  bottomRow->addWidget(_consolePanel, /*stretch=*/1);

  _statusTextPanel = new StatusTextPanel(_receiver, central);
  bottomRow->addWidget(_statusTextPanel, /*stretch=*/1);

  layout->addLayout(bottomRow, /*stretch=*/1);

  setCentralWidget(central);
}

void MainWindow::onFirmwareVersionReceived(const QString& version)
{
  _firmwareVersionLabel->setText(QString("Firmware Version: %1").arg(version));
}

void MainWindow::onParamValueReceived(const QString& paramId, double value, quint8 paramType)
{
  Q_UNUSED(paramType)

  if (paramId != "SYS_HITL")
  {
    return;
  }
  const bool isSimulation = static_cast<int>(value) != 0;
  _vehicleModeLabel->setText(isSimulation ? "Mode: Simulation" : "Mode: Vehicle");
}

void MainWindow::onLinkErrorOccurred(const QString& message)
{
  // SerialLink emits this both for the disconnect and, once its background
  // retry loop succeeds, for the reconnect - color-code so a glance tells
  // which; anything else (e.g. the initial connect-dialog failure path)
  // still shows up here too, just without special coloring.
  QString color = "#c92b2b";
  if (message.contains("reconnected"))
  {
    color = "#2eb82e";
  }
  else if (message.contains("disconnected"))
  {
    color = "#e6c200";
  }
  _linkStatusLabel->setStyleSheet(QString("font-size: 13px; padding: 2px 6px; color: %1;").arg(color));
  _linkStatusLabel->setText(message);
}

void MainWindow::onOpenInspectorClicked()
{
  if (!_inspectorWindow)
  {
    _inspectorWindow = new InspectorWindow(_inspector, this);
    _inspectorWindow->setAttribute(Qt::WA_DeleteOnClose, false);
  }
  _inspectorWindow->show();
  _inspectorWindow->raise();
  _inspectorWindow->activateWindow();
}

void MainWindow::onOpenParameterViewerClicked()
{
  if (!_parameterViewerWindow)
  {
    _parameterViewerWindow = new ParameterViewerWindow(_receiver, this);
    _parameterViewerWindow->setAttribute(Qt::WA_DeleteOnClose, false);
  }
  _parameterViewerWindow->show();
  _parameterViewerWindow->raise();
  _parameterViewerWindow->activateWindow();
}

void MainWindow::onOpenLogDownloadClicked()
{
  if (!_logDownloadWindow)
  {
    _logDownloadWindow = new LogDownloadWindow(_receiver, this);
    _logDownloadWindow->setAttribute(Qt::WA_DeleteOnClose, false);
  }
  _logDownloadWindow->show();
  _logDownloadWindow->raise();
  _logDownloadWindow->activateWindow();
}

void MainWindow::onOpenULogViewerClicked()
{
  if (!_ulogViewerWindow)
  {
    _ulogViewerWindow = new ULogViewerWindow(this);
    _ulogViewerWindow->setAttribute(Qt::WA_DeleteOnClose, false);
  }
  _ulogViewerWindow->show();
  _ulogViewerWindow->raise();
  _ulogViewerWindow->activateWindow();
}

void MainWindow::onOpenFirmwareUpgradeClicked()
{
  if (!_firmwareUpgradeWindow)
  {
    _firmwareUpgradeWindow = new FirmwareUpgradeWindow(this);
    _firmwareUpgradeWindow->setAttribute(Qt::WA_DeleteOnClose, false);
  }
  _firmwareUpgradeWindow->show();
  _firmwareUpgradeWindow->raise();
  _firmwareUpgradeWindow->activateWindow();
}
