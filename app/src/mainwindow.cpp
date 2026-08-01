#include "mainwindow.h"

#include <QHBoxLayout>
#include <QLabel>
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

  auto* central = new QWidget(this);
  auto* layout = new QVBoxLayout(central);

  auto* topRow = new QHBoxLayout;
  _firmwareVersionLabel = new QLabel("Firmware Version: --", central);
  topRow->addWidget(_firmwareVersionLabel);
  topRow->addStretch();
  _attitudeIndicator = new AttitudeIndicator(_receiver, central);
  topRow->addWidget(_attitudeIndicator);
  layout->addLayout(topRow);

  _statusPanel = new StatusPanel(_receiver, central);
  _paramPanel = new ParamPanel(_receiver, central);
  _motorTestPanel = new MotorTestPanel(_receiver, central);

  layout->addWidget(_statusPanel);
  layout->addWidget(_paramPanel);
  layout->addWidget(_motorTestPanel);

  setCentralWidget(central);
}

void MainWindow::onFirmwareVersionReceived(const QString& version)
{
  _firmwareVersionLabel->setText(QString("Firmware Version: %1").arg(version));
}
