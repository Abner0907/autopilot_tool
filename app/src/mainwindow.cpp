#include "mainwindow.h"

#include <QVBoxLayout>
#include <QWidget>

MainWindow::MainWindow(std::unique_ptr<MavlinkLink> link, QWidget* parent)
  : QMainWindow(parent), _link(std::move(link))
{
  setWindowTitle("Autopilot MAVLink Monitor");

  _receiver = new MavlinkReceiver(this);
  connect(_link.get(), &MavlinkLink::bytesReceived, _receiver, &MavlinkReceiver::feed);
  connect(_receiver, &MavlinkReceiver::bytesToSend, _link.get(), &MavlinkLink::write);

  auto* central = new QWidget(this);
  auto* layout = new QVBoxLayout(central);

  _statusPanel = new StatusPanel(_receiver, central);
  _paramPanel = new ParamPanel(_receiver, central);
  _motorTestPanel = new MotorTestPanel(_receiver, central);

  layout->addWidget(_statusPanel);
  layout->addWidget(_paramPanel);
  layout->addWidget(_motorTestPanel);

  setCentralWidget(central);
}
