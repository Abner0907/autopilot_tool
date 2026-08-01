#include "mainwindow.h"

MainWindow::MainWindow(std::unique_ptr<MavlinkLink> link, QWidget* parent)
  : QMainWindow(parent), _link(std::move(link))
{
  setWindowTitle("Autopilot MAVLink Monitor");

  _receiver = new MavlinkReceiver(this);
  connect(_link.get(), &MavlinkLink::bytesReceived, _receiver, &MavlinkReceiver::feed);

  _panel = new StatusPanel(_receiver, this);
  setCentralWidget(_panel);
}
