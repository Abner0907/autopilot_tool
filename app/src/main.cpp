#include <QApplication>
#include <QCommandLineParser>
#include <QMessageBox>

#include "mainwindow.h"
#include "serial_link.h"
#include "udp_link.h"

int main(int argc, char* argv[])
{
  QApplication app(argc, argv);
  QApplication::setApplicationName("autopilot_tools");

  QCommandLineParser parser;
  parser.setApplicationDescription("MAVLink HIGHRES_IMU freshness monitor (serial or UDP input)");
  parser.addHelpOption();

  QCommandLineOption serialOption("serial", "Serial port device, e.g. /dev/ttyUSB0 or COM3", "port");
  QCommandLineOption baudOption("baud", "Serial baud rate (default 57600)", "baud", "57600");
  QCommandLineOption udpOption("udp-port", "Listen for MAVLink UDP packets on this local port", "port");
  parser.addOption(serialOption);
  parser.addOption(baudOption);
  parser.addOption(udpOption);

  parser.process(app);

  if (parser.isSet(serialOption) == parser.isSet(udpOption))
  {
    QMessageBox::critical(nullptr, "Invalid arguments",
                           "Specify exactly one input source: --serial <port> or --udp-port <port>.\n\n" +
                               parser.helpText());
    return 1;
  }

  std::unique_ptr<MavlinkLink> link;
  if (parser.isSet(serialOption))
  {
    link = std::make_unique<SerialLink>(parser.value(serialOption), parser.value(baudOption).toInt());
  }
  else
  {
    link = std::make_unique<UdpLink>(static_cast<quint16>(parser.value(udpOption).toUInt()));
  }

  MavlinkLink* linkPtr = link.get();
  QObject::connect(linkPtr, &MavlinkLink::errorOccurred, linkPtr,
                    [](const QString& msg) { QMessageBox::warning(nullptr, "Link error", msg); });

  if (!link->open())
  {
    return 1;
  }

  MainWindow window(std::move(link));
  window.resize(420, 220);
  window.show();

  return app.exec();
}
