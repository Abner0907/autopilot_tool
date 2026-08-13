#pragma once

#include "mavlink_link.h"
#include <QSerialPort>
#include <QTimer>
#include <memory>

// Serial transport with automatic reconnection: if the underlying device
// disappears (e.g. a USB-serial adapter unplugged), QSerialPort surfaces
// that as an error rather than closing itself, so without this the link
// would just sit dead until the app was restarted. Instead, any error
// tears the port down and starts retrying open() on the same port name
// once a second until it succeeds - covering the unplug/replug case QGC
// and similar GCS tools handle automatically.
class SerialLink : public MavlinkLink
{
  Q_OBJECT
public:
  SerialLink(QString portName, qint32 baudRate, QObject* parent = nullptr);

  bool open() override;
  void close() override;
  void write(const QByteArray& data) override;
  QString description() const override;

private slots:
  void onReadyRead();
  void onPortError(QSerialPort::SerialPortError error);
  void attemptReconnect();

private:
  bool openPort();
  void handleDisconnect();

  QString _portName;
  qint32 _baudRate;
  std::unique_ptr<QSerialPort> _port;
  QTimer* _reconnectTimer;
  bool _reconnecting = false;
};
