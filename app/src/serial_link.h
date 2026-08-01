#pragma once

#include "mavlink_link.h"
#include <QSerialPort>
#include <memory>

class SerialLink : public MavlinkLink
{
  Q_OBJECT
public:
  SerialLink(QString portName, qint32 baudRate, QObject* parent = nullptr);

  bool open() override;
  void close() override;
  void write(const QByteArray& data) override;

private slots:
  void onReadyRead();

private:
  QString _portName;
  qint32 _baudRate;
  std::unique_ptr<QSerialPort> _port;
};
