#include "serial_link.h"

SerialLink::SerialLink(QString portName, qint32 baudRate, QObject* parent)
  : MavlinkLink(parent), _portName(std::move(portName)), _baudRate(baudRate)
{
}

bool SerialLink::open()
{
  _port = std::make_unique<QSerialPort>();
  _port->setPortName(_portName);
  _port->setBaudRate(_baudRate);
  _port->setDataBits(QSerialPort::Data8);
  _port->setParity(QSerialPort::NoParity);
  _port->setStopBits(QSerialPort::OneStop);
  _port->setFlowControl(QSerialPort::NoFlowControl);

  if (!_port->open(QIODevice::ReadWrite))
  {
    emit errorOccurred(QString("Failed to open serial port %1: %2").arg(_portName, _port->errorString()));
    _port.reset();
    return false;
  }

  connect(_port.get(), &QSerialPort::readyRead, this, &SerialLink::onReadyRead);
  return true;
}

void SerialLink::close()
{
  if (_port)
  {
    _port->close();
    _port.reset();
  }
}

void SerialLink::onReadyRead()
{
  emit bytesReceived(_port->readAll());
}

void SerialLink::write(const QByteArray& data)
{
  if (_port)
  {
    _port->write(data);
  }
}
