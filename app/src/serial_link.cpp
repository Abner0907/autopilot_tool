#include "serial_link.h"

namespace
{
constexpr int kReconnectIntervalMs = 1000;
}  // namespace

SerialLink::SerialLink(QString portName, qint32 baudRate, QObject* parent)
  : MavlinkLink(parent), _portName(std::move(portName)), _baudRate(baudRate)
{
  _reconnectTimer = new QTimer(this);
  _reconnectTimer->setInterval(kReconnectIntervalMs);
  connect(_reconnectTimer, &QTimer::timeout, this, &SerialLink::attemptReconnect);
}

bool SerialLink::open()
{
  return openPort();
}

bool SerialLink::openPort()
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
    // While silently retrying (_reconnecting), a still-absent device isn't
    // a new error worth reporting each attempt - only the initial open()
    // call and the original disconnect get to emit errorOccurred.
    if (!_reconnecting)
    {
      emit errorOccurred(QString("Failed to open serial port %1: %2").arg(_portName, _port->errorString()));
    }
    _port.reset();
    return false;
  }

  connect(_port.get(), &QSerialPort::readyRead, this, &SerialLink::onReadyRead);
  connect(_port.get(), &QSerialPort::errorOccurred, this, &SerialLink::onPortError);
  return true;
}

void SerialLink::close()
{
  _reconnectTimer->stop();
  _reconnecting = false;
  if (_port)
  {
    _port->close();
    _port.reset();
  }
}

void SerialLink::onReadyRead()
{
  // handleDisconnect() releases _port and schedules the old QSerialPort for
  // deleteLater() while leaving it connected until it's actually destroyed
  // - so a stale signal from that old instance can still reach here, either
  // after _port has gone null (would crash dereferencing it) or, worse,
  // after a *new* port has since been opened (would misattribute the old
  // port's data to the new connection). Comparing against sender() filters
  // out anything not from the port instance currently in use.
  if (sender() != _port.get())
  {
    return;
  }
  emit bytesReceived(_port->readAll());
}

void SerialLink::write(const QByteArray& data)
{
  if (_port && _port->isOpen())
  {
    _port->write(data);
  }
}

QString SerialLink::description() const
{
  return QString("Serial %1 @ %2").arg(_portName).arg(_baudRate);
}

void SerialLink::onPortError(QSerialPort::SerialPortError error)
{
  // Same staleness hazard as onReadyRead(): ignore errors from a port
  // instance that isn't the one currently in use (either already released,
  // or superseded by a freshly-reconnected one), so a delayed signal from
  // the old, about-to-be-deleted port can't tear down a good new
  // connection out from under it.
  if (error == QSerialPort::NoError || sender() != _port.get())
  {
    return;
  }
  // A physically unplugged USB-serial adapter surfaces here (typically as
  // ResourceError once a read/write actually fails against the now-gone
  // device node) rather than as a clean close - treat any error the same
  // way: tear down and start retrying.
  handleDisconnect();
}

void SerialLink::handleDisconnect()
{
  if (_reconnecting)
  {
    return;  // already tearing down / retrying
  }
  _reconnecting = true;
  emit errorOccurred(QString("Serial port %1 disconnected, retrying...").arg(_portName));

  if (_port)
  {
    // This runs from inside a slot connected to _port's own errorOccurred
    // signal - destroying it synchronously here (e.g. via unique_ptr::reset)
    // would delete the QSerialPort while it's still unwinding that same
    // signal emission. release() + deleteLater() defers the actual
    // destruction to the next event loop pass instead.
    QSerialPort* oldPort = _port.release();
    oldPort->close();
    oldPort->deleteLater();
  }
  _reconnectTimer->start();
}

void SerialLink::attemptReconnect()
{
  if (openPort())
  {
    _reconnectTimer->stop();
    _reconnecting = false;
    emit errorOccurred(QString("Serial port %1 reconnected").arg(_portName));
  }
}
