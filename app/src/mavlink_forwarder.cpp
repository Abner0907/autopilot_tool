#include "mavlink_forwarder.h"

#include <QUdpSocket>

MavlinkForwarder::MavlinkForwarder(QObject* parent) : QObject(parent)
{
}

MavlinkForwarder::~MavlinkForwarder() = default;

bool MavlinkForwarder::setTarget(const QString& address, quint16 port)
{
  QHostAddress parsed;
  if (!parsed.setAddress(address.trimmed()) || port == 0)
  {
    return false;
  }
  _address = parsed;
  _port = port;
  return true;
}

void MavlinkForwarder::setEnabled(bool enabled)
{
  if (enabled == _enabled)
  {
    return;
  }
  _enabled = enabled;

  if (!_enabled)
  {
    _socket.reset();
    return;
  }

  _packets = 0;
  _bytes = 0;
  _sendFailed = false;

  // Unbound: this socket only ever sends. Binding would pin a local port
  // for no benefit and could collide with the UdpLink when the vehicle
  // link is itself UDP. Qt enables SO_BROADCAST on UDP sockets it
  // creates, so a .255 target needs nothing extra here.
  _socket = std::make_unique<QUdpSocket>();
}

void MavlinkForwarder::forward(const QByteArray& data)
{
  if (!_enabled || !_socket || data.isEmpty())
  {
    return;
  }

  const qint64 written = _socket->writeDatagram(data, _address, _port);
  if (written < 0)
  {
    if (!_sendFailed)
    {
      _sendFailed = true;
      emit errorOccurred(QString("Forwarding to %1 failed - %2").arg(targetDescription(), _socket->errorString()));
    }
    return;
  }

  if (_sendFailed)
  {
    _sendFailed = false;
    emit errorOccurred(QString("Forwarding to %1 resumed").arg(targetDescription()));
  }
  ++_packets;
  _bytes += static_cast<quint64>(written);
}

QString MavlinkForwarder::targetDescription() const
{
  return QString("%1:%2").arg(_address.toString()).arg(_port);
}
