#include "udp_link.h"

UdpLink::UdpLink(QHostAddress targetAddress, quint16 targetPort, QHostAddress localAddress, quint16 localPort,
                 QObject* parent)
    : MavlinkLink(parent), _targetAddress(std::move(targetAddress)), _targetPort(targetPort),
      _localAddress(std::move(localAddress)), _localPort(localPort)
{
}

bool UdpLink::open()
{
  auto socket = std::make_unique<QUdpSocket>();
  if (!socket->bind(_localAddress, _localPort, QUdpSocket::ShareAddress | QUdpSocket::ReuseAddressHint))
  {
    emit errorOccurred(QString("Failed to bind %1:%2 - %3")
                           .arg(_localAddress.toString())
                           .arg(_localPort)
                           .arg(socket->errorString()));
    return false;
  }

  _socket = std::move(socket);
  connect(_socket.get(), &QUdpSocket::readyRead, this, &UdpLink::onReadyRead);
  return true;
}

void UdpLink::close()
{
  if (_socket)
  {
    _socket->close();
    _socket.reset();
  }
}

void UdpLink::onReadyRead()
{
  while (_socket->hasPendingDatagrams())
  {
    QByteArray datagram;
    datagram.resize(int(_socket->pendingDatagramSize()));
    _socket->readDatagram(datagram.data(), datagram.size());
    emit bytesReceived(datagram);
  }
}

QString UdpLink::description() const
{
  // The local side is only worth showing when it was actually pinned -
  // "any interface, any free port" is the default and just adds noise.
  QString text = QString("UDP %1:%2").arg(_targetAddress.toString()).arg(_targetPort);
  if (_localPort != 0 || _localAddress != QHostAddress(QHostAddress::AnyIPv4))
  {
    text += QString(" (local %1:%2)").arg(_localAddress.toString()).arg(_localPort);
  }
  return text;
}

void UdpLink::write(const QByteArray& data)
{
  if (_socket)
  {
    _socket->writeDatagram(data, _targetAddress, _targetPort);
  }
}
