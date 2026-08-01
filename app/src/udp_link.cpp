#include "udp_link.h"

UdpLink::UdpLink(quint16 listenPort, QObject* parent) : MavlinkLink(parent), _listenPort(listenPort)
{
}

bool UdpLink::open()
{
  _socket = std::make_unique<QUdpSocket>();
  if (!_socket->bind(QHostAddress::AnyIPv4, _listenPort))
  {
    emit errorOccurred(QString("Failed to bind UDP port %1: %2").arg(_listenPort).arg(_socket->errorString()));
    _socket.reset();
    return false;
  }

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
