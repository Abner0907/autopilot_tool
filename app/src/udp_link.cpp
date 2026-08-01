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
    QHostAddress sender;
    quint16 senderPort = 0;
    _socket->readDatagram(datagram.data(), datagram.size(), &sender, &senderPort);

    _peerAddress = sender;
    _peerPort = senderPort;
    _hasPeer = true;

    emit bytesReceived(datagram);
  }
}

void UdpLink::write(const QByteArray& data)
{
  if (_socket && _hasPeer)
  {
    _socket->writeDatagram(data, _peerAddress, _peerPort);
  }
}
