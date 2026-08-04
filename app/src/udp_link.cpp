#include "udp_link.h"

UdpLink::UdpLink(QHostAddress targetAddress, quint16 targetPort, QObject* parent)
    : MavlinkLink(parent), _targetAddress(std::move(targetAddress)), _targetPort(targetPort)
{
}

bool UdpLink::open()
{
  _socket = std::make_unique<QUdpSocket>();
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

void UdpLink::write(const QByteArray& data)
{
  if (_socket)
  {
    _socket->writeDatagram(data, _targetAddress, _targetPort);
  }
}
