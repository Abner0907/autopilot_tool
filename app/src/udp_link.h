#pragma once

#include "mavlink_link.h"
#include <QUdpSocket>
#include <QHostAddress>
#include <memory>

// Listens for MAVLink UDP packets on a local port (e.g. from mavlink-router / SITL).
class UdpLink : public MavlinkLink
{
  Q_OBJECT
public:
  UdpLink(quint16 listenPort, QObject* parent = nullptr);

  bool open() override;
  void close() override;
  void write(const QByteArray& data) override;

private slots:
  void onReadyRead();

private:
  quint16 _listenPort;
  std::unique_ptr<QUdpSocket> _socket;

  // Address/port of the last sender, used as the reply destination.
  QHostAddress _peerAddress;
  quint16 _peerPort = 0;
  bool _hasPeer = false;
};
