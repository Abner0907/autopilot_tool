#pragma once

#include "mavlink_link.h"
#include <QUdpSocket>
#include <memory>

// Listens for MAVLink UDP packets on a local port (e.g. from mavlink-router / SITL).
class UdpLink : public MavlinkLink
{
  Q_OBJECT
public:
  UdpLink(quint16 listenPort, QObject* parent = nullptr);

  bool open() override;
  void close() override;

private slots:
  void onReadyRead();

private:
  quint16 _listenPort;
  std::unique_ptr<QUdpSocket> _socket;
};
