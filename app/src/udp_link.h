#pragma once

#include "mavlink_link.h"
#include <QUdpSocket>
#include <QHostAddress>
#include <memory>

// Sends MAVLink UDP packets to a fixed target address/port and receives replies.
class UdpLink : public MavlinkLink
{
  Q_OBJECT
public:
  UdpLink(QHostAddress targetAddress, quint16 targetPort, QObject* parent = nullptr);

  bool open() override;
  void close() override;
  void write(const QByteArray& data) override;

private slots:
  void onReadyRead();

private:
  QHostAddress _targetAddress;
  quint16 _targetPort;
  std::unique_ptr<QUdpSocket> _socket;
};
