#pragma once

#include "mavlink_link.h"
#include <QUdpSocket>
#include <QHostAddress>
#include <memory>

// Sends MAVLink UDP packets to a fixed target address/port and receives replies.
// The local side can be pinned to a specific address/port; a local port of 0
// means "any free port", which is what an unbound socket would pick anyway.
class UdpLink : public MavlinkLink
{
  Q_OBJECT
public:
  UdpLink(QHostAddress targetAddress, quint16 targetPort, QHostAddress localAddress = QHostAddress::AnyIPv4,
          quint16 localPort = 0, QObject* parent = nullptr);

  bool open() override;
  void close() override;
  void write(const QByteArray& data) override;
  QString description() const override;

private slots:
  void onReadyRead();

private:
  QHostAddress _targetAddress;
  quint16 _targetPort;
  QHostAddress _localAddress;
  quint16 _localPort;
  std::unique_ptr<QUdpSocket> _socket;
};
