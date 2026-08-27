#pragma once

#include "mavlink_link.h"
#include <QAbstractSocket>
#include <QHostAddress>
#include <QTcpSocket>
#include <QTimer>
#include <memory>

// TCP client transport for MAVLink: connects out to a fixed target
// host/port (an autopilot's TCP server, a SITL instance, or a
// mavlink-router TCP endpoint) and streams bytes both ways.
//
// Like SerialLink, it reconnects on its own. A TCP connection that drops -
// the autopilot rebooting, the network blinking - otherwise leaves the
// link dead until the app is restarted, so any disconnect tears the socket
// down and retries connecting once a second until it succeeds. The initial
// open() is synchronous (it blocks briefly for the handshake) so the
// connect dialog can report success or failure straight away, the way the
// serial and UDP links already do.
class TcpLink : public MavlinkLink
{
  Q_OBJECT
public:
  TcpLink(QHostAddress targetAddress, quint16 targetPort, QObject* parent = nullptr);

  bool open() override;
  void close() override;
  void write(const QByteArray& data) override;
  QString description() const override;

  // Remote (host) endpoint — takes effect on the next open().
  void setRemoteAddress(const QHostAddress& address);
  void setRemotePort(quint16 port);

  // Local (bind) endpoint — takes effect on the next open().
  // An empty/Any address and port 0 (the defaults) let the OS choose.
  void setLocalAddress(const QHostAddress& address);
  void setLocalPort(quint16 port);

private slots:
  void onReadyRead();
  void onConnected();
  void onSocketError(QAbstractSocket::SocketError error);
  void onDisconnected();
  void attemptReconnect();

private:
  // Wires a freshly created socket's signals to this link.
  void wireSocket();
  // Tears the current socket down and starts the retry timer, reporting
  // `reason` once (further retries stay quiet, as SerialLink does).
  void handleDisconnect(const QString& reason);

  QHostAddress _targetAddress;
  quint16 _targetPort;
  QHostAddress _localAddress;    // Any if unset
  quint16 _localPort = 0;        // OS-assigned if 0
  std::unique_ptr<QTcpSocket> _socket;
  QTimer* _reconnectTimer;
  bool _reconnecting = false;
};
