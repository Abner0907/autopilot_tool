#include "tcp_link.h"

namespace
{
// How long the initial (synchronous) connect waits before giving up, so
// the connect dialog is not left hanging on an unreachable host.
constexpr int kConnectTimeoutMs = 4000;
constexpr int kReconnectIntervalMs = 1000;
}  // namespace

TcpLink::TcpLink(QHostAddress targetAddress, quint16 targetPort, QObject* parent)
  : MavlinkLink(parent), _targetAddress(std::move(targetAddress)), _targetPort(targetPort)
{
  _reconnectTimer = new QTimer(this);
  _reconnectTimer->setInterval(kReconnectIntervalMs);
  connect(_reconnectTimer, &QTimer::timeout, this, &TcpLink::attemptReconnect);
}

void TcpLink::setRemoteAddress(const QHostAddress& address) { _targetAddress = address; }
void TcpLink::setRemotePort(quint16 port) { _targetPort = port; }
void TcpLink::setLocalAddress(const QHostAddress& address) { _localAddress = address; }
void TcpLink::setLocalPort(quint16 port) { _localPort = port; }

bool TcpLink::open()
{
  auto socket = std::make_unique<QTcpSocket>();
  if (!_localAddress.isNull() || _localPort != 0)
  {
    socket->bind(_localAddress.isNull() ? QHostAddress::Any : _localAddress, _localPort);
  }
  socket->connectToHost(_targetAddress, _targetPort);

  // The connect dialog wants a yes/no answer now, so block until the
  // handshake finishes or times out rather than reporting success for a
  // connection that has not been established yet. The signal handlers are
  // wired only after this succeeds, so a failed connect here cannot kick
  // off the reconnect machinery for a link the dialog is about to discard.
  if (!socket->waitForConnected(kConnectTimeoutMs))
  {
    emit errorOccurred(QString("Failed to connect to %1:%2 - %3")
                           .arg(_targetAddress.toString())
                           .arg(_targetPort)
                           .arg(socket->errorString()));
    return false;
  }

  _socket = std::move(socket);
  wireSocket();
  // Anything that arrived between the handshake and wiring readyRead would
  // not raise the signal on its own, so drain it once here.
  if (_socket->bytesAvailable() > 0)
  {
    emit bytesReceived(_socket->readAll());
  }
  return true;
}

void TcpLink::wireSocket()
{
  connect(_socket.get(), &QTcpSocket::readyRead, this, &TcpLink::onReadyRead);
  connect(_socket.get(), &QTcpSocket::connected, this, &TcpLink::onConnected);
  connect(_socket.get(), &QTcpSocket::disconnected, this, &TcpLink::onDisconnected);
#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
  connect(_socket.get(), &QAbstractSocket::errorOccurred, this, &TcpLink::onSocketError);
#else
  connect(_socket.get(), QOverload<QAbstractSocket::SocketError>::of(&QAbstractSocket::error), this,
          &TcpLink::onSocketError);
#endif
}

void TcpLink::close()
{
  _reconnectTimer->stop();
  _reconnecting = false;
  if (_socket)
  {
    _socket->abort();
    _socket.reset();
  }
}

void TcpLink::onReadyRead()
{
  // Reconnection releases the old socket via deleteLater() while it is
  // still connected, so a stale signal from a superseded socket can still
  // arrive here - comparing against sender() keeps its bytes from being
  // misattributed to the new connection (the same guard SerialLink uses).
  if (sender() != _socket.get())
  {
    return;
  }
  emit bytesReceived(_socket->readAll());
}

void TcpLink::write(const QByteArray& data)
{
  if (_socket && _socket->state() == QAbstractSocket::ConnectedState)
  {
    _socket->write(data);
  }
}

QString TcpLink::description() const
{
  return QString("TCP %1:%2").arg(_targetAddress.toString()).arg(_targetPort);
}

void TcpLink::onConnected()
{
  if (sender() != _socket.get())
  {
    return;
  }
  // Only reached for a reconnect (the initial open() connects before its
  // signals are wired), so this is where the retry loop is closed out.
  if (_reconnecting)
  {
    _reconnectTimer->stop();
    _reconnecting = false;
    emit errorOccurred(QString("TCP %1:%2 reconnected").arg(_targetAddress.toString()).arg(_targetPort));
  }
}

void TcpLink::onDisconnected()
{
  if (sender() != _socket.get())
  {
    return;
  }
  handleDisconnect(
      QString("TCP %1:%2 disconnected, retrying...").arg(_targetAddress.toString()).arg(_targetPort));
}

void TcpLink::onSocketError(QAbstractSocket::SocketError error)
{
  Q_UNUSED(error)
  if (sender() != _socket.get())
  {
    return;
  }
  // A retry attempt that fails to connect ends up here; the timer will try
  // again, so there is nothing to report or tear down for it.
  if (_reconnecting)
  {
    return;
  }
  handleDisconnect(QString("TCP %1:%2 lost (%3), retrying...")
                       .arg(_targetAddress.toString())
                       .arg(_targetPort)
                       .arg(_socket->errorString()));
}

void TcpLink::handleDisconnect(const QString& reason)
{
  if (_reconnecting)
  {
    return;  // already tearing down / retrying
  }
  _reconnecting = true;
  emit errorOccurred(reason);

  if (_socket)
  {
    // This may run from inside the socket's own error/disconnected signal,
    // so destroying it synchronously would delete it mid-emission.
    // release() + deleteLater() defers that to the next event loop pass,
    // exactly as SerialLink does with its QSerialPort.
    QTcpSocket* oldSocket = _socket.release();
    oldSocket->abort();
    oldSocket->deleteLater();
  }
  _reconnectTimer->start();
}

void TcpLink::attemptReconnect()
{
  // Drop any half-open socket left over from the previous attempt, then
  // try again. This connect is asynchronous: onConnected() closes out the
  // retry loop when it lands, and a failed attempt surfaces through
  // onSocketError() (which, while reconnecting, just waits for the next
  // timer tick).
  _socket = std::make_unique<QTcpSocket>();
  wireSocket();
  _socket->connectToHost(_targetAddress, _targetPort);
}
