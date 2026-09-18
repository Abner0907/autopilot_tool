#pragma once

#include <QByteArray>
#include <QHostAddress>
#include <QObject>
#include <memory>

class QUdpSocket;

// Mirrors the active link's MAVLink traffic to a UDP endpoint somewhere
// else on the network, so a machine that cannot reach the vehicle directly
// can still see the feed - e.g. this PC is on both 192.168.2.x (vehicle)
// and 192.168.1.x (office), and the ground station lives on the latter.
//
// Outbound only, on purpose: nothing arriving on the forwarding socket is
// ever written back to the vehicle. A mirror cannot be used to fly, so
// opening one does not hand control of the aircraft to whoever happens to
// be on that subnet. (Bidirectional forwarding - QGroundControl's model -
// would; that is a deliberate difference, not an oversight.)
//
// Bytes are copied through as they arrive, not re-framed per MAVLink
// packet: a serial or TCP link delivers an arbitrary chunk of the stream,
// so one datagram may hold several packets or half of one. Every MAVLink
// receiver parses a byte stream and reassembles across reads, so this is
// what a ground station on the far end expects.
//
// The target may be a broadcast address (192.168.1.255), in which case
// every machine on that subnet listening on the port receives the feed
// without being named individually. Routers and most VPNs drop broadcast,
// so that only works within one physical LAN.
class MavlinkForwarder : public QObject
{
  Q_OBJECT
public:
  explicit MavlinkForwarder(QObject* parent = nullptr);
  ~MavlinkForwarder() override;

  // `address` is a literal IPv4/IPv6 address, not a hostname - resolution
  // would have to be asynchronous and a forwarding target is a fixed
  // machine on a known subnet in practice. Returns false (and forwarding
  // stays off) if it does not parse.
  bool setTarget(const QString& address, quint16 port);

  void setEnabled(bool enabled);
  bool isEnabled() const { return _enabled; }

  QString targetDescription() const;

  // Counted since the last setEnabled(true), for the UI's "N packets
  // (M KiB)" readout - polled rather than signalled, since it updates on
  // every single datagram at telemetry rates.
  quint64 packetsForwarded() const { return _packets; }
  quint64 bytesForwarded() const { return _bytes; }

public slots:
  // Connected to both MavlinkLink::bytesReceived and
  // MavlinkReceiver::bytesToSend, so the mirror carries the whole
  // conversation rather than only the vehicle's half of it.
  void forward(const QByteArray& data);

signals:
  // Emitted on a change of state only, never per datagram: a send failure
  // at 50 Hz would otherwise fill the status area with the same message.
  void errorOccurred(const QString& message);

private:
  bool _enabled = false;
  QHostAddress _address;
  quint16 _port = 0;
  std::unique_ptr<QUdpSocket> _socket;
  quint64 _packets = 0;
  quint64 _bytes = 0;
  // Latches so a persistent failure (target unreachable, say) reports once
  // and then stays quiet until sending works again.
  bool _sendFailed = false;
};
