#pragma once

#include <QObject>
#include <QByteArray>

// Abstract transport for receiving raw MAVLink bytes.
class MavlinkLink : public QObject
{
  Q_OBJECT
public:
  using QObject::QObject;
  ~MavlinkLink() override = default;

  virtual bool open() = 0;
  virtual void close() = 0;
  virtual void write(const QByteArray& data) = 0;

signals:
  void bytesReceived(const QByteArray& data);
  void errorOccurred(const QString& message);
};
