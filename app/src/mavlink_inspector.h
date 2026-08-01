#pragma once

#include <QObject>
#include <QMap>
#include <QString>
#include <QTimer>
#include <QVector>

#include <mavlink.h>

// Generic MAVLink message/field browser with live update rates, modeled on
// QGCMAVLinkMessage/QGCMAVLinkMessageField and
// MAVLinkInspectorController::_refreshFrequency in FlyDynamics3/QGC.
//
// Unlike the rest of this app (which has one handler per known message),
// this uses mavlink_get_message_info() reflection to work with ANY
// message/field without per-message code - the same technique
// QGCMAVLinkMessage::_updateFields uses to read straight from the
// message's payload buffer at each field's wire_offset.
class MavlinkInspector : public QObject
{
  Q_OBJECT
public:
  struct Field
  {
    QString name;
    QString displayValue;
    double numericValue = 0.0;
    bool isNumeric = false;
  };

  explicit MavlinkInspector(QObject* parent = nullptr);

  // msgid -> "NAME (msgid)", sorted by name, for every message type seen so far.
  QStringList messageLabels() const;
  quint32 msgidForLabel(const QString& label) const;

  double rateHz(quint32 msgid) const;

  // Decodes every field of the given message's most recently received
  // instance. Numeric scalar fields are usable for plotting; numeric
  // arrays are expanded into "name[0]", "name[1]", ... entries, matching
  // QGCMAVLinkMessage's constructor; char/string fields are display-only.
  QVector<Field> fields(quint32 msgid) const;

public slots:
  void onMessageReceived(const mavlink_message_t& message);

signals:
  // A previously-unseen message type showed up - message list should refresh.
  void newMessageSeen();
  // Rates were recomputed (once per second).
  void ratesUpdated();

private slots:
  void refreshRates();

private:
  struct Entry
  {
    QString name;
    mavlink_message_t lastMessage{};
    quint32 countSinceLastTick = 0;
    double rateHz = 0.0;
  };

  QMap<quint32, Entry> _entries;
  QTimer _rateTimer;
};
