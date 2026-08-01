#pragma once

#include <QWidget>

#include "mavlink_receiver.h"

class QPlainTextEdit;

// Prints every reassembled STATUSTEXT message (see
// MavlinkReceiver::handleStatusText), color-coded by MAV_SEVERITY, in a
// scrolling log at the bottom of the window.
class StatusTextPanel : public QWidget
{
  Q_OBJECT
public:
  explicit StatusTextPanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

private slots:
  void onStatusTextReceived(const QString& text, quint8 severity);

private:
  static QString severityLabel(quint8 severity);
  static QString severityColor(quint8 severity);

  QPlainTextEdit* _log;
};
