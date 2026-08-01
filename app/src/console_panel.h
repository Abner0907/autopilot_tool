#pragma once

#include <QWidget>
#include <QStringList>

#include "mavlink_receiver.h"

class QPlainTextEdit;
class QLineEdit;

// NSH shell console over MAVLink SERIAL_CONTROL, matching
// MAVLinkConsoleController/MAVLinkConsolePage.qml in FlyDynamics3/QGC (a
// simplified port: output is shown as received rather than emulating a
// full ANSI cursor-addressed terminal, since this is a lightweight
// diagnostic tool rather than a full console).
class ConsolePanel : public QWidget
{
  Q_OBJECT
public:
  explicit ConsolePanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

private slots:
  void onConsoleDataReceived(const QByteArray& data);
  void onReturnPressed();
  void onVehicleDiscovered();

protected:
  bool eventFilter(QObject* watched, QEvent* event) override;

private:
  static QString stripAnsiCodes(const QString& text);

  MavlinkReceiver* _receiver;
  QPlainTextEdit* _output;
  QLineEdit* _input;

  QStringList _history;
  int _historyIndex = 0;
};
