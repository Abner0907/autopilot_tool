#pragma once

#include <QWidget>
#include <QStringList>
#include <QVector>

#include "mavlink_receiver.h"

class QPlainTextEdit;
class QLineEdit;
class QPushButton;

// NSH shell console over MAVLink SERIAL_CONTROL, matching
// MAVLinkConsoleController/MAVLinkConsolePage.qml in FlyDynamics3/QGC (a
// simplified port: output is shown as received rather than emulating a
// full ANSI cursor-addressed terminal, since this is a lightweight
// diagnostic tool rather than a full console).
//
// Also includes mavftp_gui.py's "Quick Commands" row of one-click NSH
// commands (Bootloader Update, Parameter Reset, ESC ID Config/Version/
// Update/Stop, Ver All, Dmesg, Sensors Status, Gps Status, Sdcard Speeds,
// Check Memory, Px4io Status). ESC ID Config/Version/Update are each a
// 2-step sequence (tap_esc stop, then the actual command 2s later)
// matching update_esc_sequence/check_version_sequence/esc_id_config_sequence.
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

  void appendLocalMessage(const QString& text);
  void sendCommand(const QString& command);
  // Sends command but, until the next sendCommand(), only relays output
  // lines containing one of lineFilters (case-insensitive) to the console -
  // used by "Gps Version" so "gps status"'s full dump doesn't bury the two
  // lines that actually matter.
  void sendFilteredCommand(const QString& command, const QStringList& lineFilters);
  QPushButton* addQuickCommandButton(class QGridLayout* grid, int row, int column, const QString& label,
                                      const QString& command);
  // tap_esc stop, then (after a 2s delay) the given follow-up command -
  // matches the *_sequence() methods in mavftp_gui.py, which exist because
  // the ESC bus must be idle before tap_esc_config can use it.
  void sendEscStopThenCommand(QPushButton* button, const QString& followUpCommand, const QString& stepDescription);

  MavlinkReceiver* _receiver;
  QPlainTextEdit* _output;
  QLineEdit* _input;

  QStringList _history;
  int _historyIndex = 0;

  QVector<QPushButton*> _quickCommandButtons;

  // Active only between a sendFilteredCommand() call and the next
  // sendCommand() - see sendFilteredCommand().
  bool _filteringOutput = false;
  QStringList _filterPatterns;
  QString _filterLineBuffer;  // holds the current line's data until a '\n' completes it
};
