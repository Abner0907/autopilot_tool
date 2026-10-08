#pragma once

#include <QWidget>

#include <vector>

#include "mavlink_receiver.h"

class QComboBox;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QPushButton;
class QSpinBox;
class QTableWidget;

// The Advanced window's "Send message" tab: build any message the vendored
// common dialect defines, field by field, and put it on the wire with a
// hand-picked header sysid/compid.
//
// The field form is generated from the dialect's MAVLINK_USE_MESSAGE_INFO
// table - the same reflection MavlinkInspector reads with - so every
// message is covered without per-message code. Values are written at each
// field's wire_offset and the packet is finalized with the dialect's own
// CRC extra and min/max lengths, so what goes out is a well-formed packet
// any MAVLink parser accepts, sent through MavlinkReceiver's link like
// everything else.
//
// sysid/compid default to 1/1 - the packet claims to come from the
// autopilot, not from this GCS (MavlinkReceiver::ownSystemId(), 255/190).
// That is deliberate: impersonating a component is what this tab is for.
class MavlinkSendPanel : public QWidget
{
  Q_OBJECT
public:
  explicit MavlinkSendPanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

private slots:
  void onMessageChanged();
  void onSearchTextChanged(const QString& text);
  void onSendClicked();

private:
  struct MessageEntry
  {
    QString name;
    quint32 msgid;
  };

  // False while a search matches nothing and the list is empty.
  bool hasSelection() const;
  quint32 selectedMsgid() const;
  // Packs the form into `msg`. On failure returns false with `error` naming
  // the offending field, and nothing should be sent.
  bool buildMessage(mavlink_message_t& msg, QString& error) const;
  void setStatus(const QString& message, const QString& color = QString());

  MavlinkReceiver* _receiver;

  // Every message the form can build, in id order. The combo only ever
  // holds the subset matching the current search.
  std::vector<MessageEntry> _messages;

  QLineEdit* _searchEdit;
  QLabel* _matchLabel;

  QComboBox* _messageCombo;
  QSpinBox* _sysidSpin;
  QSpinBox* _compidSpin;
  QTableWidget* _fieldTable;
  QPushButton* _sendButton;
  QLabel* _statusLabel;
  QPlainTextEdit* _log;
};
