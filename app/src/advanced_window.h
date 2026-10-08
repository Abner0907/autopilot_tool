#pragma once

#include <QWidget>

#include "mavlink_receiver.h"

class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QCheckBox;
class QTableWidget;

// Hidden "Advanced" tool window: send an arbitrary PARAM_SET and watch the
// PARAM_VALUE the vehicle answers with, or - on its "Send message" tab
// (MavlinkSendPanel) - send any common-dialect message, field by field.
//
// Deliberately not reachable from the toolbar - it writes whatever
// parameter name the operator types, with no metadata check and no enum
// list to keep them inside sane values, which is a good way to misconfigure
// a vehicle by accident. MainWindow unlocks it behind a deliberate gesture
// (ten consecutive clicks on the attitude indicator) so it can't be found
// by wandering around the UI.
//
// Everything on the wire goes through MavlinkReceiver::setParam()/
// requestParam(), so the value encoding is the same mavlink_param_union_t
// bit-packing the rest of the app uses - a PARAM_SET sent from here is
// byte-for-byte what ParamPanel would send for the same value and type.
class AdvancedWindow : public QWidget
{
  Q_OBJECT
public:
  explicit AdvancedWindow(MavlinkReceiver* receiver, QWidget* parent = nullptr);

private slots:
  void onSetClicked();
  void onReadClicked();
  void onParamValueReceived(const QString& paramId, double value, quint8 paramType);
  void onVehicleDiscovered();

private:
  static QString typeName(quint8 paramType);
  quint8 selectedType() const;
  void appendRow(const QString& paramId, double value, quint8 paramType, const QString& note);
  void setStatus(const QString& message, const QString& color = QString());
  void updateEnabledState();

  MavlinkReceiver* _receiver;

  QLineEdit* _nameEdit;
  QComboBox* _typeCombo;
  QLineEdit* _valueEdit;
  QPushButton* _setButton;
  QPushButton* _readButton;
  QCheckBox* _onlyThisParam;
  QLabel* _statusLabel;
  QTableWidget* _table;

  // The name of the most recent PARAM_SET, so its PARAM_VALUE echo can be
  // called out as the confirmation it is rather than lost among unrelated
  // traffic.
  QString _pendingName;
  double _pendingValue = 0.0;
};
