#pragma once

#include <QWidget>

#include "mavlink_receiver.h"

class QSpinBox;
class QLabel;
class QPushButton;

// Lets the user view and set the COM_STEAL_MODE parameter on the connected
// vehicle via the MAVLink parameter protocol (PARAM_REQUEST_READ/PARAM_SET).
class ParamPanel : public QWidget
{
  Q_OBJECT
public:
  explicit ParamPanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

private slots:
  void onRefreshClicked();
  void onSetClicked();
  void onParamValueReceived(const QString& paramId, float value, quint8 paramType);

private:
  static constexpr const char* kParamName = "COM_STEAL_MODE";

  MavlinkReceiver* _receiver;
  QSpinBox* _valueSpin;
  QPushButton* _refreshButton;
  QPushButton* _setButton;
  QLabel* _statusLabel;

  bool _hasKnownType = false;
  quint8 _lastParamType = 0;
};
