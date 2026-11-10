#pragma once

#include <QDialog>
#include <memory>

#include "mavlink_link.h"

class QComboBox;
class QSpinBox;
class QStackedWidget;
class QLineEdit;

// Startup dialog letting the user pick Serial, UDP or TCP and its
// parameters, then constructs the corresponding MavlinkLink when accepted.
class ConnectDialog : public QDialog
{
  Q_OBJECT
public:
  explicit ConnectDialog(QWidget* parent = nullptr);

  // Valid only after the dialog was accepted.
  std::unique_ptr<MavlinkLink> takeLink();

private slots:
  void onConnectClicked();
  void refreshSerialPorts();

private:
  // The last connection that opened is remembered, so the dialog comes back
  // with it filled in rather than with the defaults - after a disconnect,
  // and on the next start.
  void loadSettings();
  void saveSettings() const;

  QComboBox* _typeCombo;
  QStackedWidget* _stack;

  // Serial page
  QComboBox* _portCombo;
  QComboBox* _baudCombo;

  // UDP page
  QSpinBox* _udpPortSpin;
  QLineEdit* _udpAddressEdit;
  QSpinBox* _udpLocalPortSpin;
  QLineEdit* _udpLocalAddressEdit;

  // TCP page
  QLineEdit* _tcpLocalAddressEdit;
  QSpinBox* _tcpLocalPortSpin;
  QLineEdit* _tcpAddressEdit;
  QSpinBox* _tcpPortSpin;

  std::unique_ptr<MavlinkLink> _link;
};
