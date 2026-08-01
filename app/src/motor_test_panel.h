#pragma once

#include <QWidget>
#include <array>

#include "mavlink_receiver.h"

class QSlider;
class QLabel;
class QPushButton;
class QCheckBox;
class QTimer;
class QWidget;

// Lets the user drive MAV_CMD_DO_MOTOR_TEST via sliders: each of the 4
// motors can be tested individually (shown as 1100-1900 PWM), and a master
// slider drives all 4 together. Loosely mirrors MotorComponent::motorTest in
// FlyDynamics3/QGC, but sends MOTOR_TEST_THROTTLE_PERCENT on the wire (see
// mavlink_receiver.h) rather than an absolute PWM value.
//
// As in MotorComponent.qml, the sliders are locked out behind an explicit
// "propellers removed" safety switch that the user must check before any
// slider becomes interactive; unchecking it snaps every motor back to idle
// and sends an explicit stop.
//
// Sliders only send while being dragged if the mouse is released or the
// value is set programmatically (tracking is off) - sending on every
// intermediate tick while dragging was flooding the link with commands,
// which was starving the incoming telemetry stream and desyncing the
// MAVLink parser (all status LEDs going red). The label still updates live
// via sliderMoved for visual feedback.
class MotorTestPanel : public QWidget
{
  Q_OBJECT
public:
  explicit MotorTestPanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

private slots:
  void onMotorSliderMoved(int motorIndex, int value);
  void onMotorSliderChanged(int motorIndex, int value);
  void onAllSliderMoved(int value);
  void onAllSliderChanged(int value);
  void onStopClicked();
  void onResendTimeout();
  void onVehicleDiscovered();
  void onSafetySwitchToggled(bool checked);

private:
  static constexpr int kMotorCount = 4;
  static constexpr int kMinPwm = 1100;
  static constexpr int kMaxPwm = 1900;
  static constexpr int kIdlePwm = 1100;
  static constexpr int kTestTimeoutSecs = 3;
  static constexpr int kResendIntervalMs = 1000;

  QSlider* addSlider(QWidget* parent, class QGridLayout* layout, int row, const QString& labelText, QLabel** valueLabelOut);
  void resetAllToIdle();
  void stopAllMotors();
  static double pwmToPercent(int pwmValue);

  MavlinkReceiver* _receiver;

  QCheckBox* _safetySwitch;
  QLabel* _safetyStatusLabel;
  QWidget* _slidersContainer;

  QSlider* _allSlider;
  QLabel* _allValueLabel;
  std::array<QSlider*, kMotorCount> _motorSliders;
  std::array<QLabel*, kMotorCount> _motorValueLabels;
  QPushButton* _stopButton;
  QTimer* _resendTimer;
};
