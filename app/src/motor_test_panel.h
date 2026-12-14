#pragma once

#include <QWidget>
#include <QElapsedTimer>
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
// While a slider is being dragged, commands are rate-limited to at most one
// every kDragSendIntervalMs (instead of one per pixel of drag, or none at
// all until release) - sending on every intermediate tick was flooding the
// link and desyncing the MAVLink parser (all status LEDs going red), but
// only sending on release meant the motor never visibly responded while
// the slider was actively being moved. The label always updates live via
// sliderMoved regardless of whether a command was actually sent that tick.
//
// Each of the 4 motor rows also shows the live ESC RPM for that motor, read
// from ESC_STATUS's rpm[4] (ESCs are indexed in motor order), and - right
// after the "Motor N" label, at the head of the row - that ESC's firmware
// version, read from the ESC_%d_VER parameter (ESC_0_VER..ESC_3_VER).
class MotorTestPanel : public QWidget
{
  Q_OBJECT
public:
  explicit MotorTestPanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

  // Status pill ("SAFETY LOCKED" / "UNLOCKED" / "MOTORS ACTIVE") suitable for
  // placing in the parent card's header.
  QLabel* statusBadge() const { return _statusBadge; }

private slots:
  void onMotorSliderChanged(int motorIndex, int value);
  void onAllSliderChanged(int value);
  void onStopClicked();
  void onResendTimeout();
  void onVehicleDiscovered();
  void onSafetySwitchToggled(bool checked);
  void refreshRpmLabels();
  void onParamValueReceived(const QString& paramId, double value, quint8 paramType);

private:
  static constexpr int kMotorCount = 4;
  static constexpr int kMinPwm = 1100;
  static constexpr int kMaxPwm = 1900;
  static constexpr int kIdlePwm = 1100;
  static constexpr int kTestTimeoutSecs = 3;
  static constexpr int kResendIntervalMs = 1000;
  static constexpr int kDragSendIntervalMs = 200;
  // Commands to different motors sent back-to-back in the same tick can
  // overwhelm the link/parser on the vehicle side - mavftp_gui.py's
  // test_all_motors/stop_all_motors stagger each motor's command by 20ms
  // for exactly this reason, so do the same here.
  static constexpr int kInterMotorStaggerMs = 20;

  QSlider* addSlider(QWidget* parent, class QGridLayout* layout, int row, const QString& labelText, QLabel** valueLabelOut);
  void resetAllToIdle();
  void stopAllMotors();
  void sendMotorValue(int motorIndex, int pwmValue, bool force);
  void applyAllSliderValue(int value, bool force);
  static double pwmToPercent(int pwmValue);

  MavlinkReceiver* _receiver;

  QCheckBox* _safetySwitch;
  QLabel* _safetyStatusLabel;
  QLabel* _statusBadge = nullptr;
  QWidget* _safetyBox = nullptr;
  QWidget* _slidersContainer;

  QSlider* _allSlider;
  QLabel* _allValueLabel;
  std::array<QSlider*, kMotorCount> _motorSliders;
  std::array<QLabel*, kMotorCount> _motorValueLabels;
  std::array<QLabel*, kMotorCount> _motorRpmLabels;
  std::array<QLabel*, kMotorCount> _escVersionLabels;
  std::array<QElapsedTimer, kMotorCount> _lastSendTimer;
  std::array<bool, kMotorCount> _hasSent{};
  QPushButton* _stopButton;
  QTimer* _resendTimer;
};
