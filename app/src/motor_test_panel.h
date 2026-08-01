#pragma once

#include <QWidget>
#include <array>

#include "mavlink_receiver.h"

class QSlider;
class QLabel;
class QPushButton;
class QTimer;

// Lets the user drive MAV_CMD_DO_MOTOR_TEST via sliders: each of the 4
// motors can be tested individually (1100-1900 PWM), and a master slider
// drives all 4 together. Mirrors MotorComponent::motorTest in
// FlyDynamics3/QGC, but sends an absolute PWM value (MOTOR_TEST_THROTTLE_PWM)
// instead of a throttle percentage.
class MotorTestPanel : public QWidget
{
  Q_OBJECT
public:
  explicit MotorTestPanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

private slots:
  void onMotorSliderChanged(int motorIndex, int value);
  void onAllSliderChanged(int value);
  void onStopClicked();
  void onResendTimeout();
  void onVehicleDiscovered();

private:
  static constexpr int kMotorCount = 4;
  static constexpr int kMinPwm = 1100;
  static constexpr int kMaxPwm = 1900;
  static constexpr int kIdlePwm = 1100;
  static constexpr int kTestTimeoutSecs = 3;
  static constexpr int kResendIntervalMs = 1000;

  QSlider* addSlider(QWidget* parent, class QGridLayout* layout, int row, const QString& labelText, QLabel** valueLabelOut);

  MavlinkReceiver* _receiver;

  QSlider* _allSlider;
  QLabel* _allValueLabel;
  std::array<QSlider*, kMotorCount> _motorSliders;
  std::array<QLabel*, kMotorCount> _motorValueLabels;
  QPushButton* _stopButton;
  QTimer* _resendTimer;
};
