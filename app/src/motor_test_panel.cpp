#include "motor_test_panel.h"

#include <QCheckBox>
#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>

MotorTestPanel::MotorTestPanel(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent), _receiver(receiver)
{
  auto* mainLayout = new QVBoxLayout(this);

  auto* warningLabel =
      new QLabel("Moving the sliders will cause the motors to spin. Make sure you remove all props.", this);
  warningLabel->setWordWrap(true);
  mainLayout->addWidget(warningLabel);

  _safetySwitch = new QCheckBox("Propellers are removed - Enable motor sliders", this);
  connect(_safetySwitch, &QCheckBox::toggled, this, &MotorTestPanel::onSafetySwitchToggled);
  mainLayout->addWidget(_safetySwitch);

  _safetyStatusLabel = new QLabel(this);
  mainLayout->addWidget(_safetyStatusLabel);

  // Everything that can actually move a motor lives in here, so it can be
  // locked out purely by the safety switch, independent of the panel's
  // overall enabled state (which just tracks whether a vehicle is present).
  _slidersContainer = new QWidget(this);
  auto* grid = new QGridLayout(_slidersContainer);
  mainLayout->addWidget(_slidersContainer);

  int row = 0;
  _allSlider = addSlider(_slidersContainer, grid, row++, "All motors", &_allValueLabel);
  connect(_allSlider, &QSlider::sliderMoved, this, &MotorTestPanel::onAllSliderMoved);
  connect(_allSlider, &QSlider::valueChanged, this, &MotorTestPanel::onAllSliderChanged);

  for (int i = 0; i < kMotorCount; ++i)
  {
    _motorSliders[i] = addSlider(_slidersContainer, grid, row++, QString("Motor %1").arg(i + 1), &_motorValueLabels[i]);
    connect(_motorSliders[i], &QSlider::sliderMoved, this, [this, i](int value) { onMotorSliderMoved(i, value); });
    connect(_motorSliders[i], &QSlider::valueChanged, this,
            [this, i](int value) { onMotorSliderChanged(i, value); });
  }

  _stopButton = new QPushButton("Stop All (1100)", _slidersContainer);
  connect(_stopButton, &QPushButton::clicked, this, &MotorTestPanel::onStopClicked);
  grid->addWidget(_stopButton, row, 0, 1, 3);

  _resendTimer = new QTimer(this);
  connect(_resendTimer, &QTimer::timeout, this, &MotorTestPanel::onResendTimeout);
  _resendTimer->start(kResendIntervalMs);

  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, &MotorTestPanel::onVehicleDiscovered);
  setEnabled(_receiver->hasVehicle());

  onSafetySwitchToggled(false);
}

QSlider* MotorTestPanel::addSlider(QWidget* parent, QGridLayout* layout, int row, const QString& labelText,
                                    QLabel** valueLabelOut)
{
  layout->addWidget(new QLabel(labelText, parent), row, 0);

  auto* slider = new QSlider(Qt::Horizontal, parent);
  slider->setRange(kMinPwm, kMaxPwm);
  slider->setValue(kIdlePwm);
  // Only fire valueChanged (which sends a command) when the drag ends or the
  // value is set programmatically - not on every intermediate tick while
  // dragging. See the class comment for why.
  slider->setTracking(false);
  layout->addWidget(slider, row, 1);

  auto* valueLabel = new QLabel(QString::number(kIdlePwm), parent);
  layout->addWidget(valueLabel, row, 2);
  *valueLabelOut = valueLabel;

  return slider;
}

double MotorTestPanel::pwmToPercent(int pwmValue)
{
  return (pwmValue - kMinPwm) * 100.0 / (kMaxPwm - kMinPwm);
}

void MotorTestPanel::resetAllToIdle()
{
  const QSignalBlocker allBlocker(_allSlider);
  _allSlider->setValue(kIdlePwm);
  _allValueLabel->setText(QString::number(kIdlePwm));

  for (int i = 0; i < kMotorCount; ++i)
  {
    const QSignalBlocker blocker(_motorSliders[i]);
    _motorSliders[i]->setValue(kIdlePwm);
    _motorValueLabels[i]->setText(QString::number(kIdlePwm));
  }
}

void MotorTestPanel::stopAllMotors()
{
  for (int i = 0; i < kMotorCount; ++i)
  {
    _receiver->stopMotor(i + 1);
  }
}

void MotorTestPanel::onMotorSliderMoved(int motorIndex, int value)
{
  _motorValueLabels[motorIndex]->setText(QString::number(value));
}

void MotorTestPanel::onMotorSliderChanged(int motorIndex, int value)
{
  _motorValueLabels[motorIndex]->setText(QString::number(value));
  if (value <= kMinPwm)
  {
    _receiver->stopMotor(motorIndex + 1);
  }
  else
  {
    _receiver->testMotor(motorIndex + 1, pwmToPercent(value), kTestTimeoutSecs);
  }
}

void MotorTestPanel::onAllSliderMoved(int value)
{
  _allValueLabel->setText(QString::number(value));
}

void MotorTestPanel::onAllSliderChanged(int value)
{
  _allValueLabel->setText(QString::number(value));

  for (int i = 0; i < kMotorCount; ++i)
  {
    const QSignalBlocker blocker(_motorSliders[i]);
    _motorSliders[i]->setValue(value);
    _motorValueLabels[i]->setText(QString::number(value));
  }

  if (value <= kMinPwm)
  {
    stopAllMotors();
  }
  else
  {
    const double percent = pwmToPercent(value);
    for (int i = 0; i < kMotorCount; ++i)
    {
      _receiver->testMotor(i + 1, percent, kTestTimeoutSecs);
    }
  }
}

void MotorTestPanel::onStopClicked()
{
  resetAllToIdle();
  stopAllMotors();
}

void MotorTestPanel::onResendTimeout()
{
  if (!_safetySwitch->isChecked())
  {
    return;
  }

  // The vehicle only holds a motor test throttle for kTestTimeoutSecs, so
  // any motor currently above idle needs a steady stream of commands to
  // keep running - matching Vehicle::_commandCanBeDuplicated's handling of
  // MAV_CMD_DO_MOTOR_TEST in FlyDynamics3/QGC.
  for (int i = 0; i < kMotorCount; ++i)
  {
    const int value = _motorSliders[i]->value();
    if (value > kMinPwm)
    {
      _receiver->testMotor(i + 1, pwmToPercent(value), kTestTimeoutSecs);
    }
  }
}

void MotorTestPanel::onVehicleDiscovered()
{
  setEnabled(true);
}

void MotorTestPanel::onSafetySwitchToggled(bool checked)
{
  _slidersContainer->setEnabled(checked);
  _safetyStatusLabel->setText(checked ? "Careful: Motor sliders are enabled"
                                       : "Propellers are removed - Enable motor sliders");

  if (!checked)
  {
    // Snap back to idle and tell the vehicle to stop immediately, same as
    // toggling the safety switch off in MotorComponent.qml.
    resetAllToIdle();
    if (_receiver->hasVehicle())
    {
      stopAllMotors();
    }
  }
}
