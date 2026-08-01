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
  connect(_allSlider, &QSlider::valueChanged, this, &MotorTestPanel::onAllSliderChanged);
  connect(_allSlider, &QSlider::sliderReleased, this,
          [this]() { applyAllSliderValue(_allSlider->value(), /*force=*/true); });

  for (int i = 0; i < kMotorCount; ++i)
  {
    _motorSliders[i] = addSlider(_slidersContainer, grid, row, QString("Motor %1").arg(i + 1), &_motorValueLabels[i]);
    connect(_motorSliders[i], &QSlider::valueChanged, this,
            [this, i](int value) { onMotorSliderChanged(i, value); });
    connect(_motorSliders[i], &QSlider::sliderReleased, this,
            [this, i]() { sendMotorValue(i, _motorSliders[i]->value(), /*force=*/true); });

    // Right at the head of the row, after "Motor N": that ESC's firmware
    // version, from the ESC_<i>_VER parameter.
    _escVersionLabels[i] = new QLabel("ESC ver: --", _slidersContainer);
    grid->addWidget(_escVersionLabels[i], row, 1);

    _motorRpmLabels[i] = new QLabel("-- rpm", _slidersContainer);
    grid->addWidget(_motorRpmLabels[i], row, 4);

    ++row;
  }

  _stopButton = new QPushButton("Stop All (1100)", _slidersContainer);
  connect(_stopButton, &QPushButton::clicked, this, &MotorTestPanel::onStopClicked);
  grid->addWidget(_stopButton, row, 0, 1, 5);

  _resendTimer = new QTimer(this);
  connect(_resendTimer, &QTimer::timeout, this, &MotorTestPanel::onResendTimeout);
  _resendTimer->start(kResendIntervalMs);

  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, &MotorTestPanel::onVehicleDiscovered);
  connect(_receiver, &MavlinkReceiver::escStatusUpdated, this, &MotorTestPanel::refreshRpmLabels);
  connect(_receiver, &MavlinkReceiver::paramValueReceived, this, &MotorTestPanel::onParamValueReceived);
  setEnabled(_receiver->hasVehicle());

  onSafetySwitchToggled(false);
}

QSlider* MotorTestPanel::addSlider(QWidget* parent, QGridLayout* layout, int row, const QString& labelText,
                                    QLabel** valueLabelOut)
{
  layout->addWidget(new QLabel(labelText, parent), row, 0);
  // Column 1 is reserved for the per-motor ESC version label (see caller).

  auto* slider = new QSlider(Qt::Horizontal, parent);
  slider->setRange(kMinPwm, kMaxPwm);
  slider->setValue(kIdlePwm);
  layout->addWidget(slider, row, 2);

  auto* valueLabel = new QLabel(QString::number(kIdlePwm), parent);
  layout->addWidget(valueLabel, row, 3);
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
    _hasSent[i] = false;
    QTimer::singleShot(i * kInterMotorStaggerMs, this, [this, i]() { _receiver->stopMotor(i + 1); });
  }
}

// Rate-limited command send for one motor: while a slider is being dragged,
// valueChanged fires on every pixel of movement - sending a MAVLink command
// on every one of those ticks floods the link and desyncs the incoming
// telemetry parser (see class comment). So during a drag this only actually
// sends once per kDragSendIntervalMs; pass force=true (used on
// sliderReleased and for one-off actions like Stop) to always send
// immediately regardless of the last send time.
void MotorTestPanel::sendMotorValue(int motorIndex, int pwmValue, bool force)
{
  if (!force && _hasSent[motorIndex] && _lastSendTimer[motorIndex].elapsed() < kDragSendIntervalMs)
  {
    return;
  }

  if (pwmValue <= kMinPwm)
  {
    _receiver->stopMotor(motorIndex + 1);
  }
  else
  {
    _receiver->testMotor(motorIndex + 1, pwmToPercent(pwmValue), kTestTimeoutSecs);
  }

  _lastSendTimer[motorIndex].start();
  _hasSent[motorIndex] = true;
}

void MotorTestPanel::onMotorSliderChanged(int motorIndex, int value)
{
  _motorValueLabels[motorIndex]->setText(QString::number(value));
  sendMotorValue(motorIndex, value, /*force=*/false);
}

void MotorTestPanel::onAllSliderChanged(int value)
{
  applyAllSliderValue(value, /*force=*/false);
}

void MotorTestPanel::applyAllSliderValue(int value, bool force)
{
  _allValueLabel->setText(QString::number(value));

  for (int i = 0; i < kMotorCount; ++i)
  {
    const QSignalBlocker blocker(_motorSliders[i]);
    _motorSliders[i]->setValue(value);
    _motorValueLabels[i]->setText(QString::number(value));

    // Stagger each motor's command by kInterMotorStaggerMs - sending all 4
    // back-to-back in the same tick was overwhelming the link/parser on the
    // vehicle side, so only the first motor's command reliably landed. See
    // mavftp_gui.py's test_all_motors/stop_all_motors for the same pattern.
    QTimer::singleShot(i * kInterMotorStaggerMs, this, [this, i, value, force]() { sendMotorValue(i, value, force); });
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
  // MAV_CMD_DO_MOTOR_TEST in FlyDynamics3/QGC. Staggered for the same
  // reason as applyAllSliderValue.
  for (int i = 0; i < kMotorCount; ++i)
  {
    const int value = _motorSliders[i]->value();
    if (value > kMinPwm)
    {
      QTimer::singleShot(i * kInterMotorStaggerMs, this,
                          [this, i, value]() { _receiver->testMotor(i + 1, pwmToPercent(value), kTestTimeoutSecs); });
    }
  }
}

void MotorTestPanel::onVehicleDiscovered()
{
  setEnabled(true);

  for (int i = 0; i < kMotorCount; ++i)
  {
    _receiver->requestParam(QString("ESC_%1_VER").arg(i));
  }
}

void MotorTestPanel::onParamValueReceived(const QString& paramId, double value, quint8 /*paramType*/)
{
  for (int i = 0; i < kMotorCount; ++i)
  {
    if (paramId == QString("ESC_%1_VER").arg(i))
    {
      _escVersionLabels[i]->setText(QString("ESC ver: %1").arg(static_cast<int>(value)));
      return;
    }
  }
}

void MotorTestPanel::refreshRpmLabels()
{
  for (int i = 0; i < kMotorCount; ++i)
  {
    const int motorNumber = i + 1;
    _motorRpmLabels[i]->setText(_receiver->hasEscRpm(motorNumber)
                                     ? QString("%1 rpm").arg(_receiver->escRpm(motorNumber))
                                     : "-- rpm");
  }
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
