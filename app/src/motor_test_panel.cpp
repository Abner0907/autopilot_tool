#include "motor_test_panel.h"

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
  auto* grid = new QGridLayout;
  mainLayout->addLayout(grid);

  int row = 0;
  _allSlider = addSlider(this, grid, row++, "All motors", &_allValueLabel);
  connect(_allSlider, &QSlider::valueChanged, this, &MotorTestPanel::onAllSliderChanged);

  for (int i = 0; i < kMotorCount; ++i)
  {
    _motorSliders[i] = addSlider(this, grid, row++, QString("Motor %1").arg(i + 1), &_motorValueLabels[i]);
    connect(_motorSliders[i], &QSlider::valueChanged, this,
            [this, i](int value) { onMotorSliderChanged(i, value); });
  }

  _stopButton = new QPushButton("Stop All (1100)", this);
  connect(_stopButton, &QPushButton::clicked, this, &MotorTestPanel::onStopClicked);
  mainLayout->addWidget(_stopButton);

  _resendTimer = new QTimer(this);
  connect(_resendTimer, &QTimer::timeout, this, &MotorTestPanel::onResendTimeout);
  _resendTimer->start(kResendIntervalMs);

  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, &MotorTestPanel::onVehicleDiscovered);
  setEnabled(_receiver->hasVehicle());
}

QSlider* MotorTestPanel::addSlider(QWidget* parent, QGridLayout* layout, int row, const QString& labelText,
                                    QLabel** valueLabelOut)
{
  layout->addWidget(new QLabel(labelText, parent), row, 0);

  auto* slider = new QSlider(Qt::Horizontal, parent);
  slider->setRange(kMinPwm, kMaxPwm);
  slider->setValue(kIdlePwm);
  layout->addWidget(slider, row, 1);

  auto* valueLabel = new QLabel(QString::number(kIdlePwm), parent);
  layout->addWidget(valueLabel, row, 2);
  *valueLabelOut = valueLabel;

  return slider;
}

void MotorTestPanel::onMotorSliderChanged(int motorIndex, int value)
{
  _motorValueLabels[motorIndex]->setText(QString::number(value));
  _receiver->testMotor(motorIndex + 1, value, kTestTimeoutSecs);
}

void MotorTestPanel::onAllSliderChanged(int value)
{
  _allValueLabel->setText(QString::number(value));

  for (int i = 0; i < kMotorCount; ++i)
  {
    const QSignalBlocker blocker(_motorSliders[i]);
    _motorSliders[i]->setValue(value);
    _motorValueLabels[i]->setText(QString::number(value));
    _receiver->testMotor(i + 1, value, kTestTimeoutSecs);
  }
}

void MotorTestPanel::onStopClicked()
{
  const QSignalBlocker allBlocker(_allSlider);
  _allSlider->setValue(kIdlePwm);
  _allValueLabel->setText(QString::number(kIdlePwm));

  for (int i = 0; i < kMotorCount; ++i)
  {
    const QSignalBlocker blocker(_motorSliders[i]);
    _motorSliders[i]->setValue(kIdlePwm);
    _motorValueLabels[i]->setText(QString::number(kIdlePwm));
    _receiver->testMotor(i + 1, kIdlePwm, kTestTimeoutSecs);
  }
}

void MotorTestPanel::onResendTimeout()
{
  // The vehicle only holds a motor test throttle for kTestTimeoutSecs, so
  // any motor currently above idle needs a steady stream of commands to
  // keep running - matching Vehicle::_commandCanBeDuplicated's handling of
  // MAV_CMD_DO_MOTOR_TEST in FlyDynamics3/QGC.
  for (int i = 0; i < kMotorCount; ++i)
  {
    const int value = _motorSliders[i]->value();
    if (value != kIdlePwm)
    {
      _receiver->testMotor(i + 1, value, kTestTimeoutSecs);
    }
  }
}

void MotorTestPanel::onVehicleDiscovered()
{
  setEnabled(true);
}
