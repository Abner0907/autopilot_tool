#include "status_panel.h"

#include <QGridLayout>
#include <QLabel>
#include <QPainter>
#include <QTimer>

IndicatorLed::IndicatorLed(QWidget* parent) : QWidget(parent)
{
  setFixedSize(20, 20);
}

void IndicatorLed::setState(State state)
{
  if (_state != state)
  {
    _state = state;
    update();
  }
}

void IndicatorLed::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.setPen(QPen(Qt::black, 1));

  QColor color;
  switch (_state)
  {
    case State::Green:
      color = QColor(0x2e, 0xb8, 0x2e);
      break;
    case State::Yellow:
      color = QColor(0xe6, 0xc2, 0x00);
      break;
    case State::Red:
    default:
      color = QColor(0xc9, 0x2b, 0x2b);
      break;
  }
  painter.setBrush(color);
  painter.drawEllipse(rect().adjusted(1, 1, -1, -1));
}

StatusPanel::StatusPanel(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent), _receiver(receiver)
{
  auto* layout = new QGridLayout(this);

  const std::array<const char*, MavlinkReceiver::BatteryComm + 1> groupLabels = {
    "Accel (xacc, yacc, zacc)", "Gyro (xgyro, ygyro, zgyro)", "Mag (xmag, ymag, zmag)",
    "Pressure Alt (pressure_alt)", "Distance Sensor (current_distance)", "Battery Comm (id)"
  };

  int row = 0;
  _imuMessageLed = new IndicatorLed(this);
  layout->addWidget(_imuMessageLed, row, 0);
  layout->addWidget(new QLabel("HIGHRES_IMU received", this), row, 1);
  ++row;

  for (int i = 0; i <= MavlinkReceiver::BatteryComm; ++i)
  {
    _groupLeds[i] = new IndicatorLed(this);
    layout->addWidget(_groupLeds[i], row, 0);
    layout->addWidget(new QLabel(groupLabels[i], this), row, 1);

    _groupValueLabels[i] = new QLabel("--", this);
    layout->addWidget(_groupValueLabels[i], row, 2);

    _groupStdLabels[i] = new QLabel("", this);
    layout->addWidget(_groupStdLabels[i], row, 3);

    ++row;
  }

  // Left/right locks share one line rather than a row each: fault_bitmask
  // is a single value covering both, so seeing them side by side (with an
  // "L"/"R" tag on each LED) reads more naturally than two near-identical
  // rows.
  {
    auto* lockLeds = new QWidget(this);
    auto* lockLedsLayout = new QHBoxLayout(lockLeds);
    lockLedsLayout->setContentsMargins(0, 0, 0, 0);
    lockLedsLayout->setSpacing(4);

    _groupLeds[MavlinkReceiver::BatteryLockLeft] = new IndicatorLed(lockLeds);
    lockLedsLayout->addWidget(_groupLeds[MavlinkReceiver::BatteryLockLeft]);
    lockLedsLayout->addWidget(new QLabel("L", lockLeds));

    _groupLeds[MavlinkReceiver::BatteryLockRight] = new IndicatorLed(lockLeds);
    lockLedsLayout->addWidget(_groupLeds[MavlinkReceiver::BatteryLockRight]);
    lockLedsLayout->addWidget(new QLabel("R", lockLeds));

    layout->addWidget(lockLeds, row, 0);
    layout->addWidget(new QLabel("Battery Lock (fault_bitmask)", this), row, 1);

    _groupValueLabels[MavlinkReceiver::BatteryLockLeft] = new QLabel("--", this);
    layout->addWidget(_groupValueLabels[MavlinkReceiver::BatteryLockLeft], row, 2);

    _groupStdLabels[MavlinkReceiver::BatteryLockLeft] = new QLabel("", this);
    layout->addWidget(_groupStdLabels[MavlinkReceiver::BatteryLockLeft], row, 3);

    // BatteryLockRight's value/std labels are still updated by refresh()
    // (it loops over every Group uniformly) but aren't placed in the grid -
    // the left label above already shows fault_bitmask, and both groups
    // always carry the same raw value (see handleBatteryStatus()). Left
    // unparented-from-layout, Qt would otherwise float them at (0,0) inside
    // this widget, overlapping the "HIGHRES_IMU received" row above - so
    // keep them hidden.
    _groupValueLabels[MavlinkReceiver::BatteryLockRight] = new QLabel(this);
    _groupValueLabels[MavlinkReceiver::BatteryLockRight]->hide();
    _groupStdLabels[MavlinkReceiver::BatteryLockRight] = new QLabel(this);
    _groupStdLabels[MavlinkReceiver::BatteryLockRight]->hide();

    ++row;
  }

  connect(_receiver, &MavlinkReceiver::highresImuUpdated, this, &StatusPanel::onImuMessage);
  connect(_receiver, &MavlinkReceiver::distanceSensorUpdated, this, &StatusPanel::refresh);
  connect(_receiver, &MavlinkReceiver::batteryStatusUpdated, this, &StatusPanel::refresh);

  auto* timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, &StatusPanel::refresh);
  timer->start(200);
}

void StatusPanel::onImuMessage()
{
  _lastMessageTimer.start();
  _everReceivedMessage = true;
  refresh();
}

void StatusPanel::refresh()
{
  const bool imuFresh = _everReceivedMessage && _lastMessageTimer.elapsed() <= kStaleAfterMs;
  _imuMessageLed->setState(imuFresh ? IndicatorLed::State::Green : IndicatorLed::State::Red);

  for (int i = 0; i < MavlinkReceiver::GroupCount; ++i)
  {
    const auto group = static_cast<MavlinkReceiver::Group>(i);
    const qint64 ms = _receiver->msSinceLastChange(group);
    const bool fresh = ms >= 0 && ms <= kStaleAfterMs;

    const bool hasStd = _receiver->hasStdValue(group);
    const double std = _receiver->stdValue(group);
    const bool unstable = hasStd && std > kStdWarningThreshold;

    IndicatorLed::State state = IndicatorLed::State::Red;
    if (fresh)
    {
      state = unstable ? IndicatorLed::State::Yellow : IndicatorLed::State::Green;
    }
    _groupLeds[i]->setState(state);

    _groupValueLabels[i]->setText(_receiver->hasDisplayValue(group)
                                       ? QString::number(_receiver->displayValue(group), 'f', 3)
                                       : "--");
    _groupStdLabels[i]->setText(hasStd ? QString("std %1").arg(std, 0, 'f', 3) : "");
  }
}
