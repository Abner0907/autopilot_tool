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

  const std::array<const char*, MavlinkReceiver::GroupCount> groupLabels = {
    "Accel (xacc, yacc, zacc)",   "Gyro (xgyro, ygyro, zgyro)",
    "Mag (xmag, ymag, zmag)",     "Pressure Alt (pressure_alt)",
    "Distance Sensor (current_distance)", "Battery Lock (fault_bitmask)"
  };

  int row = 0;
  _imuMessageLed = new IndicatorLed(this);
  layout->addWidget(_imuMessageLed, row, 0);
  layout->addWidget(new QLabel("HIGHRES_IMU received", this), row, 1);
  ++row;

  for (int i = 0; i < MavlinkReceiver::GroupCount; ++i)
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
