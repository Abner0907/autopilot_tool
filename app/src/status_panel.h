#pragma once

#include <QWidget>
#include <QLabel>
#include <QElapsedTimer>
#include <array>

#include "mavlink_receiver.h"

// Simple colored-circle indicator: green while fresh and stable, yellow
// while fresh but unstable (std dev over threshold), red once stale/faulted.
class IndicatorLed : public QWidget
{
  Q_OBJECT
public:
  enum class State
  {
    Red,
    Yellow,
    Green
  };

  explicit IndicatorLed(QWidget* parent = nullptr);
  void setState(State state);

protected:
  void paintEvent(QPaintEvent* event) override;

private:
  State _state = State::Red;
};

class StatusPanel : public QWidget
{
  Q_OBJECT
public:
  explicit StatusPanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

private slots:
  void refresh();
  // A SCALED_IMU/SCALED_IMU2 arrived, for the "received" LED of that unit.
  void onImuMessage(int ahrs);

private:
  // How long a group's last good report keeps its indicator green. The
  // window has to be longer than the interval the message that feeds it
  // arrives at, or the indicator goes red between reports instead of
  // showing the state the vehicle is in.
  static constexpr qint64 kStaleAfterMs = 1000;
  // BATTERY_STATUS arrives at 0.5 Hz - one every two seconds - so the
  // second half of every gap would be red under the window above, and the
  // battery lock LEDs blinked red/green once a second while nothing was
  // wrong. Five seconds is two and a half of those messages, so it takes
  // a real silence to go red. A fault does not wait for it: the receiver
  // clears the group's "ever updated" flag and the LED goes red on the
  // message that reports it (see handleBatteryStatus()). The GPS rows and
  // the event flags are streamed slowly too and use the same window.
  static constexpr qint64 kSlowMessageStaleAfterMs = 5000;
  // The window for one group, per the rate of the message behind it.
  static qint64 staleAfterMs(MavlinkReceiver::Group group);
  // "3D fix, 18 sats, eph 0.62" for one GPS module.
  QString gpsSummary(MavlinkReceiver::Group group) const;
  // Pins each value column to its widest possible text so the boxes do
  // not resize as telemetry ticks - see the definition.
  void reserveValueColumnWidths();

  MavlinkReceiver* _receiver;
  // One per AHRS: when its last SCALED_IMU arrived, and whether one ever
  // has.
  std::array<QElapsedTimer, MavlinkReceiver::AhrsCount> _lastImuMessageTimer;
  std::array<bool, MavlinkReceiver::AhrsCount> _everReceivedImu{};

  static constexpr double kStdWarningThreshold = 0.2;

  std::array<IndicatorLed*, MavlinkReceiver::AhrsCount> _imuMessageLeds;
  std::array<IndicatorLed*, MavlinkReceiver::GroupCount> _groupLeds;
  std::array<QLabel*, MavlinkReceiver::GroupCount> _groupValueLabels;
  std::array<QLabel*, MavlinkReceiver::GroupCount> _groupStdLabels;
};
