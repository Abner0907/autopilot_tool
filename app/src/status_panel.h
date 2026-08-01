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
  void onImuMessage();

private:
  static constexpr qint64 kStaleAfterMs = 1000;

  MavlinkReceiver* _receiver;
  QElapsedTimer _lastMessageTimer;
  bool _everReceivedMessage = false;

  static constexpr double kStdWarningThreshold = 0.2;

  IndicatorLed* _imuMessageLed;
  std::array<IndicatorLed*, MavlinkReceiver::GroupCount> _groupLeds;
  std::array<QLabel*, MavlinkReceiver::GroupCount> _groupValueLabels;
  std::array<QLabel*, MavlinkReceiver::GroupCount> _groupStdLabels;
};
