#pragma once

#include <QWidget>
#include <QLabel>
#include <QElapsedTimer>
#include <array>

#include "mavlink_receiver.h"

// Simple colored-circle indicator that is green while "fresh" and red once
// no update has been observed for more than staleAfterMs.
class IndicatorLed : public QWidget
{
  Q_OBJECT
public:
  explicit IndicatorLed(QWidget* parent = nullptr);
  void setActive(bool active);

protected:
  void paintEvent(QPaintEvent* event) override;

private:
  bool _active = false;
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

  IndicatorLed* _imuMessageLed;
  std::array<IndicatorLed*, MavlinkReceiver::GroupCount> _groupLeds;
  std::array<QLabel*, MavlinkReceiver::GroupCount> _groupValueLabels;
};
