#pragma once

#include <QWidget>

#include "mavlink_receiver.h"

// Small artificial-horizon style icon showing the vehicle's current roll
// and pitch, from MAVLink's ATTITUDE message.
class AttitudeIndicator : public QWidget
{
  Q_OBJECT
public:
  explicit AttitudeIndicator(MavlinkReceiver* receiver, QWidget* parent = nullptr);

signals:
  // Emitted on every press. MainWindow counts these to unlock the hidden
  // Advanced window - nothing else in the UI reacts to them, so a stray
  // click on the horizon stays harmless.
  void clicked();

protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;

private slots:
  void onAttitudeUpdated();

private:
  MavlinkReceiver* _receiver;
  // Diameter of the horizon circle and height of the heading text strip
  // below it, both scaled for the screen (see screen_scaling.h).
  int _size;
  int _headingTextHeight;
};
