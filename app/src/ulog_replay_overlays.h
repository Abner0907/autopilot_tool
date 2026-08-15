#pragma once

#include <QString>
#include <QWidget>

// Attitude panel: a 3D quadcopter model over an artificial horizon.
//
// The model is drawn straight with QPainter - the body-frame geometry is
// rotated by the logged roll/pitch/yaw into NED, then perspective
// projected from a camera fixed behind and above the origin. Because the
// camera is fixed in the world frame, heading changes show up as the
// model turning on the spot, the same way flight_review's Cesium view
// reads.
class ULogAttitudeWidget : public QWidget
{
  Q_OBJECT
public:
  explicit ULogAttitudeWidget(QWidget* parent = nullptr);

  void setAttitude(double rollDeg, double pitchDeg, double yawDeg, bool valid);
  // Extra readouts drawn in the corners; pass NaN to leave one blank.
  void setReadouts(double altMeters, double groundSpeed);

  QSize sizeHint() const override { return QSize(240, 200); }

protected:
  void paintEvent(QPaintEvent* event) override;

private:
  double _roll = 0.0;
  double _pitch = 0.0;
  double _yaw = 0.0;
  bool _valid = false;
  double _alt = 0.0;
  double _speed = 0.0;
};

// One RC stick: a square gate with a crosshair and the stick position.
//
// Values are -1..1 on both axes; a throttle stick is passed in the same
// range by the caller (2*throttle-1) and drawn with its rest position at
// the bottom rather than the centre.
class ULogStickWidget : public QWidget
{
  Q_OBJECT
public:
  ULogStickWidget(const QString& title, bool verticalSelfCentring, QWidget* parent = nullptr);

  void setValues(double horizontal, double vertical, bool valid);

  QSize sizeHint() const override { return QSize(110, 124); }

protected:
  void paintEvent(QPaintEvent* event) override;

private:
  QString _title;
  bool _verticalSelfCentring = true;
  double _h = 0.0;
  double _v = 0.0;
  bool _valid = false;
};
