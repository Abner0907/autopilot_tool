#pragma once

#include <QObject>
#include <QStringList>
#include <QTimer>
#include <QVector>

// Gamepad/joystick input, following QGroundControl's src/Joystick: SDL is
// polled on a timer, each axis is normalised through its calibration
// (centre, endpoints, deadband, reversal), and the result drives
// MANUAL_CONTROL.
//
// SDL2 is optional. Without it this class still exists and behaves as a
// device that is never present, so nothing above it needs an #ifdef -
// available() is simply false and no device is ever found.
class Joystick : public QObject
{
  Q_OBJECT
public:
  // The four sticks, in the order MANUAL_CONTROL wants them named.
  enum Axis
  {
    RollAxis = 0,
    PitchAxis,
    YawAxis,
    ThrottleAxis,
    AxisCount
  };

  explicit Joystick(QObject* parent = nullptr);
  ~Joystick() override;

  // False when the build has no SDL, i.e. no joystick can ever be opened.
  static bool available();

  // Why the last devices()/open() call came back empty or false, straight
  // from SDL. Empty when nothing has gone wrong.
  QString errorString() const { return _errorString; }

  // Names of the attached devices, in SDL's index order. Rescans the bus.
  QStringList devices();

  // Opens a device by its index in devices(). Closes whatever was open.
  bool open(int deviceIndex);
  void close();
  bool isOpen() const { return _deviceIndex >= 0; }
  QString deviceName() const { return _deviceName; }
  int axisCount() const { return _axisCount; }
  int buttonCount() const { return _buttonCount; }

  // Which hardware axis drives which stick, and how it is conditioned.
  // Defaults follow the usual gamepad layout (left stick throttle/yaw,
  // right stick roll/pitch) and can be changed while running.
  struct AxisMapping
  {
    int hardwareAxis = -1;  // -1 = unmapped, reads as centred
    bool reversed = false;
  };
  void setMapping(Axis axis, int hardwareAxis, bool reversed);
  AxisMapping mapping(Axis axis) const { return _mapping[axis]; }

  // Fraction of full travel ignored around centre, 0..0.5. Raw sticks rest
  // a little off centre and would otherwise creep.
  void setDeadband(double fraction);
  double deadband() const { return _deadband; }
  // Softens the middle of the roll/pitch/yaw range, as QGC's exponential
  // does: 0 is linear, 1 is the most curved.
  void setExpo(double expo);
  double expo() const { return _expo; }

  // Latest normalised stick positions: roll/pitch/yaw -1..1, throttle
  // 0..1. Zero (throttle 0) while no device is open.
  double value(Axis axis) const { return _value[axis]; }
  // Raw hardware axes, -1..1, for the calibration/monitor display.
  QVector<double> rawAxes() const { return _rawAxes; }
  quint16 buttonBits() const { return _buttonBits; }

signals:
  // Emitted on every poll while a device is open, i.e. at the polling
  // rate, whether or not anything moved - the sender needs a steady
  // stream, not edges.
  void axesChanged();
  // A device disappeared (unplugged) while it was open.
  void deviceLost();

private slots:
  void poll();

private:
  double conditioned(Axis axis) const;

  QTimer _pollTimer;
  int _deviceIndex = -1;
  QString _deviceName;
  int _axisCount = 0;
  int _buttonCount = 0;

  AxisMapping _mapping[AxisCount];
  double _deadband = 0.05;
  double _expo = 0.0;

  QString _errorString;
  QVector<double> _rawAxes;
  double _value[AxisCount] = { 0.0, 0.0, 0.0, 0.0 };
  quint16 _buttonBits = 0;

  // SDL_Joystick*, kept as void* so this header does not drag SDL in.
  void* _handle = nullptr;
};
