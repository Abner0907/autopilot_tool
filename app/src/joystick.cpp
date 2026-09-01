#include "joystick.h"

#include <algorithm>
#include <cmath>

#ifdef AUTOPILOT_TOOLS_HAS_SDL
// On Windows SDL_main.h #defines main to SDL_main, which would rename Qt's
// own main() and leave the program with no entry point. SDL_MAIN_HANDLED
// says "this application has its own main", as QGC does with
// SDL_MAIN_HANDLED/SDL_MAIN_NOIMPL.
#define SDL_MAIN_HANDLED
#include <SDL.h>
#endif

namespace
{
// 25 Hz, which is the rate QGC sends MANUAL_CONTROL at - fast enough that
// a stick movement is not felt as a step, slow enough not to flood a
// telemetry link.
constexpr int kPollIntervalMs = 40;

// SDL reports axes as -32768..32767.
constexpr double kSdlAxisRange = 32767.0;

#ifdef AUTOPILOT_TOOLS_HAS_SDL
// One-time SDL setup, before the first SDL_Init.
void ensureSdlReady()
{
  static bool done = false;
  if (done)
  {
    return;
  }
  done = true;

  // Required whenever SDL_MAIN_HANDLED is defined: it tells SDL that the
  // startup SDL_main would normally have done has already happened.
  SDL_SetMainReady();
  // Without this, Windows only delivers stick movement while the window
  // has focus - so the sticks would freeze the moment attention moves to
  // another window, which is exactly when someone is flying. QGC sets the
  // same hint (SDLJoystick.cc).
  SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
}
#endif
}  // namespace

Joystick::Joystick(QObject* parent) : QObject(parent)
{
  // The usual gamepad layout: left stick is throttle (vertical, pushed up
  // = more) and yaw, right stick is roll and pitch. SDL's vertical axes
  // grow downwards, hence the reversals.
  _mapping[RollAxis] = { 3, false };
  _mapping[PitchAxis] = { 4, true };
  _mapping[YawAxis] = { 0, false };
  _mapping[ThrottleAxis] = { 1, true };

  connect(&_pollTimer, &QTimer::timeout, this, &Joystick::poll);
}

Joystick::~Joystick()
{
  Joystick::close();
}

bool Joystick::available()
{
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  return true;
#else
  return false;
#endif
}

QStringList Joystick::devices()
{
  QStringList names;
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  ensureSdlReady();
  // Re-initialising the subsystem is how SDL2 notices devices plugged in
  // since the last look; SDL_JoystickUpdate() alone does not rescan. A
  // device that is currently open keeps its handle, so only do this when
  // nothing is open.
  if (!_handle && SDL_WasInit(SDL_INIT_JOYSTICK))
  {
    SDL_QuitSubSystem(SDL_INIT_JOYSTICK);
  }
  if (SDL_InitSubSystem(SDL_INIT_JOYSTICK) != 0)
  {
    _errorString = QString("SDL could not start its joystick subsystem: %1").arg(SDL_GetError());
    return names;
  }
  _errorString.clear();
  const int count = SDL_NumJoysticks();
  for (int i = 0; i < count; ++i)
  {
    const char* name = SDL_JoystickNameForIndex(i);
    names.append(name ? QString::fromUtf8(name) : QString("Joystick %1").arg(i));
  }
#endif
  return names;
}

bool Joystick::open(int deviceIndex)
{
  close();
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  ensureSdlReady();
  if (SDL_InitSubSystem(SDL_INIT_JOYSTICK) != 0)
  {
    _errorString = QString("SDL could not start its joystick subsystem: %1").arg(SDL_GetError());
    return false;
  }
  SDL_Joystick* handle = SDL_JoystickOpen(deviceIndex);
  if (!handle)
  {
    _errorString = QString("SDL could not open that device: %1").arg(SDL_GetError());
    return false;
  }
  _errorString.clear();

  _handle = handle;
  _deviceIndex = deviceIndex;
  const char* name = SDL_JoystickName(handle);
  _deviceName = name ? QString::fromUtf8(name) : QString("Joystick %1").arg(deviceIndex);
  _axisCount = SDL_JoystickNumAxes(handle);
  _buttonCount = SDL_JoystickNumButtons(handle);
  _rawAxes = QVector<double>(_axisCount, 0.0);

  _pollTimer.start(kPollIntervalMs);
  return true;
#else
  Q_UNUSED(deviceIndex)
  _errorString = "This build has no joystick support: it was compiled without SDL.";
  return false;
#endif
}

void Joystick::close()
{
  _pollTimer.stop();
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  if (_handle)
  {
    SDL_JoystickClose(static_cast<SDL_Joystick*>(_handle));
  }
#endif
  _handle = nullptr;
  _deviceIndex = -1;
  _deviceName.clear();
  _axisCount = 0;
  _buttonCount = 0;
  _rawAxes.clear();
  _buttonBits = 0;
  // Sticks read centred with nothing open, and throttle reads zero - the
  // safe values to be sending if anything is still transmitting.
  _value[RollAxis] = _value[PitchAxis] = _value[YawAxis] = 0.0;
  _value[ThrottleAxis] = 0.0;
}

void Joystick::setMapping(Axis axis, int hardwareAxis, bool reversed)
{
  _mapping[axis] = { hardwareAxis, reversed };
}

void Joystick::setDeadband(double fraction)
{
  _deadband = std::max(0.0, std::min(0.5, fraction));
}

void Joystick::setExpo(double expo)
{
  _expo = std::max(0.0, std::min(1.0, expo));
}

double Joystick::conditioned(Axis axis) const
{
  const AxisMapping& map = _mapping[axis];
  if (map.hardwareAxis < 0 || map.hardwareAxis >= _rawAxes.size())
  {
    return 0.0;
  }

  double v = _rawAxes[map.hardwareAxis];
  if (map.reversed)
  {
    v = -v;
  }

  // Deadband, rescaled so the stick still reaches full travel outside it -
  // the same treatment QGC's _adjustRange() gives an axis.
  if (std::abs(v) <= _deadband)
  {
    v = 0.0;
  }
  else
  {
    v = (v - std::copysign(_deadband, v)) / (1.0 - _deadband);
  }

  // Cubic expo on the attitude axes only; throttle stays linear, where a
  // soft middle would just make it hard to hold a hover.
  if (_expo > 0.0 && axis != ThrottleAxis)
  {
    v = _expo * v * v * v + (1.0 - _expo) * v;
  }
  return std::max(-1.0, std::min(1.0, v));
}

void Joystick::poll()
{
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  if (!_handle)
  {
    return;
  }
  SDL_JoystickUpdate();

  auto* handle = static_cast<SDL_Joystick*>(_handle);
  if (!SDL_JoystickGetAttached(handle))
  {
    close();
    emit deviceLost();
    return;
  }

  for (int i = 0; i < _rawAxes.size(); ++i)
  {
    _rawAxes[i] = SDL_JoystickGetAxis(handle, i) / kSdlAxisRange;
  }

  _buttonBits = 0;
  for (int i = 0; i < std::min(_buttonCount, 16); ++i)
  {
    if (SDL_JoystickGetButton(handle, i))
    {
      _buttonBits |= static_cast<quint16>(1u << i);
    }
  }

  _value[RollAxis] = conditioned(RollAxis);
  _value[PitchAxis] = conditioned(PitchAxis);
  _value[YawAxis] = conditioned(YawAxis);
  // Throttle is a one-sided control: a stick that rests at the bottom
  // reads -1 there, so the full -1..1 travel maps onto 0..1.
  _value[ThrottleAxis] = (conditioned(ThrottleAxis) + 1.0) / 2.0;

  emit axesChanged();
#endif
}
