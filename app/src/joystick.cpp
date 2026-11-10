#include "joystick.h"

#include "math_constants.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPushButton>
#include <QRadioButton>
#include <QSet>
#include <QSettings>
#include <QSignalBlocker>
#include <QSlider>
#include <QTabWidget>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>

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
// How often the device list is looked at for joysticks plugged in or
// pulled out, as QGC's JoystickManager does.
constexpr int kScanIntervalMs = 1000;
// How often buttons are read, whatever the axis rate, so a press is never
// missed between two slow axis updates.
constexpr int kButtonPollIntervalMs = 20;

constexpr const char* kActiveJoystickKey = "JoystickManager/activeJoystickName";

// The same store the rest of the app uses. The application sets no
// organization name, so a bare QSettings() would land in a file of its own.
QSettings appSettings()
{
  return QSettings("autopilot_tools", "autopilot_tools");
}

constexpr const char* kButtonActionNone = "No Action";
constexpr const char* kButtonActionArm = "Arm";
constexpr const char* kButtonActionDisarm = "Disarm";
constexpr const char* kButtonActionToggleArm = "Toggle Arm";
constexpr const char* kButtonActionEmergencyStop = "Emergency Stop";

// Settings keys for each axis function.
constexpr const char* kFunctionKeys[Joystick::AxisFunctionCount] = {
  "roll", "pitch", "yaw", "throttle", "pitchExtension", "rollExtension",
  "aux1", "aux2", "aux3", "aux4", "aux5", "aux6",
};

#ifdef AUTOPILOT_TOOLS_HAS_SDL
bool ensureSdl(QString* error)
{
  static bool setupDone = false;
  if (!setupDone)
  {
    setupDone = true;
    // Required whenever SDL_MAIN_HANDLED is defined: it tells SDL that the
    // startup SDL_main would normally have done has already happened.
    SDL_SetMainReady();
    // Without this, Windows only delivers stick movement while the window
    // has focus - so the sticks would freeze the moment attention moves to
    // another window, which is exactly when someone is flying. QGC sets the
    // same hint.
    SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
  }
  if (SDL_WasInit(SDL_INIT_GAMECONTROLLER))
  {
    return true;
  }
  // The game controller subsystem brings the joystick one up with it.
  if (SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER) != 0)
  {
    *error = QString("SDL could not start its joystick subsystem: %1").arg(SDL_GetError());
    return false;
  }
  // Nothing here reads SDL's event queue - state is read straight after
  // SDL_JoystickUpdate(), which also does the hot-plug detection - so the
  // events are turned off rather than left to pile up unread.
  SDL_JoystickEventState(SDL_IGNORE);
  SDL_GameControllerEventState(SDL_IGNORE);
  error->clear();
  return true;
}
#endif
}  // namespace

// ===========================================================================
// Joystick
// ===========================================================================

Joystick::Joystick(QObject* parent) : QObject(parent)
{
  _functionAxis.fill(-1);
  _activeName = appSettings().value(kActiveJoystickKey).toString();

  _pollTimer.setTimerType(Qt::PreciseTimer);
  _axisTimer.setTimerType(Qt::PreciseTimer);
  connect(&_pollTimer, &QTimer::timeout, this, &Joystick::poll);
  connect(&_axisTimer, &QTimer::timeout, this, &Joystick::axisTick);
  connect(&_scanTimer, &QTimer::timeout, this, &Joystick::scanDevices);
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  _scanTimer.start(kScanIntervalMs);
  scanDevices();
#else
  _errorString = "This build has no joystick support: it was compiled without SDL.";
#endif
}

Joystick::~Joystick()
{
  // Whatever listens is being torn down along with this.
  blockSignals(true);
  close();
}

bool Joystick::available()
{
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  return true;
#else
  return false;
#endif
}

QString Joystick::axisFunctionName(AxisFunction function)
{
  switch (function)
  {
    case RollFunction:
      return tr("Roll");
    case PitchFunction:
      return tr("Pitch");
    case YawFunction:
      return tr("Yaw");
    case ThrottleFunction:
      return tr("Throttle");
    case PitchExtensionFunction:
      return tr("Pitch");
    case RollExtensionFunction:
      return tr("Roll");
    case AdditionalAxis1Function:
    case AdditionalAxis2Function:
    case AdditionalAxis3Function:
    case AdditionalAxis4Function:
    case AdditionalAxis5Function:
    case AdditionalAxis6Function:
      return tr("Aux %1").arg(function - AdditionalAxis1Function + 1);
    case AxisFunctionCount:
      break;
  }
  return QString();
}

QString Joystick::buttonActionNone()
{
  return kButtonActionNone;
}

void Joystick::scanDevices()
{
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  if (!ensureSdl(&_errorString))
  {
    return;
  }
  SDL_JoystickUpdate();

  QStringList names;
  QVector<int> indices;
  const int count = SDL_NumJoysticks();
  for (int i = 0; i < count; ++i)
  {
    const char* sdlName = SDL_IsGameController(i) ? SDL_GameControllerNameForIndex(i) : SDL_JoystickNameForIndex(i);
    const QString name = sdlName ? QString::fromUtf8(sdlName) : QString("Joystick %1").arg(i);
    // Two of the same model would share a name, and with it the stored
    // calibration; the second one is numbered.
    QString unique = name;
    for (int n = 2; names.contains(unique); ++n)
    {
      unique = QString("%1 (%2)").arg(name).arg(n);
    }
    names.append(unique);
    indices.append(i);
  }

  const bool changed = names != _availableNames;
  _availableNames = names;
  _availableDeviceIndex = indices;
  if (changed)
  {
    emit availableJoysticksChanged();
  }

  // As JoystickManager does: with nothing open, the one used last time if
  // it is here, otherwise the first one.
  if (!_handle && !names.isEmpty())
  {
    const int remembered = names.indexOf(_activeName);
    open(remembered >= 0 ? remembered : 0);
  }
#endif
}

void Joystick::setActiveJoystick(const QString& name)
{
  _activeName = name;
  appSettings().setValue(kActiveJoystickKey, name);
  if (name == _name && _handle)
  {
    return;
  }
  const int index = _availableNames.indexOf(name);
  if (index >= 0)
  {
    open(index);
  }
}

bool Joystick::open(int listIndex)
{
  close();
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  if (listIndex < 0 || listIndex >= _availableDeviceIndex.size())
  {
    return false;
  }
  const int deviceIndex = _availableDeviceIndex[listIndex];

  if (SDL_IsGameController(deviceIndex))
  {
    SDL_GameController* gamepad = SDL_GameControllerOpen(deviceIndex);
    if (!gamepad)
    {
      _errorString = QString("SDL could not open that device: %1").arg(SDL_GetError());
      return false;
    }
    _gamepad = gamepad;
    _handle = SDL_GameControllerGetJoystick(gamepad);
    // SDL's standard layout: left stick, right stick, then the triggers,
    // which rest at 0 rather than at one end.
    _axisCount = SDL_CONTROLLER_AXIS_MAX;
    _rawButtonCount = SDL_CONTROLLER_BUTTON_MAX;
    // The D-pad is among the standard buttons already.
    _hatCount = 0;
  }
  else
  {
    SDL_Joystick* joystick = SDL_JoystickOpen(deviceIndex);
    if (!joystick)
    {
      _errorString = QString("SDL could not open that device: %1").arg(SDL_GetError());
      return false;
    }
    _handle = joystick;
    _axisCount = std::max(0, SDL_JoystickNumAxes(joystick));
    _rawButtonCount = std::max(0, SDL_JoystickNumButtons(joystick));
    _hatCount = std::max(0, SDL_JoystickNumHats(joystick));
  }
  _errorString.clear();

  _name = _availableNames[listIndex];
  _totalButtonCount = _rawButtonCount + 4 * _hatCount;
  _rawAxes = QVector<int>(_axisCount, 0);
  _buttonEvents = QVector<ButtonEvent>(_totalButtonCount, ButtonEventNone);
  _throttleAccumulator = 0.0f;
  loadSettings();

  _axisElapsed.start();
  restartPolling();
  emit activeJoystickChanged();
  emit settingsChanged();
  emit buttonActionsChanged();
  return true;
#else
  Q_UNUSED(listIndex)
  return false;
#endif
}

void Joystick::close()
{
  _pollTimer.stop();
  _axisTimer.stop();
  const bool wasOpen = _handle != nullptr;
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  if (_gamepad)
  {
    SDL_GameControllerClose(static_cast<SDL_GameController*>(_gamepad));
  }
  else if (_handle)
  {
    SDL_JoystickClose(static_cast<SDL_Joystick*>(_handle));
  }
#endif
  _gamepad = nullptr;
  _handle = nullptr;
  _name.clear();
  _axisCount = 0;
  _rawButtonCount = 0;
  _hatCount = 0;
  _totalButtonCount = 0;
  _rawAxes.clear();
  _buttonEvents.clear();
  _calibration.clear();
  _functionAxis.fill(-1);
  _buttonActions.clear();
  _settings = Settings();
  _configuring = false;
  setEnabled(false);
  if (wasOpen)
  {
    emit activeJoystickChanged();
    emit settingsChanged();
    emit buttonActionsChanged();
  }
}

void Joystick::restartPolling()
{
  if (!_handle)
  {
    return;
  }
  _pollTimer.start(kButtonPollIntervalMs);
  _axisTimer.start(std::max(1, static_cast<int>(std::lround(1000.0 / _settings.axisFrequencyHz))));
}

// --- settings --------------------------------------------------------------

QString Joystick::settingsGroup() const
{
  // A name with a slash in it would otherwise become nested groups.
  QString name = _name;
  name.replace('/', '_').replace('\\', '_');
  return QString("Joystick/%1").arg(name);
}

void Joystick::loadSettings()
{
  QSettings store = appSettings();
  store.beginGroup(settingsGroup());

  const Settings defaults;
  Settings s;
  s.calibrated = store.value("calibrated", defaults.calibrated).toBool();
  s.transmitterMode = std::clamp(store.value("transmitterMode", defaults.transmitterMode).toInt(), 1, 4);
  s.throttleModeCenterZero = store.value("throttleModeCenterZero", defaults.throttleModeCenterZero).toBool();
  s.throttleSmoothing = store.value("throttleSmoothing", defaults.throttleSmoothing).toBool();
  s.negativeThrust = store.value("negativeThrust", defaults.negativeThrust).toBool();
  s.exponentialPct = std::clamp(store.value("exponentialPct", defaults.exponentialPct).toDouble(), 0.0, 50.0);
  s.circleCorrection = store.value("circleCorrection", defaults.circleCorrection).toBool();
  s.axisFrequencyHz = std::clamp(store.value("axisFrequencyHz", defaults.axisFrequencyHz).toDouble(), 0.25, 200.0);
  s.useDeadband = store.value("useDeadband", defaults.useDeadband).toBool();
  s.enablePitchExtension = store.value("enableManualControlPitchExtension", false).toBool();
  s.enableRollExtension = store.value("enableManualControlRollExtension", false).toBool();
  s.additionalAxesRcOverride = store.value("additionalAxesFunction", 0).toInt() == 1;
  for (int i = 0; i < AdditionalAxisCount; ++i)
  {
    s.enableAdditionalAxis[i] = store.value(QString("enableAdditionalAxis%1").arg(i + 1), false).toBool();
  }

  _calibration = QVector<AxisCalibration>(_axisCount);
  _functionAxis.fill(-1);
  if (s.calibrated)
  {
    store.beginGroup("Axes");
    for (int axis = 0; axis < _axisCount; ++axis)
    {
      store.beginGroup(QString::number(axis));
      AxisCalibration& cal = _calibration[axis];
      cal.min = store.value("min", AxisMin).toInt();
      cal.max = store.value("max", AxisMax).toInt();
      cal.center = store.value("center", 0).toInt();
      cal.deadband = store.value("deadband", 0).toInt();
      cal.reversed = store.value("reversed", false).toBool();
      store.endGroup();
    }
    store.endGroup();

    store.beginGroup("Functions");
    for (int f = 0; f < AxisFunctionCount; ++f)
    {
      const int axis = store.value(kFunctionKeys[f], -1).toInt();
      _functionAxis[f] = (axis >= 0 && axis < _axisCount) ? axis : -1;
    }
    store.endGroup();
  }
  _settings = s;

  // A calibration that does not cover every function in use - a device
  // with fewer axes than the stored one, or an edited file - is no
  // calibration at all: QGC's _foundInvalidAxisSettingsCleanup().
  if (_settings.calibrated)
  {
    for (int f = 0; f < AxisFunctionCount; ++f)
    {
      if (functionEnabled(static_cast<AxisFunction>(f)) && _functionAxis[f] < 0)
      {
        _settings.calibrated = false;
        _functionAxis.fill(-1);
        _calibration = QVector<AxisCalibration>(_axisCount);
        break;
      }
    }
  }

  _buttonActions = QStringList();
  for (int i = 0; i < _totalButtonCount; ++i)
  {
    _buttonActions.append(QString());
  }
  store.beginGroup("Buttons");
  for (int i = 0; i < _totalButtonCount; ++i)
  {
    const QString action = store.value(QString::number(i)).toString();
    if (action != kButtonActionNone)
    {
      _buttonActions[i] = action;
    }
  }
  store.endGroup();
}

void Joystick::saveSettings() const
{
  if (_name.isEmpty())
  {
    return;
  }
  QSettings store = appSettings();
  store.beginGroup(settingsGroup());
  store.setValue("calibrated", _settings.calibrated);
  store.setValue("transmitterMode", _settings.transmitterMode);
  store.setValue("throttleModeCenterZero", _settings.throttleModeCenterZero);
  store.setValue("throttleSmoothing", _settings.throttleSmoothing);
  store.setValue("negativeThrust", _settings.negativeThrust);
  store.setValue("exponentialPct", _settings.exponentialPct);
  store.setValue("circleCorrection", _settings.circleCorrection);
  store.setValue("axisFrequencyHz", _settings.axisFrequencyHz);
  store.setValue("useDeadband", _settings.useDeadband);
  store.setValue("enableManualControlPitchExtension", _settings.enablePitchExtension);
  store.setValue("enableManualControlRollExtension", _settings.enableRollExtension);
  store.setValue("additionalAxesFunction", _settings.additionalAxesRcOverride ? 1 : 0);
  for (int i = 0; i < AdditionalAxisCount; ++i)
  {
    store.setValue(QString("enableAdditionalAxis%1").arg(i + 1), _settings.enableAdditionalAxis[i]);
  }

  store.remove("Axes");
  store.remove("Functions");
  if (_settings.calibrated)
  {
    store.beginGroup("Axes");
    for (int axis = 0; axis < _calibration.size(); ++axis)
    {
      store.beginGroup(QString::number(axis));
      const AxisCalibration& cal = _calibration[axis];
      store.setValue("min", cal.min);
      store.setValue("max", cal.max);
      store.setValue("center", cal.center);
      store.setValue("deadband", cal.deadband);
      store.setValue("reversed", cal.reversed);
      store.endGroup();
    }
    store.endGroup();

    store.beginGroup("Functions");
    for (int f = 0; f < AxisFunctionCount; ++f)
    {
      if (_functionAxis[f] >= 0)
      {
        store.setValue(kFunctionKeys[f], _functionAxis[f]);
      }
    }
    store.endGroup();
  }

  store.remove("Buttons");
  store.beginGroup("Buttons");
  for (int i = 0; i < _buttonActions.size(); ++i)
  {
    if (!_buttonActions[i].isEmpty())
    {
      store.setValue(QString::number(i), _buttonActions[i]);
    }
  }
  store.endGroup();
}

void Joystick::setSettings(const Settings& settings)
{
  Settings s = settings;
  s.transmitterMode = std::clamp(s.transmitterMode, 1, 4);
  s.exponentialPct = std::clamp(s.exponentialPct, 0.0, 50.0);
  s.axisFrequencyHz = std::clamp(s.axisFrequencyHz, 0.25, 200.0);

  // Which axes exist is decided by calibration; the caller cannot mark a
  // device calibrated, only lose the calibration by changing which axes
  // are in use.
  bool axesChanged = s.enablePitchExtension != _settings.enablePitchExtension ||
                     s.enableRollExtension != _settings.enableRollExtension;
  for (int i = 0; i < AdditionalAxisCount; ++i)
  {
    axesChanged = axesChanged || s.enableAdditionalAxis[i] != _settings.enableAdditionalAxis[i];
  }
  s.calibrated = _settings.calibrated && !axesChanged;

  _settings = s;
  if (!_settings.calibrated)
  {
    setEnabled(false);
  }
  restartPolling();
  saveSettings();
  emit settingsChanged();
}

Joystick::AxisCalibration Joystick::axisCalibration(int axis) const
{
  return (axis >= 0 && axis < _calibration.size()) ? _calibration[axis] : AxisCalibration();
}

bool Joystick::functionEnabled(AxisFunction function) const
{
  switch (function)
  {
    case RollFunction:
    case PitchFunction:
    case YawFunction:
    case ThrottleFunction:
      return true;
    case PitchExtensionFunction:
      return _settings.enablePitchExtension;
    case RollExtensionFunction:
      return _settings.enableRollExtension;
    case AdditionalAxis1Function:
    case AdditionalAxis2Function:
    case AdditionalAxis3Function:
    case AdditionalAxis4Function:
    case AdditionalAxis5Function:
    case AdditionalAxis6Function:
      return _settings.enableAdditionalAxis[function - AdditionalAxis1Function];
    case AxisFunctionCount:
      break;
  }
  return false;
}

void Joystick::applyCalibration(const QVector<AxisCalibration>& calibration,
                                const std::array<int, AxisFunctionCount>& functionAxis, int transmitterMode)
{
  _calibration = calibration;
  _calibration.resize(_axisCount);
  _functionAxis = functionAxis;
  _settings.calibrated = true;
  _settings.transmitterMode = std::clamp(transmitterMode, 1, 4);
  saveSettings();
  emit settingsChanged();
}

// --- buttons ---------------------------------------------------------------

QStringList Joystick::assignableActions() const
{
  QStringList actions = { kButtonActionNone, kButtonActionArm, kButtonActionDisarm, kButtonActionToggleArm };
  actions += _flightModes;
  actions.append(kButtonActionEmergencyStop);
  // An assignment stays visible even when it is not on offer right now,
  // e.g. a flight mode of a vehicle that is not connected.
  for (const QString& assigned : _buttonActions)
  {
    if (!assigned.isEmpty() && !actions.contains(assigned))
    {
      actions.append(assigned);
    }
  }
  return actions;
}

void Joystick::setFlightModes(const QStringList& modes)
{
  if (modes != _flightModes)
  {
    _flightModes = modes;
    emit buttonActionsChanged();
  }
}

QString Joystick::buttonAction(int button) const
{
  if (button < 0 || button >= _buttonActions.size() || _buttonActions[button].isEmpty())
  {
    return kButtonActionNone;
  }
  return _buttonActions[button];
}

void Joystick::setButtonAction(int button, const QString& action)
{
  if (button < 0 || button >= _buttonActions.size())
  {
    return;
  }
  const QString stored = (action == kButtonActionNone) ? QString() : action;
  if (_buttonActions[button] == stored)
  {
    return;
  }
  _buttonActions[button] = stored;
  saveSettings();
  emit buttonActionsChanged();
}

bool Joystick::buttonPressed(int button) const
{
  if (button < 0 || button >= _buttonEvents.size())
  {
    return false;
  }
  return _buttonEvents[button] == ButtonEventDownTransition || _buttonEvents[button] == ButtonEventRepeat;
}

// --- streaming -------------------------------------------------------------

bool Joystick::canEnable() const
{
  return _handle && _settings.calibrated && _vehicleAvailable;
}

void Joystick::setEnabled(bool enabled)
{
  enabled = enabled && canEnable();
  if (enabled != _enabled)
  {
    _enabled = enabled;
    // Smoothed throttle starts from zero each time, not from wherever it
    // was left the last time streaming stopped.
    _throttleAccumulator = 0.0f;
  }
  // Also when nothing changed, so a checkbox that asked and was refused
  // goes back to what is true.
  emit enabledChanged(_enabled);
}

void Joystick::setVehicleAvailable(bool available)
{
  if (available == _vehicleAvailable)
  {
    return;
  }
  _vehicleAvailable = available;
  setEnabled(_enabled);
}

void Joystick::setVehicleSupportsNegativeThrust(bool supported)
{
  if (supported != _vehicleSupportsNegativeThrust)
  {
    _vehicleSupportsNegativeThrust = supported;
    emit settingsChanged();
  }
}

void Joystick::setConfiguring(bool configuring)
{
  _configuring = configuring;
}

// --- polling ---------------------------------------------------------------

int Joystick::readAxis(int axis) const
{
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  if (_gamepad)
  {
    return SDL_GameControllerGetAxis(static_cast<SDL_GameController*>(_gamepad),
                                     static_cast<SDL_GameControllerAxis>(axis));
  }
  return SDL_JoystickGetAxis(static_cast<SDL_Joystick*>(_handle), axis);
#else
  Q_UNUSED(axis)
  return 0;
#endif
}

bool Joystick::readButton(int button) const
{
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  if (button < _rawButtonCount)
  {
    if (_gamepad)
    {
      return SDL_GameControllerGetButton(static_cast<SDL_GameController*>(_gamepad),
                                         static_cast<SDL_GameControllerButton>(button)) != 0;
    }
    return SDL_JoystickGetButton(static_cast<SDL_Joystick*>(_handle), button) != 0;
  }
  // Each hat is four buttons after the real ones, in QGC's order.
  static constexpr Uint8 kHatDirections[4] = { SDL_HAT_UP, SDL_HAT_DOWN, SDL_HAT_LEFT, SDL_HAT_RIGHT };
  const int hatButton = button - _rawButtonCount;
  const Uint8 hat = SDL_JoystickGetHat(static_cast<SDL_Joystick*>(_handle), hatButton / 4);
  return (hat & kHatDirections[hatButton % 4]) != 0;
#else
  Q_UNUSED(button)
  return false;
#endif
}

void Joystick::poll()
{
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  if (!_handle)
  {
    return;
  }
  SDL_JoystickUpdate();
  if (!SDL_JoystickGetAttached(static_cast<SDL_Joystick*>(_handle)))
  {
    // Unplugged: let go of it, and pick up whatever is still there.
    close();
    scanDevices();
    return;
  }

  handleButtons();
#endif
}

void Joystick::axisTick()
{
#ifdef AUTOPILOT_TOOLS_HAS_SDL
  // An unplugged device is left to poll() to notice; until then it reads
  // nothing rather than a centred stick.
  if (!_handle || _axisCount == 0 || !SDL_JoystickGetAttached(static_cast<SDL_Joystick*>(_handle)))
  {
    return;
  }
  SDL_JoystickUpdate();
  handleAxes();
#endif
}

void Joystick::updateButtonEventStates()
{
  // QGC's _updateButtonEventState(): a press is one DownTransition then
  // Repeat for as long as it is held, a release one UpTransition then None.
  for (int i = 0; i < _totalButtonCount; ++i)
  {
    ButtonEvent& state = _buttonEvents[i];
    if (readButton(i))
    {
      if (state == ButtonEventNone || state == ButtonEventUpTransition)
      {
        state = ButtonEventDownTransition;
      }
      else if (state == ButtonEventDownTransition)
      {
        state = ButtonEventRepeat;
      }
    }
    else
    {
      if (state == ButtonEventDownTransition || state == ButtonEventRepeat)
      {
        state = ButtonEventUpTransition;
      }
      else if (state == ButtonEventUpTransition)
      {
        state = ButtonEventNone;
      }
    }
  }
}

void Joystick::handleButtons()
{
  updateButtonEventStates();

  for (int i = 0; i < _totalButtonCount; ++i)
  {
    if (_buttonEvents[i] == ButtonEventDownTransition)
    {
      emit rawButtonChanged(i, true);
    }
    else if (_buttonEvents[i] == ButtonEventUpTransition)
    {
      emit rawButtonChanged(i, false);
    }
  }

  if (!active())
  {
    return;
  }

  // An action fires on the press that completes its button set: every
  // button given the same action has to be down, the last one just now.
  QSet<QString> executed;
  for (int i = 0; i < _totalButtonCount; ++i)
  {
    const QString& action = _buttonActions[i];
    if (action.isEmpty() || _buttonEvents[i] != ButtonEventDownTransition)
    {
      continue;
    }
    bool allPressed = true;
    for (int other = 0; other < _totalButtonCount && allPressed; ++other)
    {
      if (other != i && _buttonActions[other] == action)
      {
        allPressed = _buttonEvents[other] == ButtonEventDownTransition || _buttonEvents[other] == ButtonEventRepeat;
      }
    }
    // Several buttons of one set can go down in the same poll; the action
    // still fires once.
    if (allPressed && !executed.contains(action))
    {
      executed.insert(action);
      executeButtonAction(action);
    }
  }
}

void Joystick::executeButtonAction(const QString& action)
{
  if (action == kButtonActionArm)
  {
    emit armRequested(true);
  }
  else if (action == kButtonActionDisarm)
  {
    emit armRequested(false);
  }
  else if (action == kButtonActionToggleArm)
  {
    emit toggleArmRequested();
  }
  else if (action == kButtonActionEmergencyStop)
  {
    emit emergencyStopRequested();
  }
  else if (_flightModes.contains(action))
  {
    emit flightModeRequested(action);
  }
  // Anything else is a mode this vehicle does not have: nothing to do.
}

float Joystick::adjustRange(int value, const AxisCalibration& calibration, bool withDeadband)
{
  // QGC's _adjustRange(), line for line. A one-sided axis (centre at one
  // end, e.g. a trigger) runs 0..1 from its rest position; a two-sided one
  // runs -1..1, each side scaled to its own endpoint.
  float valueNormalized;
  float axisLength;
  float axisBasis;

  if (calibration.center == calibration.min)
  {
    axisBasis = 1.0f;
    valueNormalized = static_cast<float>(std::max(0, value - calibration.center));
    axisLength = calibration.max - calibration.center;
  }
  else if (calibration.center == calibration.max)
  {
    axisBasis = -1.0f;
    valueNormalized = static_cast<float>(std::max(0, calibration.center - value));
    axisLength = calibration.center - calibration.min;
  }
  else if (value > calibration.center)
  {
    axisBasis = 1.0f;
    valueNormalized = value - calibration.center;
    axisLength = calibration.max - calibration.center;
  }
  else
  {
    axisBasis = -1.0f;
    valueNormalized = calibration.center - value;
    axisLength = calibration.center - calibration.min;
  }

  if (axisLength <= 0.0f)
  {
    return 0.0f;
  }

  float axisPercent;
  if (withDeadband)
  {
    if (valueNormalized > calibration.deadband)
    {
      axisPercent = (valueNormalized - calibration.deadband) / (axisLength - calibration.deadband);
    }
    else if (valueNormalized < -calibration.deadband)
    {
      axisPercent = (valueNormalized + calibration.deadband) / (axisLength - calibration.deadband);
    }
    else
    {
      axisPercent = 0.0f;
    }
  }
  else
  {
    axisPercent = valueNormalized / axisLength;
  }

  float correctedValue = axisBasis * axisPercent;
  if (calibration.reversed)
  {
    correctedValue *= -1.0f;
  }
  return std::max(-1.0f, std::min(correctedValue, 1.0f));
}

quint16 Joystick::adjustRangeToRcOverridePwm(int value, const AxisCalibration& calibration, bool withDeadband)
{
  const float normalized = adjustRange(value, calibration, withDeadband);
  const bool oneSided = calibration.center == calibration.min || calibration.center == calibration.max;
  const float pwm = oneSided ? 1000.0f + std::clamp(normalized, 0.0f, 1.0f) * 1000.0f
                             : 1500.0f + std::clamp(normalized, -1.0f, 1.0f) * 500.0f;
  return static_cast<quint16>(std::lround(std::clamp(pwm, 1000.0f, 2000.0f)));
}

void Joystick::handleAxes()
{
  const qint64 elapsedMs = _axisElapsed.restart();

  for (int axis = 0; axis < _axisCount; ++axis)
  {
    _rawAxes[axis] = readAxis(axis);
  }
  emit rawAxesChanged(_rawAxes);

  if (!_settings.calibrated || _configuring)
  {
    return;
  }

  for (int f = RollFunction; f <= ThrottleFunction; ++f)
  {
    if (_functionAxis[f] < 0)
    {
      return;
    }
  }

  const Settings& s = _settings;
  const auto adjusted = [this](AxisFunction function, bool withDeadband) {
    const int axis = _functionAxis[function];
    return adjustRange(_rawAxes[axis], _calibration[axis], withDeadband);
  };

  float roll = adjusted(RollFunction, s.useDeadband);
  float pitch = adjusted(PitchFunction, s.useDeadband);
  float yaw = adjusted(YawFunction, s.useDeadband);
  // A throttle that rests at the bottom has no centre to hold a deadband
  // around.
  float throttle = adjusted(ThrottleFunction, s.throttleModeCenterZero ? s.useDeadband : false);

  Output out;
  out.rcOverride = s.additionalAxesRcOverride;
  for (int f = PitchExtensionFunction; f < AxisFunctionCount; ++f)
  {
    const auto function = static_cast<AxisFunction>(f);
    if (!functionEnabled(function))
    {
      continue;
    }
    if (_functionAxis[f] < 0)
    {
      return;
    }
    const int aux = f - AdditionalAxis1Function;
    if (aux >= 0 && s.additionalAxesRcOverride)
    {
      const int axis = _functionAxis[f];
      out.rcOverridePwm[aux] = adjustRangeToRcOverridePwm(_rawAxes[axis], _calibration[axis], s.useDeadband);
      out.rcOverrideEnabled[aux] = true;
    }
    else
    {
      out.extensions[f - PitchExtensionFunction] = adjusted(function, s.useDeadband);
    }
  }

  // Spring-loaded throttle: the stick sets a rate rather than a position,
  // full deflection taking the throttle end to end in one second. Only in
  // centre-zero mode, the one place QGC offers it; anywhere else it would
  // leave the throttle at half when the stick is let go.
  if (s.throttleSmoothing && s.throttleModeCenterZero)
  {
    _throttleAccumulator += throttle * (static_cast<float>(elapsedMs) / 1000.0f);
    _throttleAccumulator = std::clamp(_throttleAccumulator, -1.0f, 1.0f);
    throttle = _throttleAccumulator;
  }

  if (s.circleCorrection)
  {
    // Maps a stick whose travel is a circle onto the full square.
    const auto correct = [](float v) {
      constexpr float kQuarterPi = static_cast<float>(PI / 4.0);
      const float limited = std::clamp(v, -kQuarterPi, kQuarterPi);
      return std::clamp(std::tan(std::asin(limited)), -1.0f, 1.0f);
    };
    roll = correct(roll);
    pitch = correct(pitch);
    yaw = correct(yaw);
    throttle = correct(throttle);
  }

  if (s.exponentialPct > 0.0)
  {
    const float exponential = -static_cast<float>(s.exponentialPct / 100.0);
    const auto expo = [exponential](float v) { return -exponential * v * v * v + (1.0f + exponential) * v; };
    roll = expo(roll);
    pitch = expo(pitch);
    yaw = expo(yaw);
  }

  // Throttle onto 0..1: either the centre is zero and down is nothing (or
  // reverse, where the vehicle takes it), or the whole travel is 0..1.
  if (s.throttleModeCenterZero)
  {
    if (!_vehicleSupportsNegativeThrust || !s.negativeThrust)
    {
      throttle = std::max(0.0f, throttle);
    }
  }
  else
  {
    throttle = (throttle + 1.0f) / 2.0f;
  }

  out.roll = roll;
  out.pitch = pitch;
  out.yaw = yaw;
  out.throttle = throttle;
  quint32 pressed = 0;
  for (int i = 0; i < std::min(_totalButtonCount, 32); ++i)
  {
    if (buttonPressed(i))
    {
      pressed |= 1u << i;
    }
  }
  out.buttons = static_cast<quint16>(pressed & 0xFFFF);
  out.buttons2 = static_cast<quint16>(pressed >> 16);

  emit axisValues(roll, pitch, yaw, throttle);
  if (active())
  {
    emit output(out);
  }
}

// ===========================================================================
// JoystickCalibration
// ===========================================================================

namespace
{
constexpr const char* msgBeginThrottleCenter =
  "* Center all sticks as shown in diagram.\n"
  "* Make sure any additional axes are at a neutral position.\n"
  "* Please ensure all motor power is disconnected from the vehicle.\n"
  "* Click Next to continue";
constexpr const char* msgThrottleUp = "Move the Throttle stick all the way up and hold it there...";
constexpr const char* msgThrottleDown = "Move the Throttle stick all the way down and leave it there...";
constexpr const char* msgYawLeft = "Move the Yaw stick all the way to the left and hold it there...";
constexpr const char* msgYawRight = "Move the Yaw stick all the way to the right and hold it there...";
constexpr const char* msgRollLeft = "Move the Roll stick all the way to the left and hold it there...";
constexpr const char* msgRollRight = "Move the Roll stick all the way to the right and hold it there...";
constexpr const char* msgPitchDown = "Move the Pitch stick all the way down and hold it there...";
constexpr const char* msgPitchUp = "Move the Pitch stick all the way up and hold it there...";
constexpr const char* msgExtensionHigh = "Move the %1 Extension stick to its high value position and hold it there...";
constexpr const char* msgExtensionLow =
  "* Move the %1 Extension stick to its low value position and hold it there...\n"
  "* Select 'One-Sided' for controls like gamepad triggers.";
constexpr const char* msgComplete = "All settings have been captured. Click Next to save the calibration.";

constexpr int kNoFunction = Joystick::AxisFunctionCount;

// Which stick of the diagram a function is on for a transmitter mode:
// 0 left, 1 right. Mode 2, the common one, has throttle and yaw on the
// left.
int stickSide(int function, int mode)
{
  switch (function)
  {
    case Joystick::ThrottleFunction:
      return (mode == 1 || mode == 3) ? 1 : 0;
    case Joystick::YawFunction:
      return (mode == 1 || mode == 2) ? 0 : 1;
    case Joystick::RollFunction:
      return (mode == 1 || mode == 2) ? 1 : 0;
    case Joystick::PitchFunction:
      return (mode == 1 || mode == 3) ? 0 : 1;
    default:
      return 0;
  }
}
}  // namespace

JoystickCalibration::JoystickCalibration(Joystick* joystick, QObject* parent)
  : QObject(parent)
  , _joystick(joystick)
  , _stateMachine{
      // function,                          step,                  input,                buttonFn
      { kNoFunction, StepStickNeutral, InputCenterWaitBegin, ButtonSaveAllTrims },
      { Joystick::ThrottleFunction, StepThrottleUp, InputStickDetect, ButtonNone },
      { Joystick::ThrottleFunction, StepThrottleDown, InputStickMin, ButtonNone },
      { Joystick::YawFunction, StepYawRight, InputStickDetect, ButtonNone },
      { Joystick::YawFunction, StepYawLeft, InputStickMin, ButtonNone },
      { Joystick::RollFunction, StepRollRight, InputStickDetect, ButtonNone },
      { Joystick::RollFunction, StepRollLeft, InputStickMin, ButtonNone },
      { Joystick::PitchFunction, StepPitchUp, InputStickDetect, ButtonNone },
      { Joystick::PitchFunction, StepPitchDown, InputStickMin, ButtonNone },
      { Joystick::PitchExtensionFunction, StepExtensionHighVert, InputStickDetect, ButtonNone },
      { Joystick::PitchExtensionFunction, StepExtensionLowVert, InputStickMin, ButtonNone },
      { Joystick::RollExtensionFunction, StepExtensionHighHorz, InputStickDetect, ButtonNone },
      { Joystick::RollExtensionFunction, StepExtensionLowHorz, InputStickMin, ButtonNone },
      { Joystick::AdditionalAxis1Function, StepExtensionHighHorz, InputStickDetect, ButtonNone },
      { Joystick::AdditionalAxis1Function, StepExtensionLowHorz, InputStickMin, ButtonNone },
      { Joystick::AdditionalAxis2Function, StepExtensionHighHorz, InputStickDetect, ButtonNone },
      { Joystick::AdditionalAxis2Function, StepExtensionLowHorz, InputStickMin, ButtonNone },
      { Joystick::AdditionalAxis3Function, StepExtensionHighHorz, InputStickDetect, ButtonNone },
      { Joystick::AdditionalAxis3Function, StepExtensionLowHorz, InputStickMin, ButtonNone },
      { Joystick::AdditionalAxis4Function, StepExtensionHighHorz, InputStickDetect, ButtonNone },
      { Joystick::AdditionalAxis4Function, StepExtensionLowHorz, InputStickMin, ButtonNone },
      { Joystick::AdditionalAxis5Function, StepExtensionHighHorz, InputStickDetect, ButtonNone },
      { Joystick::AdditionalAxis5Function, StepExtensionLowHorz, InputStickMin, ButtonNone },
      { Joystick::AdditionalAxis6Function, StepExtensionHighHorz, InputStickDetect, ButtonNone },
      { Joystick::AdditionalAxis6Function, StepExtensionLowHorz, InputStickMin, ButtonNone },
      { kNoFunction, StepComplete, InputNone, ButtonSaveCalibration },
    }
{
  // An endpoint has to be at least this far out to count as one: anything
  // short of it means the stick was not moved all the way.
  const int valueRange = _calDefaultMaxValue - _calDefaultMinValue;
  _calValidMinValue = _calDefaultMinValue + static_cast<int>(valueRange * 0.3f);
  _calValidMaxValue = _calDefaultMaxValue - static_cast<int>(valueRange * 0.3f);

  _functionChannel.fill(-1);
  connect(_joystick, &Joystick::rawAxesChanged, this, &JoystickCalibration::processChannelValues);
  connect(_joystick, &Joystick::activeJoystickChanged, this, &JoystickCalibration::start);
  readStoredCalibrationValues();
}

JoystickCalibration::~JoystickCalibration()
{
  if (_calibrating)
  {
    _joystick->setConfiguring(false);
  }
}

void JoystickCalibration::start()
{
  stopCalibration();
}

void JoystickCalibration::setTransmitterMode(int mode)
{
  if (mode < 1 || mode > 4)
  {
    mode = 2;
  }
  if (mode == _transmitterMode)
  {
    return;
  }
  _transmitterMode = mode;
  Joystick::Settings settings = _joystick->settings();
  if (_joystick->isOpen() && settings.transmitterMode != mode)
  {
    settings.transmitterMode = mode;
    _joystick->setSettings(settings);
  }
  if (_calibrating)
  {
    setupCurrentState();
  }
  emit stateChanged();
}

bool JoystickCalibration::oneSidedVisible() const
{
  return _calibrating && isOneSidedStep(_currentStep);
}

bool JoystickCalibration::isOneSidedStep(int step) const
{
  if (step < 0 || step >= _stateMachine.size())
  {
    return false;
  }
  const StateEntry& entry = _stateMachine[step];
  const bool lowStep = entry.step == StepExtensionLowHorz || entry.step == StepExtensionLowVert;
  const bool additionalAxis = entry.function >= Joystick::AdditionalAxis1Function && entry.function < kNoFunction;
  return lowStep && additionalAxis;
}

void JoystickCalibration::advanceState()
{
  ++_currentStep;
  if (_currentStep >= _stateMachine.size())
  {
    stopCalibration();
    return;
  }
  setupCurrentState();
}

void JoystickCalibration::setupCurrentState()
{
  const StateEntry state = _stateMachine[_currentStep];

  // A step for a function that is not in use is skipped.
  if (state.function != kNoFunction && !_joystick->functionEnabled(static_cast<Joystick::AxisFunction>(state.function)))
  {
    advanceState();
    return;
  }

  QString message;
  int horizontal = 0;
  int vertical = 0;
  switch (state.step)
  {
    case StepStickNeutral:
      message = tr(msgBeginThrottleCenter);
      break;
    case StepThrottleUp:
      message = tr(msgThrottleUp);
      vertical = 1;
      break;
    case StepThrottleDown:
      message = tr(msgThrottleDown);
      vertical = -1;
      break;
    case StepYawRight:
      message = tr(msgYawRight);
      horizontal = 1;
      break;
    case StepYawLeft:
      message = tr(msgYawLeft);
      horizontal = -1;
      break;
    case StepRollRight:
      message = tr(msgRollRight);
      horizontal = 1;
      break;
    case StepRollLeft:
      message = tr(msgRollLeft);
      horizontal = -1;
      break;
    case StepPitchUp:
      message = tr(msgPitchUp);
      vertical = 1;
      break;
    case StepPitchDown:
      message = tr(msgPitchDown);
      vertical = -1;
      break;
    case StepExtensionHighHorz:
      message = tr(msgExtensionHigh);
      horizontal = 1;
      break;
    case StepExtensionHighVert:
      message = tr(msgExtensionHigh);
      vertical = 1;
      break;
    case StepExtensionLowHorz:
      message = tr(msgExtensionLow);
      horizontal = -1;
      break;
    case StepExtensionLowVert:
      message = tr(msgExtensionLow);
      vertical = -1;
      break;
    case StepComplete:
      message = tr(msgComplete);
      break;
  }

  const bool extensionStep = state.step == StepExtensionHighHorz || state.step == StepExtensionHighVert ||
                             state.step == StepExtensionLowHorz || state.step == StepExtensionLowVert;
  if (extensionStep)
  {
    message = message.arg(Joystick::axisFunctionName(static_cast<Joystick::AxisFunction>(state.function)));
  }
  _singleStickDisplay = extensionStep;

  _stickPositions = { 0, 0, 0, 0 };
  if (state.function != kNoFunction)
  {
    // An extension has a stick of its own, drawn as the only one.
    const int side = extensionStep ? 0 : stickSide(state.function, _transmitterMode);
    _stickPositions[side * 2] = horizontal;
    _stickPositions[side * 2 + 1] = vertical;
  }

  _statusText = message;
  _stickDetectChannel = -1;
  _stickDetectSettleStarted = false;
  _channelValueSave = _channelRawValue;
  _nextEnabled = state.button != ButtonNone;
  emit stateChanged();
}

void JoystickCalibration::processChannelValues(const QVector<int>& values)
{
  const int channelCount = values.size();
  if (_channelInfo.size() < channelCount)
  {
    _channelInfo.resize(channelCount);
  }
  if (_channelRawValue.size() < channelCount)
  {
    _channelRawValue.resize(channelCount);
    _channelValueSave.resize(channelCount);
  }

  for (int channel = 0; channel < channelCount; ++channel)
  {
    const int value = values[channel];
    _channelRawValue[channel] = value;

    if (_currentStep == -1)
    {
      _chanCount = channelCount;
      continue;
    }

    // Looked up per channel: a channel can finish a step, and the next
    // channel then belongs to the next step, as in QGC.
    const StateEntry state = _stateMachine[_currentStep];
    switch (state.input)
    {
      case InputCenterWaitBegin:
        inputCenterWaitBegin(channel, value);
        break;
      case InputStickDetect:
        inputStickDetect(state.function, channel, value);
        break;
      case InputStickMin:
        inputStickMin(state.function, channel, value);
        break;
      case InputNone:
        break;
    }
    if (_currentStep == -1)
    {
      break;
    }
  }
  emit valuesChanged();
}

void JoystickCalibration::nextClicked()
{
  if (_currentStep == -1)
  {
    if (_chanCount < kMinChannelCount)
    {
      return;
    }
    startCalibration();
    return;
  }
  switch (_stateMachine[_currentStep].button)
  {
    case ButtonSaveAllTrims:
      saveAllTrims();
      break;
    case ButtonSaveCalibration:
      saveCalibrationValues();
      break;
    case ButtonNone:
      break;
  }
}

void JoystickCalibration::cancelClicked()
{
  stopCalibration();
}

void JoystickCalibration::oneSidedClicked()
{
  if (oneSidedVisible())
  {
    applyOneSidedCalibration();
  }
}

void JoystickCalibration::saveAllTrims()
{
  // Every axis's trim is taken here, before any is known to be anything:
  // the sticks are centred now, which is what the attitude axes need, and
  // the others get theirs worked out once their endpoints are known.
  for (int i = 0; i < _chanCount && i < _channelRawValue.size(); ++i)
  {
    _channelInfo[i].trim = _channelRawValue[i];
  }
  advanceState();
}

void JoystickCalibration::inputCenterWaitBegin(int channel, int value)
{
  // Whatever an axis wanders to while it is supposed to be at rest is its
  // deadband, with 10% on top.
  const int newDeadband = static_cast<int>(std::abs(value) * 1.1);
  if (newDeadband > _channelInfo[channel].deadband)
  {
    _channelInfo[channel].deadband = std::min(newDeadband, _calValidMaxValue);
  }
  _nextEnabled = true;
}

bool JoystickCalibration::stickSettleComplete(int value)
{
  if (std::abs(_stickDetectValue - value) > _calSettleDelta)
  {
    // Still moving.
    _stickDetectValue = value;
    _stickDetectSettleStarted = false;
    return false;
  }
  if (!_stickDetectSettleStarted)
  {
    _stickDetectSettleStarted = true;
    _stickDetectSettleElapsed.start();
    return false;
  }
  return _stickDetectSettleElapsed.elapsed() > _stickDetectSettleMSecs;
}

void JoystickCalibration::inputStickDetect(int function, int channel, int value)
{
  // An axis already taken by an earlier step cannot be this one too.
  if (_channelInfo[channel].function != kNoFunction)
  {
    return;
  }

  if (_stickDetectChannel == -1)
  {
    // Movement, not just being at an end: a trigger rests at one end and
    // would otherwise be picked for whatever is asked for first.
    if (std::abs(_channelValueSave[channel] - value) > _calMoveDelta)
    {
      _stickDetectChannel = channel;
      _stickDetectValue = value;
    }
  }
  else if (channel == _stickDetectChannel && stickSettleComplete(value))
  {
    ChannelInfo& info = _channelInfo[channel];
    _functionChannel[function] = channel;
    info.function = function;

    // A channel that is not reversed reads higher than centre here.
    info.reversed = value < _channelValueSave[channel];
    if (info.reversed)
    {
      info.min = value;
    }
    else
    {
      info.max = value;
    }
    advanceState();
  }
}

void JoystickCalibration::inputStickMin(int function, int channel, int value)
{
  if (_functionChannel[function] != channel)
  {
    return;
  }

  if (_stickDetectChannel == -1)
  {
    const bool moved = _channelInfo[channel].reversed ? value > _calCenterPoint + _calMoveDelta
                                                      : value < _calCenterPoint - _calMoveDelta;
    if (moved)
    {
      _stickDetectChannel = channel;
      _stickDetectValue = value;
    }
  }
  else if (stickSettleComplete(value))
  {
    ChannelInfo& info = _channelInfo[channel];
    if (info.reversed)
    {
      info.max = value;
    }
    else
    {
      info.min = value;
    }
    advanceState();
  }
}

void JoystickCalibration::applyOneSidedCalibration()
{
  const StateEntry& state = _stateMachine[_currentStep];
  const int channel = _functionChannel[state.function];
  if (channel < 0 || channel >= _channelInfo.size())
  {
    return;
  }
  // The low end is where it rests.
  ChannelInfo& info = _channelInfo[channel];
  if (info.reversed)
  {
    info.max = info.trim;
  }
  else
  {
    info.min = info.trim;
  }
  advanceState();
}

void JoystickCalibration::resetInternalCalibrationValues()
{
  for (ChannelInfo& info : _channelInfo)
  {
    info = ChannelInfo();
    info.min = _calCenterPoint;
    info.max = _calCenterPoint;
    info.trim = _calCenterPoint;
  }
  _functionChannel.fill(-1);
}

void JoystickCalibration::validateAndAdjustCalibrationValues()
{
  for (int chan = 0; chan < _channelInfo.size(); ++chan)
  {
    ChannelInfo& info = _channelInfo[chan];
    if (chan >= _chanCount)
    {
      info = ChannelInfo();
      info.min = _calDefaultMinValue;
      info.max = _calDefaultMaxValue;
      info.trim = info.min + (info.max - info.min) / 2;
      continue;
    }

    const bool extension = info.function >= Joystick::PitchExtensionFunction && info.function < kNoFunction;
    const bool positiveOnly = extension && info.trim == info.min && info.max >= _calValidMaxValue;
    const bool negativeOnly = extension && info.trim == info.max && info.min <= _calValidMinValue;
    const bool oneSided = positiveOnly || negativeOnly;

    // An axis that never got near its ends - one that was not used, or
    // not pushed all the way - gets the full range rather than a sliver.
    if (!oneSided && (info.min > _calValidMinValue || info.max < _calValidMaxValue))
    {
      info.min = _calDefaultMinValue;
      info.max = _calDefaultMaxValue;
      info.trim = info.min + (info.max - info.min) / 2;
    }
    else if (!oneSided)
    {
      if (info.function >= Joystick::RollFunction && info.function <= Joystick::ThrottleFunction)
      {
        info.trim = std::clamp(info.trim, info.min, info.max);
      }
      else
      {
        info.trim = info.min + (info.max - info.min) / 2;
      }
    }
  }
}

void JoystickCalibration::startCalibration()
{
  if (_chanCount < kMinChannelCount)
  {
    return;
  }
  resetInternalCalibrationValues();
  _calibrating = true;
  _joystick->setConfiguring(true);
  _currentStep = 0;
  setupCurrentState();
}

void JoystickCalibration::stopCalibration()
{
  _currentStep = -1;
  readStoredCalibrationValues();
  if (_calibrating)
  {
    _calibrating = false;
    _joystick->setConfiguring(false);
  }
  _statusText.clear();
  _nextEnabled = true;
  _stickPositions = { 0, 0, 0, 0 };
  _singleStickDisplay = false;
  emit stateChanged();
  emit valuesChanged();
}

void JoystickCalibration::readStoredCalibrationValues()
{
  _transmitterMode = _joystick->settings().transmitterMode;
  const int axisCount = _joystick->axisCount();
  _chanCount = axisCount;
  _channelInfo = QVector<ChannelInfo>(axisCount);
  _channelRawValue.resize(axisCount);
  _channelValueSave.resize(axisCount);
  _functionChannel.fill(-1);

  for (int axis = 0; axis < axisCount; ++axis)
  {
    const Joystick::AxisCalibration cal = _joystick->axisCalibration(axis);
    ChannelInfo& info = _channelInfo[axis];
    info.trim = cal.center;
    info.min = cal.min;
    info.max = cal.max;
    info.reversed = cal.reversed;
    info.deadband = cal.deadband;
  }
  for (int f = 0; f < Joystick::AxisFunctionCount; ++f)
  {
    const int axis = _joystick->axisForFunction(static_cast<Joystick::AxisFunction>(f));
    if (axis >= 0 && axis < axisCount)
    {
      _functionChannel[f] = axis;
      _channelInfo[axis].function = f;
    }
  }
}

void JoystickCalibration::saveStoredCalibrationValues()
{
  validateAndAdjustCalibrationValues();

  QVector<Joystick::AxisCalibration> calibration(_chanCount);
  for (int chan = 0; chan < _chanCount && chan < _channelInfo.size(); ++chan)
  {
    const ChannelInfo& info = _channelInfo[chan];
    calibration[chan].center = info.trim;
    calibration[chan].min = info.min;
    calibration[chan].max = info.max;
    calibration[chan].reversed = info.reversed;
    calibration[chan].deadband = info.deadband;
  }
  _joystick->applyCalibration(calibration, _functionChannel, _transmitterMode);
  // Read back: validation may have changed values.
  readStoredCalibrationValues();
}

void JoystickCalibration::saveCalibrationValues()
{
  saveStoredCalibrationValues();
  emit calibrationCompleted();
  advanceState();
}

int JoystickCalibration::adjustChannelRawValue(const ChannelInfo& info, int rawValue)
{
  if (!info.reversed)
  {
    return rawValue;
  }
  return std::clamp(info.min + info.max - rawValue, std::min(info.min, info.max), std::max(info.min, info.max));
}

bool JoystickCalibration::functionMapped(Joystick::AxisFunction function) const
{
  return _functionChannel[function] >= 0;
}

int JoystickCalibration::adjustedValue(Joystick::AxisFunction function) const
{
  const int channel = _functionChannel[function];
  if (channel < 0 || channel >= _channelRawValue.size())
  {
    return _calCenterPoint;
  }
  return adjustChannelRawValue(_channelInfo[channel], _channelRawValue[channel]);
}

int JoystickCalibration::deadband(Joystick::AxisFunction function) const
{
  const int channel = _functionChannel[function];
  return channel >= 0 ? _channelInfo[channel].deadband : 0;
}

// ===========================================================================
// Widgets
// ===========================================================================

// A channel's value on a horizontal bar, centre marked, deadband shaded:
// QGC's RemoteControlChannelValueDisplay.
class JoystickValueBar : public QWidget
{
public:
  explicit JoystickValueBar(QWidget* parent = nullptr) : QWidget(parent)
  {
    setMinimumWidth(160);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  }

  void setValue(int value, bool mapped, int deadband, bool deadbandEnabled)
  {
    if (value == _value && mapped == _mapped && deadband == _deadband && deadbandEnabled == _deadbandEnabled)
    {
      return;
    }
    _value = value;
    _mapped = mapped;
    _deadband = deadband;
    _deadbandEnabled = deadbandEnabled;
    update();
  }

  QSize sizeHint() const override { return QSize(220, fontMetrics().height() + 6); }

protected:
  void paintEvent(QPaintEvent*) override
  {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    const QPalette& pal = palette();
    p.setPen(pal.color(QPalette::Mid));
    p.setBrush(pal.color(QPalette::Base));
    p.drawRoundedRect(r, 3, 3);

    if (!_mapped)
    {
      p.setPen(pal.color(QPalette::Disabled, QPalette::Text));
      p.drawText(r, Qt::AlignCenter, tr("Not Mapped"));
      return;
    }

    const double span = static_cast<double>(Joystick::AxisMax) - Joystick::AxisMin;
    const auto xFor = [&](double v) {
      return r.left() + (std::clamp(v, double(Joystick::AxisMin), double(Joystick::AxisMax)) - Joystick::AxisMin) / span * r.width();
    };
    const double centreX = xFor(0);

    if (_deadbandEnabled && _deadband > 0)
    {
      QColor band = pal.color(QPalette::Highlight);
      band.setAlpha(60);
      p.setPen(Qt::NoPen);
      p.setBrush(band);
      p.drawRect(QRectF(QPointF(xFor(-_deadband), r.top() + 1), QPointF(xFor(_deadband), r.bottom() - 1)));
    }

    p.setPen(Qt::NoPen);
    p.setBrush(pal.color(QPalette::Highlight));
    const double valueX = xFor(_value);
    p.drawRect(QRectF(QPointF(std::min(centreX, valueX), r.top() + 3), QPointF(std::max(centreX, valueX), r.bottom() - 3)));

    p.setPen(pal.color(QPalette::Text));
    p.drawLine(QPointF(centreX, r.top()), QPointF(centreX, r.bottom()));
    p.drawText(r.adjusted(4, 0, -4, 0), Qt::AlignRight | Qt::AlignVCenter, QString::number(_value));
  }

private:
  int _value = 0;
  bool _mapped = true;
  int _deadband = 0;
  bool _deadbandEnabled = false;
};

// The two-stick diagram that shows where to put the sticks for each step.
class JoystickStickDisplay : public QWidget
{
public:
  explicit JoystickStickDisplay(QWidget* parent = nullptr) : QWidget(parent)
  {
    setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
  }

  void setPositions(const std::array<int, 4>& positions, bool singleStick)
  {
    _positions = positions;
    _singleStick = singleStick;
    update();
  }

  QSize sizeHint() const override
  {
    const int d = stickDiameter();
    return QSize(d * 2 + d / 2, d);
  }

protected:
  void paintEvent(QPaintEvent*) override
  {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const int d = stickDiameter();
    drawStick(p, QRectF(0.5, 0.5, d - 1, d - 1), _positions[0], _positions[1]);
    if (!_singleStick)
    {
      drawStick(p, QRectF(d + d / 2 + 0.5, 0.5, d - 1, d - 1), _positions[2], _positions[3]);
    }
  }

private:
  int stickDiameter() const { return fontMetrics().height() * 5; }

  void drawStick(QPainter& p, const QRectF& r, int horizontal, int vertical) const
  {
    const QColor accent = palette().color(QPalette::Highlight);
    p.setPen(QPen(accent, 1));
    p.setBrush(palette().color(QPalette::Window));
    p.drawEllipse(r);

    const double knob = fontMetrics().height();
    const double travel = r.width() / 2 - knob * 0.625;
    const QPointF centre = r.center() + QPointF(travel * horizontal, -travel * vertical);
    p.setPen(Qt::NoPen);
    p.setBrush(accent);
    p.drawEllipse(centre, knob / 2, knob / 2);
  }

  std::array<int, 4> _positions = { 0, 0, 0, 0 };
  bool _singleStick = false;
};

// ===========================================================================
// JoystickConfigWindow
// ===========================================================================

JoystickConfigWindow::JoystickConfigWindow(Joystick* joystick, QWidget* parent)
  : QWidget(parent), _joystick(joystick), _calibration(new JoystickCalibration(joystick, this))
{
  setWindowTitle(tr("Joystick Setup"));
  setWindowFlag(Qt::Window);

  auto* outer = new QVBoxLayout(this);

  _noJoystickLabel = new QLabel(tr("No joysticks or gamepads detected."), this);
  _noJoystickLabel->setWordWrap(true);
  outer->addWidget(_noJoystickLabel);

  _page = new QWidget(this);
  auto* page = new QVBoxLayout(_page);
  page->setContentsMargins(0, 0, 0, 0);
  outer->addWidget(_page, /*stretch=*/1);

  // --- device row ------------------------------------------------------
  auto* deviceRow = new QHBoxLayout;
  _deviceCombo = new QComboBox(_page);
  _deviceCombo->setSizeAdjustPolicy(QComboBox::AdjustToContents);
  connect(_deviceCombo, QOverload<int>::of(&QComboBox::activated), this,
          [this](int index) { _joystick->setActiveJoystick(_deviceCombo->itemText(index)); });
  deviceRow->addWidget(_deviceCombo);
  _enableCheck = new QCheckBox(tr("Enable"), _page);
  _enableCheck->setToolTip(tr("Streams the joystick to the vehicle as MANUAL_CONTROL.\n"
                              "PX4 only takes it with COM_RC_IN_MODE set to accept a joystick."));
  connect(_enableCheck, &QCheckBox::clicked, _joystick, &Joystick::setEnabled);
  deviceRow->addWidget(_enableCheck);
  _calibratedLabel = new QLabel(_page);
  deviceRow->addWidget(_calibratedLabel);
  deviceRow->addStretch();
  page->addLayout(deviceRow);

  // --- calibration -----------------------------------------------------
  _calibrationArea = new QWidget(_page);
  auto* calibrationGrid = new QGridLayout(_calibrationArea);
  calibrationGrid->setContentsMargins(0, 0, 0, 0);
  buildCalibrationArea(_calibrationArea, calibrationGrid);
  page->addWidget(_calibrationArea);

  _armedLabel = new QLabel(tr("Calibration is not available while the vehicle is armed."), _page);
  _armedLabel->setStyleSheet("color: #e6c200;");
  _armedLabel->setVisible(false);
  page->addWidget(_armedLabel);

  auto* separator = new QFrame(_page);
  separator->setFrameShape(QFrame::HLine);
  separator->setFrameShadow(QFrame::Sunken);
  page->addWidget(separator);

  // --- setup tabs and monitors ------------------------------------------
  auto* bottom = new QHBoxLayout;
  _tabs = new QTabWidget(_page);
  _tabs->addTab(buildButtonsTab(), tr("Buttons"));
  _tabs->addTab(buildSettingsTab(), tr("Settings"));
  bottom->addWidget(_tabs, /*stretch=*/1);

  auto* monitors = new QVBoxLayout;
  _axisMonitorBox = new QGroupBox(tr("Axis Monitor"), _page);
  _axisMonitorLayout = new QGridLayout(_axisMonitorBox);
  monitors->addWidget(_axisMonitorBox);
  _buttonMonitorBox = new QGroupBox(tr("Button Monitor"), _page);
  _buttonMonitorLayout = new QGridLayout(_buttonMonitorBox);
  _buttonMonitorLayout->setSpacing(4);
  monitors->addWidget(_buttonMonitorBox);
  monitors->addStretch();
  bottom->addLayout(monitors, /*stretch=*/1);
  page->addLayout(bottom, /*stretch=*/1);

  connect(_joystick, &Joystick::activeJoystickChanged, this, &JoystickConfigWindow::onActiveJoystickChanged);
  connect(_joystick, &Joystick::availableJoysticksChanged, this, &JoystickConfigWindow::onAvailableJoysticksChanged);
  connect(_joystick, &Joystick::enabledChanged, this, &JoystickConfigWindow::refreshEnable);
  connect(_joystick, &Joystick::settingsChanged, this, &JoystickConfigWindow::refreshEnable);
  connect(_joystick, &Joystick::settingsChanged, this, &JoystickConfigWindow::refreshSettingsTab);
  connect(_joystick, &Joystick::settingsChanged, this, &JoystickConfigWindow::onCalibrationValuesChanged);
  connect(_joystick, &Joystick::buttonActionsChanged, this, &JoystickConfigWindow::refreshButtonsTab);
  connect(_joystick, &Joystick::rawAxesChanged, this, &JoystickConfigWindow::onRawAxes);
  connect(_joystick, &Joystick::rawButtonChanged, this, &JoystickConfigWindow::onRawButton);
  connect(_calibration, &JoystickCalibration::stateChanged, this, &JoystickConfigWindow::onCalibrationStateChanged);
  connect(_calibration, &JoystickCalibration::valuesChanged, this, &JoystickConfigWindow::onCalibrationValuesChanged);
  connect(_calibration, &JoystickCalibration::calibrationCompleted, this, &JoystickConfigWindow::onCalibrationCompleted);

  onAvailableJoysticksChanged();
  onActiveJoystickChanged();
  resize(sizeHint().expandedTo(QSize(900, 640)));
}

void JoystickConfigWindow::buildCalibrationArea(QWidget* parent, QGridLayout* grid)
{
  // Left: what each function reads. Right: the stick diagram. Below both:
  // the wizard's buttons and instructions.
  auto* values = new QGridLayout;
  int row = 0;
  values->addWidget(new QLabel(tr("Attitude Controls"), parent), row++, 0, 1, 2);
  // Pitch first, as QGC lists them.
  const Joystick::AxisFunction attitudeOrder[] = { Joystick::PitchFunction, Joystick::RollFunction,
                                                   Joystick::YawFunction, Joystick::ThrottleFunction };
  for (Joystick::AxisFunction f : attitudeOrder)
  {
    _functionLabels[f] = new QLabel(Joystick::axisFunctionName(f), parent);
    _functionBars[f] = new JoystickValueBar(parent);
    values->addWidget(_functionLabels[f], row, 0);
    values->addWidget(_functionBars[f], row++, 1);
  }
  _extensionsHeading = new QLabel(tr("Aux Extensions"), parent);
  values->addWidget(_extensionsHeading, row++, 0, 1, 2);
  for (int f = Joystick::PitchExtensionFunction; f <= Joystick::RollExtensionFunction; ++f)
  {
    _functionLabels[f] = new QLabel(Joystick::axisFunctionName(static_cast<Joystick::AxisFunction>(f)), parent);
    _functionBars[f] = new JoystickValueBar(parent);
    values->addWidget(_functionLabels[f], row, 0);
    values->addWidget(_functionBars[f], row++, 1);
  }
  _additionalHeading = new QLabel(tr("Additional Axes"), parent);
  values->addWidget(_additionalHeading, row++, 0, 1, 2);
  for (int f = Joystick::AdditionalAxis1Function; f < Joystick::AxisFunctionCount; ++f)
  {
    _functionLabels[f] = new QLabel(Joystick::axisFunctionName(static_cast<Joystick::AxisFunction>(f)), parent);
    _functionBars[f] = new JoystickValueBar(parent);
    values->addWidget(_functionLabels[f], row, 0);
    values->addWidget(_functionBars[f], row++, 1);
  }
  values->setColumnStretch(1, 1);
  grid->addLayout(values, 0, 0, Qt::AlignTop);

  auto* stickBox = new QFrame(parent);
  stickBox->setFrameShape(QFrame::StyledPanel);
  auto* stickLayout = new QVBoxLayout(stickBox);
  _modeCombo = new QComboBox(stickBox);
  _modeCombo->addItems({ tr("Mode 1"), tr("Mode 2"), tr("Mode 3"), tr("Mode 4") });
  _modeCombo->setToolTip(tr("Which stick is which on the diagram. Mode 2 has throttle and yaw on the left."));
  connect(_modeCombo, QOverload<int>::of(&QComboBox::activated), this,
          [this](int index) { _calibration->setTransmitterMode(index + 1); });
  stickLayout->addWidget(_modeCombo, 0, Qt::AlignLeft);
  _stickDisplay = new JoystickStickDisplay(stickBox);
  stickLayout->addWidget(_stickDisplay, 0, Qt::AlignCenter);
  grid->addWidget(stickBox, 0, 1, Qt::AlignTop);
  grid->setColumnStretch(0, 1);

  auto* commands = new QHBoxLayout;
  _cancelButton = new QPushButton(tr("Cancel"), parent);
  connect(_cancelButton, &QPushButton::clicked, _calibration, &JoystickCalibration::cancelClicked);
  commands->addWidget(_cancelButton);
  _oneSidedButton = new QPushButton(tr("One-Sided"), parent);
  connect(_oneSidedButton, &QPushButton::clicked, _calibration, &JoystickCalibration::oneSidedClicked);
  commands->addWidget(_oneSidedButton);
  _nextButton = new QPushButton(parent);
  _nextButton->setDefault(true);
  connect(_nextButton, &QPushButton::clicked, this, &JoystickConfigWindow::onNextClicked);
  commands->addWidget(_nextButton);
  _statusText = new QLabel(parent);
  _statusText->setWordWrap(true);
  commands->addWidget(_statusText, /*stretch=*/1);
  grid->addLayout(commands, 1, 0, 1, 2);
}

QWidget* JoystickConfigWindow::buildButtonsTab()
{
  auto* tab = new QWidget;
  auto* layout = new QVBoxLayout(tab);

  auto* note = new QLabel(tr("Multiple buttons that have the same action must be pressed simultaneously to invoke the action."), tab);
  note->setWordWrap(true);
  layout->addWidget(note);

  auto* row = new QHBoxLayout;
  _buttonIndexCombo = new QComboBox(tab);
  connect(_buttonIndexCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
    const QSignalBlocker blocker(_buttonActionCombo);
    const int actionIndex = _buttonActionCombo->findText(_joystick->buttonAction(index));
    _buttonActionCombo->setCurrentIndex(std::max(0, actionIndex));
  });
  row->addWidget(_buttonIndexCombo);
  _buttonActionCombo = new QComboBox(tab);
  _buttonActionCombo->setSizeAdjustPolicy(QComboBox::AdjustToContents);
  connect(_buttonActionCombo, QOverload<int>::of(&QComboBox::activated), this, [this](int index) {
    _joystick->setButtonAction(_buttonIndexCombo->currentIndex(), _buttonActionCombo->itemText(index));
  });
  row->addWidget(_buttonActionCombo);
  row->addStretch();
  layout->addLayout(row);

  _assignedButtonsLabel = new QLabel(tab);
  _assignedButtonsLabel->setTextFormat(Qt::RichText);
  layout->addWidget(_assignedButtonsLabel);
  layout->addStretch();
  return tab;
}

QWidget* JoystickConfigWindow::buildSettingsTab()
{
  auto* tab = new QWidget;
  auto* layout = new QVBoxLayout(tab);

  _centerZeroCheck = new QCheckBox(tr("Center stick is zero throttle"), tab);
  layout->addWidget(_centerZeroCheck);
  _smoothingCheck = new QCheckBox(tr("Spring loaded throttle smoothing"), tab);
  layout->addWidget(_smoothingCheck);

  auto* expoRow = new QHBoxLayout;
  expoRow->addWidget(new QLabel(tr("Stick Exponential"), tab));
  _expoSlider = new QSlider(Qt::Horizontal, tab);
  _expoSlider->setRange(0, 50);
  expoRow->addWidget(_expoSlider, /*stretch=*/1);
  _expoValueLabel = new QLabel(tab);
  _expoValueLabel->setMinimumWidth(fontMetrics().horizontalAdvance("50 %"));
  expoRow->addWidget(_expoValueLabel);
  layout->addLayout(expoRow);

  _negativeThrustCheck = new QCheckBox(tr("Negative Thrust"), tab);
  layout->addWidget(_negativeThrustCheck);

  _advancedCheck = new QCheckBox(tr("Advanced Settings"), tab);
  layout->addWidget(_advancedCheck);

  _advancedBox = new QGroupBox(tr("Advanced Settings"), tab);
  auto* advanced = new QVBoxLayout(_advancedBox);
  _circleCorrectionCheck = new QCheckBox(tr("Circle Correction"), _advancedBox);
  advanced->addWidget(_circleCorrectionCheck);

  auto* frequencyRow = new QHBoxLayout;
  frequencyRow->addWidget(new QLabel(tr("Axis Update Frequency"), _advancedBox));
  _axisFrequencySpin = new QDoubleSpinBox(_advancedBox);
  _axisFrequencySpin->setRange(0.25, 200.0);
  _axisFrequencySpin->setDecimals(2);
  _axisFrequencySpin->setSuffix(" Hz");
  frequencyRow->addWidget(_axisFrequencySpin);
  frequencyRow->addStretch();
  advanced->addLayout(frequencyRow);

  _deadbandCheck = new QCheckBox(tr("Deadband"), _advancedBox);
  advanced->addWidget(_deadbandCheck);
  auto* deadbandNote = new QLabel(tr("Deadband can be set during the first step of calibration by gently wiggling each axis."), _advancedBox);
  deadbandNote->setWordWrap(true);
  QFont small = deadbandNote->font();
  small.setPointSizeF(small.pointSizeF() * 0.85);
  deadbandNote->setFont(small);
  advanced->addWidget(deadbandNote);

  advanced->addWidget(new QLabel(tr("MANUAL_CONTROL Extensions"), _advancedBox));
  _pitchExtensionCheck = new QCheckBox(tr("Pitch"), _advancedBox);
  _rollExtensionCheck = new QCheckBox(tr("Roll"), _advancedBox);
  for (QCheckBox* check : { _pitchExtensionCheck, _rollExtensionCheck })
  {
    auto* indented = new QHBoxLayout;
    indented->addSpacing(fontMetrics().horizontalAdvance("MM"));
    indented->addWidget(check);
    advanced->addLayout(indented);
  }

  advanced->addWidget(new QLabel(tr("Additional Axes"), _advancedBox));
  _auxManualControlRadio = new QRadioButton(tr("Send using MANUAL_CONTROL"), _advancedBox);
  _auxRcOverrideRadio = new QRadioButton(tr("Send using RC_CHANNELS_OVERRIDE"), _advancedBox);
  auto* auxGrid = new QGridLayout;
  auxGrid->setColumnMinimumWidth(0, fontMetrics().horizontalAdvance("MM"));
  auxGrid->addWidget(_auxManualControlRadio, 0, 1, 1, 3);
  auxGrid->addWidget(_auxRcOverrideRadio, 1, 1, 1, 3);
  for (int i = 0; i < Joystick::AdditionalAxisCount; ++i)
  {
    _auxChecks[i] = new QCheckBox(_advancedBox);
    auxGrid->addWidget(_auxChecks[i], 2 + i / 3, 1 + i % 3);
  }
  advanced->addLayout(auxGrid);
  layout->addWidget(_advancedBox);
  layout->addStretch();

  for (QCheckBox* check : { _centerZeroCheck, _smoothingCheck, _negativeThrustCheck, _circleCorrectionCheck,
                            _deadbandCheck, _pitchExtensionCheck, _rollExtensionCheck })
  {
    connect(check, &QCheckBox::toggled, this, &JoystickConfigWindow::storeSettings);
  }
  for (QCheckBox* check : _auxChecks)
  {
    connect(check, &QCheckBox::toggled, this, &JoystickConfigWindow::storeSettings);
  }
  connect(_auxRcOverrideRadio, &QRadioButton::toggled, this, &JoystickConfigWindow::storeSettings);
  connect(_expoSlider, &QSlider::valueChanged, this, &JoystickConfigWindow::storeSettings);
  connect(_axisFrequencySpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
          &JoystickConfigWindow::storeSettings);
  connect(_advancedCheck, &QCheckBox::toggled, _advancedBox, &QWidget::setVisible);
  return tab;
}

void JoystickConfigWindow::setVehicleArmed(bool armed)
{
  if (armed == _armed)
  {
    return;
  }
  _armed = armed;
  if (_armed && _calibration->calibrating())
  {
    _calibration->cancelClicked();
  }
  onCalibrationStateChanged();
}

void JoystickConfigWindow::showEvent(QShowEvent* event)
{
  QWidget::showEvent(event);
  _calibration->start();
}

void JoystickConfigWindow::hideEvent(QHideEvent* event)
{
  // A calibration left running in a closed window would keep the joystick
  // from flying anything.
  if (_calibration->calibrating())
  {
    _calibration->cancelClicked();
  }
  QWidget::hideEvent(event);
}

void JoystickConfigWindow::onAvailableJoysticksChanged()
{
  const QSignalBlocker blocker(_deviceCombo);
  _deviceCombo->clear();
  QStringList names = _joystick->availableJoysticks();
  if (_joystick->isOpen() && !names.contains(_joystick->name()))
  {
    names.append(_joystick->name());
  }
  _deviceCombo->addItems(names);
  _deviceCombo->setCurrentIndex(std::max(0, static_cast<int>(names.indexOf(_joystick->name()))));
}

void JoystickConfigWindow::onActiveJoystickChanged()
{
  const bool open = _joystick->isOpen();
  _page->setVisible(open);
  _noJoystickLabel->setVisible(!open);
  if (!open && !_joystick->errorString().isEmpty())
  {
    _noJoystickLabel->setText(_joystick->errorString());
  }
  else
  {
    _noJoystickLabel->setText(tr("No joysticks or gamepads detected."));
  }
  onAvailableJoysticksChanged();
  rebuildMonitors();
  refreshEnable();
  refreshButtonsTab();
  refreshSettingsTab();
  onCalibrationStateChanged();
  onCalibrationValuesChanged();
}

void JoystickConfigWindow::rebuildMonitors()
{
  _axisMonitorBars.clear();
  _buttonLamps.clear();
  for (QGridLayout* layout : { _axisMonitorLayout, _buttonMonitorLayout })
  {
    while (QLayoutItem* item = layout->takeAt(0))
    {
      delete item->widget();
      delete item;
    }
  }
  for (int axis = 0; axis < _joystick->axisCount(); ++axis)
  {
    auto* bar = new JoystickValueBar(_axisMonitorBox);
    _axisMonitorLayout->addWidget(new QLabel(QString::number(axis), _axisMonitorBox), axis, 0);
    _axisMonitorLayout->addWidget(bar, axis, 1);
    _axisMonitorBars.append(bar);
  }
  _axisMonitorLayout->setColumnStretch(1, 1);

  const int side = fontMetrics().height() * 3 / 2;
  constexpr int kLampsPerRow = 10;
  for (int button = 0; button < _joystick->buttonCount(); ++button)
  {
    auto* lamp = new QLabel(QString::number(button), _buttonMonitorBox);
    lamp->setAlignment(Qt::AlignCenter);
    lamp->setFixedSize(side, side);
    _buttonMonitorLayout->addWidget(lamp, button / kLampsPerRow, button % kLampsPerRow);
    _buttonLamps.append(lamp);
    onRawButton(button, _joystick->buttonPressed(button));
  }
}

void JoystickConfigWindow::onRawAxes(const QVector<int>& values)
{
  for (int axis = 0; axis < values.size() && axis < _axisMonitorBars.size(); ++axis)
  {
    _axisMonitorBars[axis]->setValue(values[axis], true, 0, false);
  }
}

void JoystickConfigWindow::onRawButton(int button, bool pressed)
{
  if (button < 0 || button >= _buttonLamps.size())
  {
    return;
  }
  const QPalette& pal = palette();
  const QColor fill = pressed ? pal.color(QPalette::Highlight) : pal.color(QPalette::Button);
  const QColor text = pressed ? pal.color(QPalette::HighlightedText) : pal.color(QPalette::ButtonText);
  _buttonLamps[button]->setStyleSheet(QString("border: 1px solid %1; background: %2; color: %3;")
                                          .arg(pal.color(QPalette::Text).name(), fill.name(), text.name()));
}

void JoystickConfigWindow::onCalibrationStateChanged()
{
  const bool calibrating = _calibration->calibrating();
  _calibrationArea->setEnabled(_joystick->isOpen() && !_armed);
  _armedLabel->setVisible(_armed);

  _statusText->setText(_calibration->statusText());
  _nextButton->setText(_calibration->nextText());
  _nextButton->setEnabled(_calibration->nextEnabled());
  _cancelButton->setEnabled(_calibration->cancelEnabled());
  _oneSidedButton->setVisible(_calibration->oneSidedVisible());
  _modeCombo->setEnabled(!calibrating);
  _modeCombo->setCurrentIndex(_calibration->transmitterMode() - 1);
  _stickDisplay->setPositions(_calibration->stickPositions(), _calibration->singleStickDisplay());

  // Nothing else may change while the wizard is collecting.
  _tabs->setEnabled(!calibrating);
  _deviceCombo->setEnabled(!calibrating);
}

void JoystickConfigWindow::onCalibrationValuesChanged()
{
  const Joystick::Settings& s = _joystick->settings();
  bool anyExtension = false;
  bool anyAdditional = false;
  for (int f = 0; f < Joystick::AxisFunctionCount; ++f)
  {
    const auto function = static_cast<Joystick::AxisFunction>(f);
    const bool shown = _joystick->functionEnabled(function);
    _functionLabels[f]->setVisible(shown);
    _functionBars[f]->setVisible(shown);
    if (shown && f >= Joystick::AdditionalAxis1Function)
    {
      anyAdditional = true;
    }
    else if (shown && f >= Joystick::PitchExtensionFunction)
    {
      anyExtension = true;
    }
    if (shown)
    {
      _functionBars[f]->setValue(_calibration->adjustedValue(function), _calibration->functionMapped(function),
                                 _calibration->deadband(function), s.useDeadband);
    }
  }
  _extensionsHeading->setVisible(anyExtension);
  _additionalHeading->setVisible(anyAdditional);
}

void JoystickConfigWindow::onNextClicked()
{
  if (!_calibration->calibrating() && _calibration->channelCount() < JoystickCalibration::kMinChannelCount)
  {
    QMessageBox::warning(this, tr("Joystick Not Ready"),
                         tr("%1 axes or more are needed to fly. Joystick is reporting %2 axes.")
                             .arg(JoystickCalibration::kMinChannelCount)
                             .arg(_calibration->channelCount()));
    return;
  }
  _calibration->nextClicked();
}

void JoystickConfigWindow::onCalibrationCompleted()
{
  // Asked once the wizard has finished winding down, not from inside it.
  QTimer::singleShot(0, this, [this]() {
    if (_joystick->isEnabled() || !_joystick->canEnable())
    {
      return;
    }
    const auto answer = QMessageBox::question(this, tr("Enable Joystick"),
                                              tr("%1 calibration is complete. Enable it now?").arg(_joystick->name()));
    if (answer == QMessageBox::Yes)
    {
      _joystick->setEnabled(true);
    }
  });
}

void JoystickConfigWindow::refreshEnable()
{
  const QSignalBlocker blocker(_enableCheck);
  _enableCheck->setChecked(_joystick->isEnabled());
  _enableCheck->setEnabled(_joystick->isEnabled() || _joystick->canEnable());
  _enableCheck->setToolTip(_joystick->calibrated() ? tr("Streams the joystick to the vehicle as MANUAL_CONTROL.\n"
                                                        "PX4 only takes it with COM_RC_IN_MODE set to accept a joystick.")
                                                   : tr("Calibrate the joystick first."));
  const bool calibrated = _joystick->calibrated();
  _calibratedLabel->setText(calibrated ? tr("Calibrated") : tr("Requires Calibration"));
  _calibratedLabel->setStyleSheet(calibrated ? QString() : "color: #e6c200;");
}

void JoystickConfigWindow::refreshButtonsTab()
{
  const int selected = std::max(0, _buttonIndexCombo->currentIndex());
  {
    const QSignalBlocker blocker(_buttonIndexCombo);
    _buttonIndexCombo->clear();
    for (int i = 0; i < _joystick->buttonCount(); ++i)
    {
      _buttonIndexCombo->addItem(QString::number(i));
    }
    _buttonIndexCombo->setCurrentIndex(std::min(selected, _buttonIndexCombo->count() - 1));
  }
  {
    const QSignalBlocker blocker(_buttonActionCombo);
    _buttonActionCombo->clear();
    _buttonActionCombo->addItems(_joystick->assignableActions());
    const int actionIndex = _buttonActionCombo->findText(_joystick->buttonAction(_buttonIndexCombo->currentIndex()));
    _buttonActionCombo->setCurrentIndex(std::max(0, actionIndex));
  }

  QString rows;
  for (int i = 0; i < _joystick->buttonCount(); ++i)
  {
    const QString action = _joystick->buttonAction(i);
    if (action != Joystick::buttonActionNone())
    {
      rows += QString("<tr><td align='right'>%1</td><td>&nbsp;&nbsp;%2</td></tr>").arg(i).arg(action.toHtmlEscaped());
    }
  }
  _assignedButtonsLabel->setText(rows.isEmpty() ? QString() : QString("<table>%1</table>").arg(rows));
}

void JoystickConfigWindow::refreshSettingsTab()
{
  const Joystick::Settings& s = _joystick->settings();
  QList<QWidget*> widgets = { _centerZeroCheck, _smoothingCheck, _expoSlider, _negativeThrustCheck,
                              _circleCorrectionCheck, _axisFrequencySpin, _deadbandCheck, _pitchExtensionCheck,
                              _rollExtensionCheck, _auxManualControlRadio, _auxRcOverrideRadio };
  for (QCheckBox* check : _auxChecks)
  {
    widgets.append(check);
  }
  std::vector<QSignalBlocker> blockers;
  blockers.reserve(widgets.size());
  for (QWidget* widget : widgets)
  {
    blockers.emplace_back(widget);
  }

  _centerZeroCheck->setChecked(s.throttleModeCenterZero);
  _smoothingCheck->setChecked(s.throttleSmoothing);
  _smoothingCheck->setVisible(s.throttleModeCenterZero);
  _expoSlider->setValue(static_cast<int>(std::lround(s.exponentialPct)));
  _expoValueLabel->setText(QString("%1 %").arg(_expoSlider->value()));
  _negativeThrustCheck->setChecked(s.negativeThrust);
  _negativeThrustCheck->setVisible(_joystick->vehicleSupportsNegativeThrust());
  _circleCorrectionCheck->setChecked(s.circleCorrection);
  _axisFrequencySpin->setValue(s.axisFrequencyHz);
  _deadbandCheck->setChecked(s.useDeadband);
  _pitchExtensionCheck->setChecked(s.enablePitchExtension);
  _rollExtensionCheck->setChecked(s.enableRollExtension);
  _auxManualControlRadio->setChecked(!s.additionalAxesRcOverride);
  _auxRcOverrideRadio->setChecked(s.additionalAxesRcOverride);
  bool anyAdvanced = s.circleCorrection || s.useDeadband || s.enablePitchExtension || s.enableRollExtension;
  for (int i = 0; i < Joystick::AdditionalAxisCount; ++i)
  {
    _auxChecks[i]->setChecked(s.enableAdditionalAxis[i]);
    _auxChecks[i]->setText(s.additionalAxesRcOverride ? tr("Channel %1").arg(i + 5) : tr("Aux%1").arg(i + 1));
    anyAdvanced = anyAdvanced || s.enableAdditionalAxis[i];
  }
  // Opened when something in it is already on, as QGC does, and otherwise
  // left as the user put it.
  if (anyAdvanced && !_advancedCheck->isChecked())
  {
    _advancedCheck->setChecked(true);
  }
  _advancedBox->setVisible(_advancedCheck->isChecked());
}

void JoystickConfigWindow::storeSettings()
{
  Joystick::Settings s = _joystick->settings();
  s.throttleModeCenterZero = _centerZeroCheck->isChecked();
  s.throttleSmoothing = _smoothingCheck->isChecked();
  s.exponentialPct = _expoSlider->value();
  s.negativeThrust = _negativeThrustCheck->isChecked();
  s.circleCorrection = _circleCorrectionCheck->isChecked();
  s.axisFrequencyHz = _axisFrequencySpin->value();
  s.useDeadband = _deadbandCheck->isChecked();
  s.enablePitchExtension = _pitchExtensionCheck->isChecked();
  s.enableRollExtension = _rollExtensionCheck->isChecked();
  s.additionalAxesRcOverride = _auxRcOverrideRadio->isChecked();
  for (int i = 0; i < Joystick::AdditionalAxisCount; ++i)
  {
    s.enableAdditionalAxis[i] = _auxChecks[i]->isChecked();
  }
  _joystick->setSettings(s);
}
